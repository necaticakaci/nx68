#!/usr/bin/env python3
# Copyright 2026 Necati Çakacı
# SPDX-License-Identifier: GPL-2.0-or-later
"""NX68 benchmarks: build the benchmark programs, run them on one or more cores
and report cycle counts next to each other.

Programs (both use crt0.S and the markers in bench.h):
  suite  C workloads in c/bench_suite.c, one region per workload. Checksums
         are compared with a native build of the same source.
  cpi    cycles-per-instruction microbenchmarks generated from cpi.lst.
         Each region's D1 is compared between the cores of the run (with
         one core there is nothing to compare).

Cores (--cores, first one is the baseline for ratios):
  nx68             rtl/ at memory latency 0 (a block RAM: one cycle)
  nx68:l<N>        rtl/ with N random extra wait cycles (max) on the memory model
  nx68:b<N>        rtl/ behind one memory port shared by fetch and data, N wait
                   cycles per access (a Minimig-style bus)
  nx68:m<N>        rtl/ as nx68_legacy on a 68000 bus, N clk cycles per 68000
                   clock
  nx68:m<N>p       the same with PACE = 1: at about a 68000's speed
  nx68@<dir|tag>   another RTL tree: a directory, or a git tag/commit (its rtl/)
Cycles are clk cycles.

--sim verilator builds the testbench with Verilator (`make -s
print-VERILATOR`) instead of Icarus: the same cycle counts, many times
faster.

--fetch-stats prints, for the NX68 cores, the instruction words fetched and
thrown away per workload (nx68_bench_tb.v's FETCH lines).

--json writes all results; --compare <json> prints the change in cycles
against an earlier run for every core name the two runs share. Finished runs
are cached under build/bench/results/, keyed by the content hashes of the
core sources and the image (--no-cache reruns).

Runs under Linux (iverilog/vvp or verilator from the Makefile,
m68k-linux-gnu-* and gcc on PATH). Exit status is non-zero if any checksum or region result disagrees,
a program crashes, or a simulation times out.
"""
import argparse
import concurrent.futures as cf
import glob
import hashlib
import json
import math
import os
import re
import subprocess
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
BENCH = os.path.join(ROOT, "tb", "bench")
BUILD = os.path.join(ROOT, "build", "bench")
CC = ["m68k-linux-gnu-gcc", "-m68000", "-O2", "-ffreestanding", "-nostdlib", "-fno-builtin",
      "-fno-pic", "-Wall", "-Werror"]
VERILATOR_FLAGS = ["--binary", "--timing", "-O3", "-Wno-fatal", "-Wno-lint", "-Wno-style"]

CPI_SHORT, CPI_LONG = 32, 160
CPI_DELTA = CPI_LONG - CPI_SHORT
SHORT_ID = 0x100
IMAGE_LIMIT = 0xF000  # stack grows down from 0xFE00


def core_files(rtl):
    """Core source files of an RTL tree: rtl/nx68_core.f."""
    names = [l.split("#")[0].strip() for l in open(os.path.join(rtl, "nx68_core.f"))]
    return [os.path.join(rtl, n) for n in names if n]


WRAPPERS = {"NX68_WB": "nx68_wb.f", "NX68_LEGACY": "nx68_legacy.f"}


def wrapper_files(rtl, defs):
    """Source files of the wrapper the defines select (tb/common/nx68_dut.v)."""
    files = []
    for macro, flist in WRAPPERS.items():
        if any(d == f"-D{macro}" or d.startswith(f"-D{macro}=") for d in defs):
            names = [l.split("#")[0].strip() for l in open(os.path.join(rtl, flist))]
            files += [os.path.join(rtl, n) for n in names if n]
    return files


def include_files(rtl):
    """Headers the build includes: they are part of the build's cache key."""
    return sorted(glob.glob(os.path.join(rtl, "*.vh"))) + \
        sorted(glob.glob(os.path.join(ROOT, "tb", "common", "*.vh")))

# m68k-linux-gnu's libgcc is built for the 68020. Anything in this list in the
# 68020 disassembly of an image would fault or misbehave on a 68000.
BAD_68020 = re.compile(
    r"\t(bsrl|bral|b(hi|ls|cc|cs|ne|eq|vc|vs|pl|mi|ge|lt|gt|le)l|mul[su]l|div[su]l+|extbl|"
    r"bf\w+|cas2?\w*|chk2\w*|cmp2\w*|rtd|pack|unpk|linkl|callm|rtm|trap(?!v\b)\w+|movec|moves\w*)\b"
    # scaled index (%d0:l:4), memory indirect (...)@(...), suppressed base (%za0)
    r"|:[wl]:[248]|\)@|%z|\.short")


def sh(cmd, cwd=None, check=True, **kw):
    r = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True, **kw)
    if check and r.returncode != 0:
        raise RuntimeError(f"command failed: {' '.join(cmd)}\n{r.stdout}{r.stderr}")
    return r


def make_var(name):
    return sh(["make", "-s", f"print-{name}"], cwd=ROOT).stdout.strip().splitlines()[-1]


def digest(paths, extra=""):
    h = hashlib.sha1(extra.encode())
    for p in paths:
        with open(p, "rb") as f:
            h.update(f.read())
    return h.hexdigest()[:12]


# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx programs
def read_cpi_list():
    ents = []
    for line in open(os.path.join(BENCH, "cpi.lst")):
        line = line.rstrip("\n")
        if not line.strip() or line.lstrip().startswith("#"):
            continue
        n, kind, body = line.split(None, 2)
        if kind not in ("rep", "loop"):
            raise ValueError(f"cpi.lst: bad kind '{kind}' in: {line}")
        ents.append((int(n), kind, body.strip()))
    ids = [e[0] for e in ents]
    if len(set(ids)) != len(ids) or min(ids) < 1 or max(ids) >= SHORT_ID:
        raise ValueError("cpi.lst: ids must be unique and in 1..255")
    return ents


def gen_cpi(ents, path):
    o = ["| generated by run_bench.py from tb/bench/cpi.lst -- do not edit", "",
         "    .text", "    .global main", "main:",
         "    movem.l %d2-%d7/%a2-%a6,-(%sp)"]

    def region(rid, kind, body, n):
        o.append(f"| region {rid:#x}: {kind} {n} x {body}")
        o.append("    jsr     init_regs")
        if kind == "loop":
            o.append(f"    move.w  #{n - 1},%d7")
        o.append(f"    move.l  #{rid},0xFF00")
        if kind == "rep":
            o.extend(f"    {body}" for _ in range(n))
        else:
            o.append(f"L{rid}:")
            o.append(f"    {body}")
            o.append(f"    dbra    %d7,L{rid}")
        o.append(f"    move.l  #{rid},0xFF04")
        o.append("    move.l  %d1,0xFF08")

    for n, kind, body in ents:
        region(SHORT_ID + n, kind, body, CPI_SHORT)
        region(n, kind, body, CPI_LONG)
    o += ["    movem.l (%sp)+,%d2-%d7/%a2-%a6",
          "    moveq   #0,%d0",
          "    rts",
          "",
          "init_regs:",
          "    move.l  #0x1234,%d0",
          "    move.l  #0x5678,%d1",
          "    move.l  #100000,%d2",
          "    moveq   #0,%d3",
          "    moveq   #5,%d4",
          "    move.l  #0x00FF00FF,%d5",
          "    lea     buf,%a0",
          "    lea     buf+4096,%a1",
          "    lea     buf+2048,%a2",
          "    lea     ret_insn,%a3",
          "ret_insn:",
          "    rts",
          "",
          "    .bss",
          "    .balign 4",
          "buf:",
          "    .space  4096", ""]
    with open(path, "w") as f:
        f.write("\n".join(o))


def build_image(name, sources):
    """Compile, link and check one program; returns the path of its hex image."""
    link = os.path.join(BENCH, "link.ld")
    key = digest(sources + [link], " ".join(CC))
    base = os.path.join(BUILD, f"{name}-{key}")
    if os.path.exists(base + ".hex"):
        return base
    objs = []
    for s in sources:
        o = f"{base}-{os.path.splitext(os.path.basename(s))[0]}.o"
        sh(CC + ["-c", s, "-o", o])
        objs.append(o)
    sh(CC + ["-T", link, "-o", base + ".elf"] + objs + ["-lgcc"])

    dis = sh(["m68k-linux-gnu-objdump", "-d", "-m", "m68k:68020", base + ".elf"]).stdout
    bad = []
    for l in dis.splitlines():
        m = re.match(r"\s*([0-9a-f]+):\t", l)
        # the vector table (below 0x400) is data, not code
        if m and int(m.group(1), 16) >= 0x400 and BAD_68020.search(l):
            bad.append(l)
    if bad:
        raise RuntimeError(f"{name}: image contains non-68000 code:\n" + "\n".join(bad[:10]))

    sh(["m68k-linux-gnu-objcopy", "-O", "binary", base + ".elf", base + ".bin"])
    data = open(base + ".bin", "rb").read()
    end = int(re.search(r"([0-9a-f]+) \w __bss_end",
                        sh(["m68k-linux-gnu-nm", base + ".elf"]).stdout).group(1), 16)
    if end > IMAGE_LIMIT:
        raise RuntimeError(f"{name}: image ends at {end:#x}, above {IMAGE_LIMIT:#x}")
    data = data + bytes(65536 - len(data))
    with open(base + ".hex.tmp", "w") as f:
        f.write("\n".join(f"{b:02x}" for b in data) + "\n")
    os.replace(base + ".hex.tmp", base + ".hex")
    return base


def host_checksums(src):
    exe = os.path.join(BUILD, f"host-{digest([src, os.path.join(BENCH, 'bench.h')])}")
    if not os.path.exists(exe):
        sh(["gcc", "-O2", "-DBENCH_HOST", "-Wall", "-Werror", "-o", exe, src])
    out = sh([exe]).stdout
    return {int(m.group(1)): m.group(2) for m in re.finditer(r"HOST id=(\d+) result=([0-9a-f]+)", out)}


def suite_names(src):
    m = re.search(r"benches\[\]\s*=\s*\{([^}]*)\}", open(src).read())
    return {i + 1: re.sub(r"^b_", "", n.strip()) for i, n in enumerate(m.group(1).split(","))}


# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx cores
def materialize(src):
    """Directory holding the RTL for an nx68@<src> core."""
    if os.path.isdir(src):
        return os.path.abspath(src)
    rev = sh(["git", "rev-parse", "--short=12", src + "^{commit}"], cwd=ROOT).stdout.strip()
    dest = os.path.join(ROOT, "build", "rtl-at", rev)
    if not os.path.isdir(os.path.join(dest, "rtl")):
        os.makedirs(dest, exist_ok=True)
        p = subprocess.run(["git", "archive", "--format=tar", rev, "rtl"], cwd=ROOT,
                           capture_output=True, check=True)
        subprocess.run(["tar", "-x", "-C", dest], input=p.stdout, check=True)
    return os.path.join(dest, "rtl")


def build_core(spec, sim, tool):
    """Build the benchmark testbench for one core: an Icarus .vvp, or a
    Verilator executable in a directory of its own."""
    m = re.fullmatch(r"nx68(?:@([^:]+))?(?::(\w+))?", spec)
    if not m:
        raise ValueError(f"bad core '{spec}'")
    src, opt = m.groups()
    rtl = materialize(src) if src else os.path.join(ROOT, "rtl")
    lat, defs, tag = 0, [], "l0"
    if opt:
        if not re.fullmatch(r"[lb]\d+|m([2-9]|\d\d+)p?", opt):
            raise ValueError(f"bad nx68 option '{opt}' (use l<N>, b<N>, m<N> or m<N>p, N >= 2 for m)")
        if opt[0] == "l":
            lat = int(opt[1:])
        elif opt[0] == "b":
            defs = [f"-DSHARED_WAIT={int(opt[1:])}"]
        else:
            if not os.path.exists(os.path.join(rtl, "nx68_legacy.f")):
                raise ValueError(f"{spec}: this RTL tree has no nx68_legacy")
            defs = ["-DNX68_LEGACY", f"-DNX68_LEGACY_DIV={int(opt[1:].rstrip('p'))}"] + \
                   (["-DNX68_PACE=1"] if opt.endswith("p") else [])
        tag = opt
    extra = os.environ.get("NX68_DEFS", "").split()  # e.g. -DNX68_FAST_MUL=1
    srcs = core_files(rtl) + wrapper_files(rtl, defs + extra)
    tbs = [os.path.join(ROOT, "tb", "common", "nx68_mem_model.v"),
           os.path.join(ROOT, "tb", "common", "nx68_dut.v"),
           os.path.join(BENCH, "nx68_bench_tb.v")]
    if extra:
        tag += "-" + hashlib.sha1(" ".join(extra).encode()).hexdigest()[:6]
    key = f"nx68-{digest(srcs + include_files(rtl) + tbs)}-{tag}"
    opts = [f"-I{rtl}", f"-I{os.path.join(ROOT, 'tb', 'common')}", f"-DMEM_LATENCY={lat}"] + defs + extra
    if sim == "icarus":
        out = os.path.join(BUILD, key + ".vvp")
        if not os.path.exists(out):
            sh([tool, "-g2005"] + opts + ["-o", out] + srcs + tbs)
        return out
    d = os.path.join(BUILD, key + "-verilator")
    exe = os.path.join(d, "nx68_bench")
    if not os.path.exists(exe):
        os.makedirs(d, exist_ok=True)
        sh([tool] + VERILATOR_FLAGS + ["--top-module", "nx68_bench_tb"] + opts +
           ["--Mdir", os.path.join(d, "obj"), "-o", "nx68_bench", "-j", str(os.cpu_count())] +
           srcs + tbs)
        os.replace(os.path.join(d, "obj", "nx68_bench"), exe)
    return exe


# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx run
BENCH_RE = re.compile(r"BENCH id=(\d+) cycles=(\d+) insns=(-?\d+) result=([0-9a-f]+)")
FETCH_RE = re.compile(r"FETCH id=(\d+) fetches=(\d+) used=(\d+) redirects=(\d+) data=(\d+)")


def run(vvp_bin, vvp, image, max_cycles, use_cache=True):
    """Run one image on one core. vvp and image names carry content hashes, so a
    finished run is cached and reused."""
    core = os.path.relpath(vvp, BUILD).replace(os.sep, "_")
    cache = os.path.join(BUILD, "results",
                         f"{core}__{os.path.basename(image)}__{max_cycles}.json")
    if use_cache and os.path.exists(cache):
        res = json.load(open(cache))
        res["regions"] = {int(k): v for k, v in res["regions"].items()}  # JSON keys are strings
        return res
    res = _run(vvp_bin, vvp, image, max_cycles)
    if res["end"] in ("halt", "done"):
        os.makedirs(os.path.dirname(cache), exist_ok=True)
        with open(cache + ".tmp", "w") as f:
            json.dump(res, f)
        os.replace(cache + ".tmp", cache)
    return res


def _run(vvp_bin, vvp, image, max_cycles):
    # an Icarus testbench, or a Verilator executable
    cmd = [vvp_bin, "-n", vvp] if vvp.endswith(".vvp") else [vvp]
    r = sh(cmd + [f"+IMAGE={image}.hex", f"+MAX_CYCLES={max_cycles}"], check=False,
           cwd=os.path.dirname(vvp))
    out = r.stdout + r.stderr
    res = {"regions": {}, "done": None, "end": None, "log": out[-2000:]}
    for m in BENCH_RE.finditer(out):
        res["regions"][int(m.group(1))] = {"cycles": int(m.group(2)), "insns": int(m.group(3)),
                                           "result": m.group(4)}
    for m in FETCH_RE.finditer(out):
        reg = res["regions"].get(int(m.group(1)))
        if reg is not None:
            reg["fetch"] = {k: int(m.group(i + 2)) for i, k in
                            enumerate(("fetches", "used", "redirects", "data"))}
    m = re.search(r"BENCH_DONE code=([0-9a-f]+)", out)
    res["done"] = m.group(1) if m else None
    m = re.search(r"BENCH_END reason=(\w+)", out)
    res["end"] = m.group(1) if m else None
    return res


def geomean(xs):
    xs = [x for x in xs if x > 0]
    return math.exp(sum(math.log(x) for x in xs) / len(xs)) if xs else float("nan")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter,
                                 epilog=__doc__.split("\n", 1)[1])
    ap.add_argument("--cores", nargs="+", default=["nx68"])
    ap.add_argument("--programs", nargs="+", default=["suite", "cpi"], choices=["suite", "cpi"])
    ap.add_argument("--sim", choices=["icarus", "verilator"], default="icarus",
                    help="simulator for the testbench (default icarus)")
    ap.add_argument("--max-cycles", type=int, default=20_000_000)
    ap.add_argument("--no-cache", action="store_true", help="rerun even if a cached result exists")
    ap.add_argument("-j", "--jobs", type=int, default=os.cpu_count())
    ap.add_argument("--json", help="write results to this file")
    ap.add_argument("--fetch-stats", action="store_true",
                    help="words fetched and thrown away, per workload (NX68 cores)")
    ap.add_argument("--compare", help="earlier --json output to compare against")
    a = ap.parse_args()

    os.makedirs(BUILD, exist_ok=True)
    vvp_bin = make_var("VVP")
    tool = make_var("IVERILOG") if a.sim == "icarus" else make_var("VERILATOR")

    suite_src = os.path.join(BENCH, "c", "bench_suite.c")
    common = [os.path.join(BENCH, "crt0.S"), os.path.join(BENCH, "c", "lib.c")]
    images, expected = {}, {}
    if "suite" in a.programs:
        images["suite"] = build_image("suite", common + [suite_src])
        expected["suite"] = host_checksums(suite_src)
    if "cpi" in a.programs:
        ents = read_cpi_list()
        cpi_s = os.path.join(BUILD, "cpi.S")
        gen_cpi(ents, cpi_s + ".tmp")
        if not os.path.exists(cpi_s) or open(cpi_s).read() != open(cpi_s + ".tmp").read():
            os.replace(cpi_s + ".tmp", cpi_s)
        images["cpi"] = build_image("cpi", common + [cpi_s])

    vvps = {c: build_core(c, a.sim, tool) for c in a.cores}
    jobs = [(c, p) for p in images for c in a.cores]
    with cf.ThreadPoolExecutor(max_workers=a.jobs) as ex:
        futs = {j: ex.submit(run, vvp_bin, vvps[j[0]], images[j[1]], a.max_cycles, not a.no_cache)
                for j in jobs}
        res = {j: f.result() for j, f in futs.items()}

    problems = []
    for (c, p), r in res.items():
        if r["end"] not in ("halt", "done") or r["done"] != "00000000":
            problems.append(f"{c}/{p}: ended '{r['end']}', exit code {r['done']}\n{r['log'][-600:]}")

    out = {"cores": a.cores, "programs": {}}
    base = a.cores[0]

    # xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx suite
    if "suite" in images:
        names = suite_names(suite_src)
        rows = {}
        print(f"\nsuite: cycles per workload (ratio = core / {base})")
        hdr = f"{'workload':10s}" + "".join(f"{c:>18s}" for c in a.cores)
        print(hdr)
        for i in sorted(names):
            line = f"{names[i]:10s}"
            rows[names[i]] = {}
            for c in a.cores:
                reg = res[(c, "suite")]["regions"].get(i)
                if reg is None:
                    line += f"{'missing':>18s}"
                    problems.append(f"{c}/suite: no result for {names[i]}")
                    continue
                rows[names[i]][c] = reg
                if reg["result"] != expected["suite"].get(i):
                    problems.append(f"{c}/suite: {names[i]} checksum {reg['result']}, "
                                    f"host {expected['suite'].get(i)}")
                cyc = reg["cycles"]
                b = res[(base, "suite")]["regions"].get(i)
                ratio = f" ({cyc / b['cycles']:.2f})" if c != base and b else ""
                line += f"{cyc:>18d}" if not ratio else f"{str(cyc) + ratio:>18s}"
            print(line)
        tot = f"{'total':10s}"
        gm = f"{'geomean':10s}"
        for c in a.cores:
            s = sum(rows[n][c]["cycles"] for n in rows if c in rows[n])
            tot += f"{s:>18d}"
            if c == base:
                gm += f"{'1.00':>18s}"
            else:
                g = geomean([rows[n][c]["cycles"] / rows[n][base]["cycles"]
                             for n in rows if c in rows[n] and base in rows[n]])
                gm += f"{g:>18.3f}"
        print(tot)
        print(gm)
        for c in a.cores:
            ins = [(rows[n][c]["insns"], rows[n][c]["cycles"]) for n in rows if c in rows[n]]
            if ins and all(x[0] >= 0 for x in ins):
                ni, nc = sum(x[0] for x in ins), sum(x[1] for x in ins)
                print(f"  {c}: {ni} instructions, {nc / ni:.3f} cycles/instruction")
        out["programs"]["suite"] = {"expected": expected["suite"], "rows": rows}
        if a.fetch_stats:
            print("\nsuite: fetched words thrown away (wasted), per redirect and as a share of "
                  "all accesses (fetches + data)")
            for c in a.cores:
                if not all("fetch" in rows[n].get(c, {}) for n in rows):
                    continue
                print(f"  {c}")
                print(f"    {'workload':10s}{'fetches':>10s}{'wasted':>10s}{'redirects':>11s}"
                      f"{'per redir':>11s}{'share':>8s}")
                tot = {"fetches": 0, "used": 0, "redirects": 0, "data": 0}
                for n in rows:
                    f = rows[n][c]["fetch"]
                    for k in tot:
                        tot[k] += f[k]
                for n, f in [(n, rows[n][c]["fetch"]) for n in rows] + [("total", tot)]:
                    w = f["fetches"] - f["used"]
                    print(f"    {n:10s}{f['fetches']:>10d}{w:>10d}{f['redirects']:>11d}"
                          f"{w / max(f['redirects'], 1):>11.2f}"
                          f"{100 * w / max(f['fetches'] + f['data'], 1):>7.1f}%")

    # xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx cpi
    if "cpi" in images:
        print(f"\ncpi: steady-state cycles per body ((long - short) / {CPI_DELTA})")
        print(f"{'id':>3s}  {'body':34s}" + "".join(f"{c:>12s}" for c in a.cores))
        rows = {}
        for n, kind, body in ents:
            label = body if kind == "rep" else f"loop: {body}; dbra"
            line = f"{n:>3d}  {label[:34]:34s}"
            rows[n] = {"body": label}
            results = set()
            for c in a.cores:
                rg = res[(c, "cpi")]["regions"]
                lo, hi = rg.get(SHORT_ID + n), rg.get(n)
                if lo is None or hi is None:
                    line += f"{'missing':>12s}"
                    problems.append(f"{c}/cpi: no result for {n} ({label})")
                    continue
                cpi = (hi["cycles"] - lo["cycles"]) / CPI_DELTA
                rows[n][c] = cpi
                results.add((lo["result"], hi["result"]))
                line += f"{cpi:>12.2f}"
            if len(results) > 1:
                problems.append(f"cpi {n} ({label}): cores disagree on D1: {sorted(results)}")
                line += "   <-- D1 differs"
            print(line)
        out["programs"]["cpi"] = {"rows": rows}

    # xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx compare
    if a.compare:
        old = json.load(open(a.compare))
        print(f"\nchange against {a.compare} (cycles new / old)")
        for c in a.cores:
            if c not in old.get("cores", []):
                continue
            parts = []
            if "suite" in out["programs"] and "suite" in old["programs"]:
                o, nw = old["programs"]["suite"]["rows"], out["programs"]["suite"]["rows"]
                r = [nw[k][c]["cycles"] / o[k][c]["cycles"] for k in nw
                     if k in o and c in nw[k] and c in o[k]]
                parts.append(f"suite geomean {geomean(r):.3f}")
            if "cpi" in out["programs"] and "cpi" in old["programs"]:
                o, nw = old["programs"]["cpi"]["rows"], out["programs"]["cpi"]["rows"]
                ch = [(k, o[str(k)][c], nw[k][c]) for k in nw
                      if str(k) in o and c in nw[k] and c in o[str(k)] and o[str(k)][c] != nw[k][c]]
                parts.append(f"cpi changed in {len(ch)} entries")
                for k, x, y in ch:
                    parts.append(f"    {k:>3d} {nw[k]['body'][:34]:34s} {x:6.2f} -> {y:6.2f}")
            print(f"  {c}: " + "\n".join(parts))

    if a.json:
        out["problems"] = problems
        with open(a.json, "w") as f:
            json.dump(out, f, indent=1, sort_keys=True)

    if problems:
        print("\nPROBLEMS")
        for p in problems:
            print("  " + p)
        sys.exit(1)
    print("\nall checksums and region results agree")


if __name__ == "__main__":
    main()
