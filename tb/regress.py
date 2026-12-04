#!/usr/bin/env python3
# Copyright 2026 Necati Çakacı
# SPDX-License-Identifier: GPL-2.0-or-later
"""NX68 regression: run every verification layer against rtl/ and print one
summary, so a controller change is judged by a single command.

Stages (--stages, default all):
  unit      unit tests of the Makefile: one module each against an independent
            reference (decoder, shifter, multiplier, divider)
  directed  directed tests of the whole core (tb/directed/): interrupt timing
  timing    the 68000 timing model (tb/timing/m68k_cycles.py) against the
            single-step vectors' clock counts, and how often approx()
            (nx68_pace's count) is the 68000's
  step      single-step suite (the SingleStepTests vectors), lenient and
            strict (run_all_tests.py)
  cosim     random programs: against Musashi (reference-compatible programs)
            and alone (all constructs, 68000 trace rules), DUT memory latency
            0 and 3
  bench     benchmark suite and CPI table (run_bench.py), optionally compared
            with an earlier run (--bench-baseline)

Gates (a stage fails if):
  unit      any test reports a failure
  directed  any test reports a failure
  timing    the model differs from a vector without an address error
            (approx()'s share is reported, not gated)
  step      any lenient case fails; strict cases are reported, not gated,
            unless --strict-min gives a minimum number of passing cases
  cosim     any program mismatches or breaks the memory protocol
  bench     any checksum or region result disagrees

--defs passes extra iverilog arguments to every build of the core under test
(NX68_DEFS), e.g. --defs=-DNX68_FAST_MUL=1 for the DSP multiplier.

Runs under Linux. Results go to build/regress/ (JSON per stage and
summary.json).
"""
import argparse
import json
import os
import re
import subprocess
import sys
import time

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
OUT = os.path.join(ROOT, "build", "regress")

UNIT = ["test_idec", "test_shift", "test_mul", "test_div"]
DIRECTED = ["test_directed"]


def run(cmd, log, cwd=ROOT, env=None):
    t = time.time()
    with open(log, "w") as f:
        r = subprocess.run(cmd, cwd=cwd, stdout=f, stderr=subprocess.STDOUT, text=True,
                           env={**os.environ, **(env or {})})
    return r.returncode, time.time() - t, open(log).read()


def make_tests(targets):
    """Run Makefile test targets; each must exit 0 and print ALL ... PASSED."""
    res, ok = {}, True
    for t in targets:
        rc, dt, out = run(["make", "-s", t], os.path.join(OUT, f"{t}.log"))
        failed = [l for l in out.splitlines() if re.search(r"MISMATCH|FAIL|[Ee]rror", l)]   # for the report
        passed = rc == 0 and re.search(r"ALL .*PASSED", out)
        res[t] = {"ok": bool(passed), "failures": failed[:5], "seconds": round(dt, 1)}
        ok &= bool(passed)
    bad = [t for t in res if not res[t]["ok"]]
    return ok, f"{len(targets) - len(bad)}/{len(targets)} pass" + (f" (failing: {' '.join(bad)})" if bad else ""), res


def stage_unit(a):
    return make_tests(UNIT)


def stage_directed(a):
    return make_tests(DIRECTED)


def stage_timing(a):
    script = os.path.join(ROOT, "tb", "timing", "m68k_cycles.py")
    rc, dt, out = run([sys.executable, script], os.path.join(OUT, "timing.log"))
    m = re.search(r"^total\s+(\d+)/(\d+)\s+(\d+)/(\d+)\s+(\d+)/(\d+)", out, re.M)
    rc2, dt2, out2 = run([sys.executable, script, "--approx"], os.path.join(OUT, "timing_approx.log"))
    m2 = re.search(r"^total\s+(\d+)/(\d+)\s+[\d.]+\s+([\d.]+) % equal", out2, re.M)
    ok = rc == 0 and m is not None and m.group(1) == m.group(2) and m.group(3) == m.group(4)
    text = (f"model {m.group(1)}/{m.group(2)} without an exception, {m.group(3)}/{m.group(4)} "
            f"with one" if m else "no totals")
    if m2:
        text += f"; approx() the 68000's in {m2.group(1)}/{m2.group(2)} ({m2.group(3)} %)"
    res = {"model": m.groups() if m else None, "approx": m2.groups() if m2 else None,
           "seconds": round(dt + dt2, 1)}
    return ok, text, res


def stage_step(a):
    res = {}
    for mode in ("lenient", "strict"):
        js = os.path.join(OUT, f"step_{mode}.json")
        cmd = [sys.executable, os.path.join(ROOT, "tb", "step", "run_all_tests.py"),
               "--max", str(a.step_max), "-j", str(a.jobs), "--no-report", "--json-report", js]
        if mode == "strict":
            cmd.append("--strict")
        if os.path.exists(js):          # a run that fails before writing must not pass on old results
            os.remove(js)
        rc, dt, _ = run(cmd, os.path.join(OUT, f"step_{mode}.log"))
        s = json.load(open(js))["summary"] if os.path.exists(js) else {}
        res[mode] = {"passed": s.get("total_passed", 0), "total": s.get("total_cases", 0),
                     "categories": s.get("categories", {}), "seconds": round(dt, 1)}
    le, st = res["lenient"], res["strict"]
    ok = le["total"] > 0 and le["passed"] == le["total"]
    if a.strict_min is not None:
        ok &= st["passed"] >= a.strict_min
    cats = " ".join(f"{k}={v}" for k, v in sorted(st["categories"].items()))
    return ok, (f"lenient {le['passed']}/{le['total']}, strict {st['passed']}/{st['total']}"
                + (f" [{cats}]" if cats else "")), res


def stage_cosim(a):
    # against Musashi: programs without the constructs it does not model the
    # 68000's way; alone: every construct, checked against the 68000 trace
    # rules, the memory protocol and program completion
    res, ok = {}, True
    for mode in ("ref", "dut"):
        for lat in (0, 3):
            name = f"{mode}_l{lat}"
            js = os.path.join(OUT, f"cosim_{name}.json")
            cmd = [sys.executable, os.path.join(ROOT, "tb", "cosim", "run_cosim.py"),
                   "--seeds", str(a.cosim_seeds), "--dut-latency", str(lat), "-j", str(a.jobs),
                   "--json", js]
            cmd += ["--gen-args=--ref-compatible"] if mode == "ref" else ["--dut-only"]
            # endings in a double bus fault; jumps into the bus-error region
            # for a core that takes fetch bus errors
            defs = os.environ.get("NX68_DEFS", "").split()
            if mode == "dut":
                gen = ["--double-fault"]
                if "-DNX68_LEGACY" in defs or "-DNX68_FETCH_BERR=1" in defs:
                    gen.append("--fetch-berr")
                cmd += ["--gen-args=" + " ".join(gen)]
            rc, dt, out = run(cmd, os.path.join(OUT, f"cosim_{name}.log"))
            m = re.search(r"MISMATCH in (\d+)/(\d+)", out)
            good = rc == 0 and "all programs match" in out
            res[name] = {"ok": good, "mismatch": m.group(0) if m else None, "seconds": round(dt, 1)}
            ok &= good
    parts = [f"{k}: " + ("ok" if v["ok"] else (v["mismatch"] or "ERROR")) for k, v in res.items()]
    return ok, f"{a.cosim_seeds} programs each, " + ", ".join(parts), res


def stage_bench(a):
    js = os.path.join(OUT, "bench.json")
    cmd = [sys.executable, os.path.join(ROOT, "tb", "bench", "run_bench.py"), "--json", js,
           "-j", str(a.jobs)]
    if a.bench_cores:
        cmd += ["--cores"] + a.bench_cores
    if a.bench_baseline and os.path.exists(a.bench_baseline):
        cmd += ["--compare", a.bench_baseline]
    rc, dt, out = run(cmd, os.path.join(OUT, "bench.log"))
    m = re.search(r"^total\s+(\d+)", out, re.M)
    g = re.search(r"suite geomean ([\d.]+)", out)
    summary = f"suite total {m.group(1) if m else '?'} cycles (first core)"
    if g:
        summary += f", geomean vs baseline {g.group(1)}"
    return rc == 0, summary, {"log": os.path.join(OUT, "bench.log"), "json": js, "seconds": round(dt, 1)}


STAGES = {"unit": stage_unit, "directed": stage_directed, "timing": stage_timing,
          "step": stage_step, "cosim": stage_cosim, "bench": stage_bench}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter,
                                 epilog=__doc__.split("\n", 1)[1])
    ap.add_argument("--stages", nargs="+", choices=list(STAGES), default=list(STAGES))
    ap.add_argument("-j", "--jobs", type=int, default=os.cpu_count())
    ap.add_argument("--step-max", type=int, default=2500, help="vectors per instruction (max 2500)")
    ap.add_argument("--strict-min", type=int, default=None)
    ap.add_argument("--cosim-seeds", type=int, default=200)
    ap.add_argument("--bench-cores", nargs="+", default=None)
    ap.add_argument("--bench-baseline", default=os.path.join(ROOT, "tb", "bench", "baseline", "nx68.json"),
                    help="earlier run_bench.py --json output (default: the current core's baseline)")
    ap.add_argument("--defs", default=os.environ.get("NX68_DEFS", ""),
                    help="extra iverilog arguments for the core under test (NX68_DEFS)")
    a = ap.parse_args()
    os.environ["NX68_DEFS"] = a.defs
    if a.defs:
        print(f"NX68_DEFS: {a.defs}", flush=True)

    os.makedirs(OUT, exist_ok=True)
    summary, all_ok = {}, True
    for name in a.stages:
        t = time.time()
        print(f"[{name}] running ...", flush=True)
        ok, text, detail = STAGES[name](a)
        summary[name] = {"ok": ok, "summary": text, "detail": detail, "seconds": round(time.time() - t, 1)}
        all_ok &= ok
        print(f"[{name}] {'PASS' if ok else 'FAIL'}  {text}  ({time.time() - t:.0f} s)", flush=True)

    with open(os.path.join(OUT, "summary.json"), "w") as f:
        json.dump(summary, f, indent=1, sort_keys=True)
    print("\nREGRESSION " + ("PASS" if all_ok else "FAIL"))
    sys.exit(0 if all_ok else 1)


if __name__ == "__main__":
    main()
