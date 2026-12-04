#!/usr/bin/env python3
# Copyright 2026 Necati Çakacı
# SPDX-License-Identifier: GPL-2.0-or-later
"""NX68 co-simulation: run random programs on the core and on Musashi and
compare their architectural traces instruction by instruction.

The reference is Musashi (tb/cosim/musashi, Karl Stenerud's 68000 emulator,
MIT), run by tb/cosim/musashi_tb.c in the environment of the core's
testbench. The DUT is rtl/ unless --dut-rtl says otherwise.

Each run generates programs with gen_prog.py, assembles them with the m68k
binutils, runs the core through tb/cosim/nx68_cosim_tb.v and the reference
through musashi_tb, and compares the traces. The core's trace has a record
per boundary; its records are merged into one per instruction (an
instruction and the exception sequences after it), as the reference writes
them. Timing never appears in a trace, so the core may run with any memory
latency (--dut-latency) and still match. Reference traces are cached per
(reference, program); the DUT's trace is kept only when the program fails
(--keep-traces keeps all; --discard-dut keeps none, nor the DUT's
simulator, for a DUT that is built once, as mutate.py's mutants are).

Musashi models neither bus errors nor some 68000 details the core follows
(gen_prog.py --ref-compatible leaves those out); --dut-only checks every
construct against the 68000 trace rules instead.

Examples:
  run_cosim.py --seeds 200 --gen-args=--ref-compatible   # rtl/ against Musashi
  run_cosim.py --seeds 50 --dut-latency 3 --gen-args=--ref-compatible
  run_cosim.py --seeds 200 --dut-only                     # all constructs, no reference
"""
import argparse
import concurrent.futures as cf
import glob
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
from collections import Counter

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
TB = os.path.join(ROOT, "tb")
BUILD = os.path.join(ROOT, "build", "cosim")
GEN = os.path.join(TB, "cosim", "gen_prog.py")
LINK = os.path.join(TB, "cosim", "link.ld")
AS = ["m68k-linux-gnu-as", "-m68000", "--register-prefix-optional"]
MUSASHI = os.path.join(TB, "cosim", "musashi")              # unchanged Musashi sources
MUSASHI_STUB = os.path.join(TB, "cosim", "musashi_stub")    # its configuration, FPU/PMMU stubs
MUSASHI_TB = os.path.join(TB, "cosim", "musashi_tb.c")


def core_files(rtl):
    """Core source files of an RTL tree (rtl/nx68_core.f)."""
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
    return sorted(glob.glob(os.path.join(rtl, "*.vh"))) + sorted(glob.glob(os.path.join(TB, "common", "*.vh")))


def sh(cmd, cwd=None, check=True):
    r = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True)
    if check and r.returncode != 0:
        raise RuntimeError(f"command failed: {' '.join(cmd)}\n{r.stdout}{r.stderr}")
    return r


def make_var(name):
    return sh(["make", "-s", f"print-{name}"], cwd=ROOT).stdout.strip().splitlines()[-1]


def file_hash(paths):
    h = hashlib.sha1()
    for p in paths:
        with open(p, "rb") as f:
            h.update(f.read())
    return h.hexdigest()[:12]


# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx builds
def build_musashi():
    """The reference: m68kmake generates Musashi's opcode handlers from
    m68k_in.c, then musashi_tb is built with them (once per source state)."""
    srcs = sorted(glob.glob(os.path.join(MUSASHI, "*"))) + \
        sorted(glob.glob(os.path.join(MUSASHI_STUB, "**", "*"), recursive=True)) + [MUSASHI_TB]
    srcs = [p for p in srcs if os.path.isfile(p)]
    key = file_hash(srcs)
    out = os.path.join(BUILD, f"musashi-{key}")
    exe = os.path.join(out, "musashi_tb")
    if not os.path.exists(exe):
        cc = os.environ.get("CC", "gcc")
        tmp = out + ".tmp"
        shutil.rmtree(tmp, ignore_errors=True)
        os.makedirs(tmp)
        sh([cc, "-O2", "-o", os.path.join(tmp, "m68kmake"), os.path.join(MUSASHI, "m68kmake.c")])
        sh([os.path.join(tmp, "m68kmake"), tmp, os.path.join(MUSASHI, "m68k_in.c")])
        # -w: Musashi's own sources warn (unused variables of other CPU types)
        sh([cc, "-O2", "-w", '-DMUSASHI_CNF="musashi_conf.h"', f"-I{tmp}", f"-I{MUSASHI_STUB}",
            f"-I{MUSASHI}", "-o", os.path.join(tmp, "musashi_tb"), MUSASHI_TB,
            os.path.join(MUSASHI, "m68kcpu.c"), os.path.join(tmp, "m68kops.c")])
        shutil.rmtree(out, ignore_errors=True)
        os.replace(tmp, out)
    return exe, f"musashi-{key}"


def build_sim(rtl, latency, name, defs=()):
    """defs: extra iverilog arguments (NX68_DEFS)."""
    iverilog = make_var("IVERILOG")
    srcs = core_files(rtl) + wrapper_files(rtl, defs)
    tbs = [os.path.join(TB, "common", "nx68_mem_model.v"), os.path.join(TB, "common", "nx68_dut.v"),
           os.path.join(TB, "cosim", "nx68_cosim_tb.v")]
    key = file_hash(srcs + include_files(rtl) + tbs) + f"-l{latency}"
    if defs:
        key += "-" + hashlib.sha1(" ".join(defs).encode()).hexdigest()[:6]
    out = os.path.join(BUILD, f"{name}-{key}.vvp")
    if not os.path.exists(out):
        sh([iverilog, "-g2005", f"-I{rtl}", f"-I{os.path.join(TB, 'common')}",
            f"-DMEM_LATENCY={latency}"] + list(defs) + ["-o", out] + srcs + tbs)
    return out, key


# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx programs
def build_program(seed, gen_args, pdir):
    base = os.path.join(pdir, f"p{seed}")
    if not os.path.exists(base + ".hex"):
        sh([sys.executable, GEN, "--seed", str(seed), "--out", base + ".s"] + gen_args)
        sh(AS + ["-o", base + ".o", base + ".s"])
        sh(["m68k-linux-gnu-ld", "-T", LINK, "-o", base + ".elf", base + ".o"])
        sh(["m68k-linux-gnu-objcopy", "-O", "binary", base + ".elf", base + ".bin"])
        data = open(base + ".bin", "rb").read()
        with open(base + ".hex.tmp", "w") as f:     # .hex marks a finished program
            f.write("\n".join(f"{b:02x}" for b in data) + "\n")
        os.replace(base + ".hex.tmp", base + ".hex")
        for ext in (".o", ".bin"):  # kept: .s, .elf (disassembly), .hex
            os.remove(base + ext)
    return base


def disasm_map(elf):
    """address -> (mnemonic, operands) for the whole image."""
    out = sh(["m68k-linux-gnu-objdump", "-d", elf]).stdout
    m = {}
    for line in out.splitlines():
        mm = re.match(r"\s*([0-9a-f]+):\t[0-9a-f ]+\t(\S+)\s*(.*)", line)
        if mm:
            m[int(mm.group(1), 16)] = (mm.group(2), mm.group(3))
    return m


# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx run
def run_sim(vvp_bin, vvp, base, trace, mem_seed, max_cycles):
    r = sh([vvp_bin, vvp, f"+IMAGE={base}.hex", f"+TRACE={trace}",
            f"+MEM_SEED={mem_seed}", f"+MAX_CYCLES={max_cycles}"], check=False)
    return r.stdout + r.stderr


def run_ref(exe, base, trace, max_cycles):
    """The reference's trace; an instruction takes at least 4 cycles."""
    sh([exe, f"+IMAGE={base}.hex", f"+TRACE={trace}", f"+MAX_INSNS={max_cycles // 4}"])


def stop_message(trace, out):
    """Why the testbench stopped without ending its trace (a checker such as
    the Wishbone one in tb/common/nx68_dut.v stops it), or None if it ended
    the trace."""
    if os.path.exists(trace) and parse_trace(trace)[1]:
        return None
    lines = [l.strip() for l in out.splitlines() if l.strip()]
    return next((l for l in lines if "PROTOCOL]" in l), lines[-1] if lines else "no output")


def unknown_at(recs):
    """Index of the first trace record with an unknown (x/z) value, or None.
    Only a broken core traces them; the trace rules cannot parse them."""
    for i, r in enumerate(recs):
        if any(re.search(r"[xXzZ]", t) for t in r.split() if t != "X"):
            return i
    return None


def end_check(recs, end):
    """How a DUT-only program must end, from the last value written to
    END_CELL (0x7FF0, gen_prog.py): END_MAGIC, STOP (END halt); 0xDF0000nn, a
    double bus fault after nn signalled bus errors. Returns an error or None."""
    cell = {}
    for r in recs:
        for a, v in split_rec(r)["W"].items():
            if a in ("7ff0", "7ff1", "7ff2", "7ff3"):
                cell[a] = int(v, 16)
    val = sum(cell.get(f"7ff{i}", 0) << (24 - 8 * i) for i in range(4))
    end = end or "no END record"
    if val >> 8 == 0xDF0000:
        berrs = re.search(r"berrs=(\d+)", end)
        if not end.startswith("END double_fault") or not berrs or int(berrs.group(1)) != val & 0xFF:
            return f"expected a double bus fault after {val & 0xFF} bus errors: {end}"
        return None
    if not end.startswith("END halt"):
        return f"did not finish: {end}"
    return None


def parse_trace(path):
    recs, end = [], None
    with open(path) as f:
        for line in f:
            if line.startswith("B "):
                recs.append(line.rstrip("\n"))
            elif line.startswith("END"):
                end = line.strip()
    return recs, end


FIELDS = ["n", "k", "ipc", "op", "npc"]


def split_rec(r):
    t = r.split()
    d = {"n": t[1], "k": t[2], "ipc": t[3], "op": t[4], "npc": t[5]}
    i = 6
    assert t[i] == "D"
    d.update({f"D{j}": t[i + 1 + j] for j in range(8)})
    i += 9
    assert t[i] == "A"
    d.update({f"A{j}": t[i + 1 + j] for j in range(7)})
    i += 8
    d["USP"], d["SSP"], d["SR"] = t[i + 1], t[i + 3], t[i + 5]
    w = t[i + 7:]
    d["V"] = "0"     # memory protocol violations
    if "V" in w:
        d["V"] = w[w.index("V") + 1]
        w = w[:w.index("V")]
    d["X"] = ""      # exception vectors taken
    if "X" in w:
        d["X"] = " ".join(w[w.index("X") + 1:])
        w = w[:w.index("X")]
    d["E"] = "0"     # bus errors the testbench signalled
    if "E" in w:
        d["E"] = w[w.index("E") + 1]
        w = w[:w.index("E")]
    d["W"] = dict(x.split("=") for x in w if "=" in x)
    if "OVERFLOW" in w:
        d["W"]["OVERFLOW"] = "1"
    return d


HANDLERS = (0x0400, 0x1000)  # gen_prog.py: every exception handler lies here


def taken_vector(d):
    """The exception a record's unit took, or None. The testbench lists every
    read in the vector table, operand reads included (a random pointer can
    reach it); an exception is the last such read and sends the unit on to a
    handler."""
    x = [int(v) for v in d["X"].split()]
    if x and HANDLERS[0] <= int(d["npc"], 16) < HANDLERS[1]:
        return x[-1]
    return None


def mask_group0(d):
    """Drop the words of a bus/address-error frame that the lenient
    single-step comparison leaves out too (fault address, IR, stacked PC at
    SSP+2..7, +10..13): their 68000 values depend on its microcode's timing."""
    if taken_vector(d) not in (2, 3):
        return d
    sp = int(d["SSP"], 16) & 0xFFFF
    skip = {(sp + o) & 0xFFFF for o in (2, 3, 4, 5, 6, 7, 10, 11, 12, 13)}
    d = dict(d)
    d["W"] = {a: v for a, v in d["W"].items() if a == "OVERFLOW" or int(a, 16) not in skip}
    return d


STATE = ["npc"] + [f"D{j}" for j in range(8)] + [f"A{j}" for j in range(7)] + ["USP", "SSP", "SR"]


def merge_units(recs):
    """The core's records (one per boundary) as the reference writes them, one
    per instruction: an instruction's record (k=1) takes those of the
    exception sequences after it (k=0), whose state is the unit's final state;
    the writes are merged (the last value per address), the vectors listed in
    order, the bus errors and protocol violations added up. Group-0 frames are
    masked per record first, where the record shows the frame's position."""
    # (in place: an interrupt storm merges thousands of records into one)
    units, xs = [], []
    for r in recs:
        d = mask_group0(split_rec(r))
        if d["k"] != "0" or not units:
            d["W"] = dict(d["W"])
            units.append(d)
            xs.append([d["X"]] if d["X"] else [])
            continue
        u = units[-1]
        for key in STATE:
            u[key] = d[key]
        u["W"].update(d["W"])
        if d["X"]:
            xs[-1].append(d["X"])
        u["E"] = str(int(u["E"]) + int(d["E"]))
        u["V"] = str(int(u["V"]) + int(d["V"]))
    for i, u in enumerate(units):
        u["n"] = str(i + 1)
        u["X"] = " ".join(xs[i])
    return units


def undefined_flags(d):
    """CCR bits (N Z V C = 8 4 2 1) the 68000 leaves undefined after a record's
    instruction, which the reference does not set as the 68000 does (the core
    follows the 68000, as the single-step tests check): DIVU/DIVS on overflow
    (N, Z; and C, which the 68000 clears and Musashi leaves) or divide by zero
    (N, Z, V, C), ABCD/SBCD/NBCD (N, V), CHK (N, Z, V, C). From the
    reference's record."""
    op = int(d["op"], 16)
    if (op & 0xF0C0) == 0x80C0:  # DIVU.W / DIVS.W
        if taken_vector(d) == 5:
            return 0xF
        return 0xD if int(d["SR"], 16) & 0x2 else 0
    if (op & 0xF1F0) in (0xC100, 0x8100) or (op & 0xFFC0) == 0x4800: # ABCD SBCD NBCD
        return 0xA
    if (op & 0xF1C0) == 0x4180:  # CHK.W
        return 0xF
    return 0


def mask_flags(d, m):
    """A record with the CCR bits m cleared in SR, and in the SR of the
    exception frames the record's unit pushed: SR first in each 3-word frame,
    the last frame at SSP (e.g. CHK's, then above it the trace exception's
    that follows it; one frame per vector listed, at most)."""
    d = dict(d)
    d["SR"] = "%04x" % (int(d["SR"], 16) & ~m)
    if taken_vector(d) is not None:
        d["W"] = dict(d["W"])
        for k in range(len(d["X"].split())):
            a = "%04x" % ((int(d["SSP"], 16) + 1 + 6 * k) & 0xFFFF)
            if a in d["W"]:
                d["W"][a] = "%02x" % (int(d["W"][a], 16) & ~m)
    return d


def compare(ref_path, dut_path):
    """The first difference between the reference's trace and the core's
    (merged), or None. The reference's records are already one per
    instruction, with group-0 frames masked (musashi_tb.c). Flags the 68000
    leaves undefined are not compared (undefined_flags), in the record of the
    instruction and in the following ones until both traces agree on them
    (gen_prog.py --ref-compatible sets them at once)."""
    ref, ref_end = parse_trace(ref_path)
    dut, dut_end = parse_trace(dut_path)
    ref = [split_rec(r) for r in ref]
    dut = merge_units(dut)
    suspect = 0
    for i in range(min(len(ref), len(dut))):
        a, b = ref[i], dut[i]
        m = suspect | undefined_flags(a)
        if m:
            suspect = m & (int(a["SR"], 16) ^ int(b["SR"], 16))
            a, b = mask_flags(a, m), mask_flags(b, m)
        op = int(a["op"], 16)
        if (op & 0xFFC0) == 0x4800 and op & 0x38:
            # NBCD <mem>: Musashi does not write a zero result (0 - 0 - X with X
            # clear), the 68000 does; memory holds 0 either way
            b = dict(b)
            b["W"] = {k: v for k, v in b["W"].items() if k in a["W"] or v != "00"}
        if a != b:
            diffs = [k for k in a if k != "W" and a[k] != b[k]]
            if a["W"] != b["W"]:
                diffs.append("W")
            return {"index": i, "diffs": diffs, "ref": a, "dut": b, "ref_prev": ref[max(0, i - 4):i]}
    if len(ref) != len(dut) or (ref_end or "").split()[:2] != (dut_end or "").split()[:2]:
        return {"index": min(len(ref), len(dut)), "diffs": ["length/end"],
                "ref_end": ref_end, "dut_end": dut_end, "ref_len": len(ref), "dut_len": len(dut)}
    return None


# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx trace rules
GROUP01 = {2, 3, 4, 8, 10, 11} # the instruction did not complete: no trace


def check_trace(recs):
    """68000 trace rules on one core's trace, independent of any reference:
    an instruction that starts with T set is followed by a trace exception
    (vector 9) unless it took a bus / address error, an illegal / privilege /
    line-A/F exception, or is STOP; after TRAP, TRAPV, CHK or divide-by-zero
    the trace follows that exception. The trace frame holds the SR and the next
    PC of the unit before it. Without T there is no trace exception. A unit in
    which the testbench signalled a bus error took the bus error exception.
    An instruction that starts in the bus-error region takes the bus error
    exception if its fetch ended in one (beyond the first 4 bytes of a 16-byte
    block), with a frame for a read in program space, the mode it ran in and
    that address; one that starts in the first 4 bytes may take it for an
    extension word, at the block's fifth byte.
    Returns (index, message) of the first violation, or None."""
    rs = [split_rec(r) for r in recs]
    for i, r in enumerate(rs):
        if r["E"] != "0" and taken_vector(r) != 2:
            return i, f"bus error signalled, not taken, at {r['ipc']} ({r['op']})"
        a = int(r["ipc"], 16)
        if r["k"] == "1" and a >> 20 == 0xB and r["E"] == "0":
            if taken_vector(r) != 2:
                if a & 0xC:
                    return i, f"fetch bus error at {r['ipc']} not taken"
                continue
            fa_exp = a if a & 0xC else (a & ~0xF) | 4
            sp = int(r["SSP"], 16) & 0xFFFF
            try:
                got = [int(r["W"]["%04x" % ((sp + k) & 0xFFFF)], 16) for k in range(6)]
            except KeyError:
                return i, f"fetch bus error at {r['ipc']}: frame not written at {sp:04x}"
            ssw = got[1] & 0x1F
            fa = (got[3] << 16) | (got[4] << 8) | got[5]
            s = (int(rs[i - 1]["SR"], 16) >> 13) & 1 if i > 0 else 1
            if ssw != (0x10 | (s << 2) | 0x2) or fa != fa_exp:
                return i, (f"fetch bus error at {r['ipc']}: status word {ssw:02x} fault address "
                           f"{fa:06x}, expected {0x10 | (s << 2) | 0x2:02x} {fa_exp:06x}")
    for i in range(1, len(rs) - 1):
        r, nxt = rs[i], rs[i + 1]
        if r["k"] != "1":
            continue
        t0 = (int(rs[i - 1]["SR"], 16) >> 15) & 1
        expect = bool(t0) and taken_vector(r) not in GROUP01 and r["op"] != "4e72"
        is_trace = nxt["k"] == "0" and nxt["X"].split()[:1] == ["9"]
        if expect and not is_trace:
            return i + 1, f"missing trace exception after {r['ipc']} ({r['op']})"
        if is_trace and not expect:
            return i + 1, f"unexpected trace exception after {r['ipc']} ({r['op']})"
        if is_trace:
            sp = int(nxt["SSP"], 16) & 0xFFFF
            w = nxt["W"]
            try:
                got = [int(w["%04x" % ((sp + k) & 0xFFFF)], 16) for k in range(6)]
            except KeyError:
                return i + 1, f"trace frame not written at {sp:04x}"
            sr = (got[0] << 8) | got[1]
            pc = (got[2] << 24) | (got[3] << 16) | (got[4] << 8) | got[5]
            # records hold 24-bit PCs; the stacked PC keeps all 32 bits
            if sr != (int(r["SR"], 16) & 0xA71F) or (pc & 0xFFFFFF) != int(r["npc"], 16):
                return i + 1, (f"trace frame SR {sr:04x} PC {pc:06x}, expected "
                               f"{int(r['SR'], 16) & 0xA71F:04x} {int(r['npc'], 16):06x}")
    return None


# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx coverage
SCC = {"st", "sf", "shi", "sls", "scc", "scs", "sne", "seq", "svc", "svs", "spl", "smi", "sge",
       "slt", "sgt", "sle", "shs", "slo"}
BCC = {"bra", "bhi", "bls", "bcc", "bcs", "bne", "beq", "bvc", "bvs", "bpl", "bmi", "bge", "blt",
       "bgt", "ble", "bhs", "blo"}
DIRECT = {"moveq": "MOVE.q", "nop": "NOP", "stop": "STOP", "reset": "RESET", "rts": "RTS",
          "rte": "RTE", "rtr": "RTR", "trapv": "TRAPV", "swap": "SWAP", "exg": "EXG", "tas": "TAS",
          "abcd": "ABCD", "sbcd": "SBCD", "nbcd": "NBCD", "lea": "LEA", "pea": "PEA", "jmp": "JMP",
          "jsr": "JSR", "unlk": "UNLINK", "linkw": "LINK", "trap": "TRAP", "chkw": "CHK",
          "divuw": "DIVU", "divsw": "DIVS", "muluw": "MULU", "mulsw": "MULS", "btst": "BTST",
          "bset": "BSET", "bclr": "BCLR", "bchg": "BCHG", "illegal": "ILLEGAL", "extw": "EXT.w",
          "extl": "EXT.l"}
ARITH = {"add": "ADD", "addi": "ADD", "addq": "ADD", "adda": "ADDA", "addx": "ADDX",
         "sub": "SUB", "subi": "SUB", "subq": "SUB", "suba": "SUBA", "subx": "SUBX",
         "and": "AND", "andi": "AND", "or": "OR", "ori": "OR", "eor": "EOR", "eori": "EOR",
         "cmp": "CMP", "cmpi": "CMP", "cmpm": "CMP", "cmpa": "CMPA", "neg": "NEG", "negx": "NEGX",
         "not": "NOT", "clr": "CLR", "tst": "TST", "asl": "ASL", "asr": "ASR", "lsl": "LSL",
         "lsr": "LSR", "rol": "ROL", "ror": "ROR", "roxl": "ROXL", "roxr": "ROXR",
         "move": "MOVE", "movea": "MOVEA", "movem": "MOVEM", "movep": "MOVEP"}


def classify(mn, ops):
    """objdump mnemonic -> the name of its single-step vector file (None if
    unknown)."""
    if mn in (".short", ".word"):
        v = int(ops.split()[0], 16) if ops.startswith("0x") else 0
        return {0xA: "ILLEGAL_LINEA", 0xF: "ILLEGAL_LINEF"}.get(v >> 12)
    if mn in DIRECT:
        return DIRECT[mn]
    if mn.startswith("db"):
        return "DBcc"
    if mn[:-1] in ("bsr",) or mn in ("bsrs", "bsrw"):
        return "BSR"
    if mn[:-1] in BCC:
        return "Bcc"
    if mn in SCC:
        return "Scc"
    if "%sr" in ops or "%ccr" in ops or "%usp" in ops:
        base = mn[:-1]
        if base in ("andi", "ori", "eori"):
            return base.upper() + ("toCCR" if "%ccr" in ops else "toSR")
        if base == "move":
            if ops.startswith("%sr"):
                return "MOVEfromSR"
            if ops.endswith("%sr"):
                return "MOVEtoSR"
            if ops.endswith("%ccr"):
                return "MOVEtoCCR"
            if ops.startswith("%usp"):
                return "MOVEfromUSP"
            if ops.endswith("%usp"):
                return "MOVEtoUSP"
    base, size = mn[:-1], mn[-1]
    if base in ARITH and size in "bwl":
        return f"{ARITH[base]}.{size}"
    return None


VECTOR_NAMES = {2: "bus-error", 3: "address-error", 4: "illegal", 5: "zero-divide", 6: "CHK",
                7: "TRAPV", 8: "privilege", 9: "trace", 10: "line-A", 11: "line-F",
                24: "spurious", **{24 + l: f"irq{l}" for l in range(1, 8)},
                **{32 + t: f"TRAP#{t}" for t in range(16)}}


# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx worker
def run_seed(job):
    seed, cfg = job
    pdir = cfg["pdir"]
    base = build_program(seed, cfg["gen_args"], pdir)
    dut_trace = os.path.join(cfg["dut_dir"], f"p{seed}.trace")
    out = run_sim(cfg["vvp_bin"], cfg["dut_vvp"], base, dut_trace, seed * 7919 + 1, cfg["max_cycles"])
    stop = stop_message(dut_trace, out)
    recs, end = parse_trace(dut_trace) if os.path.exists(dut_trace) else ([], None)
    unk = unknown_at(recs)
    # the DUT stopped early or traced unknown values: nothing else is worth checking
    diff = ({"index": len(recs), "diffs": [f"stopped: {stop}"]} if stop else
            {"index": unk, "diffs": ["unknown (x/z) values"]} if unk is not None else None)
    if cfg["dut_only"]:
        ref_trace = dut_trace
        if not diff:
            bad_end = end_check(recs, end)
            if bad_end:
                diff = {"index": len(recs), "diffs": [bad_end]}
        if not diff:
            bad = check_trace(recs)
            viol = [split_rec(r)["n"] for r in recs if " V " in r]
            if bad:
                diff = {"index": bad[0], "diffs": [bad[1]]}
            elif viol:
                diff = {"index": int(viol[0]), "diffs": ["memory protocol violation"]}
        res = {"seed": seed, "diff": diff}
    else:
        ref_trace = os.path.join(cfg["ref_cache"], f"p{seed}.trace")
        if not os.path.exists(ref_trace):
            run_ref(cfg["ref_exe"], base, ref_trace + ".tmp", cfg["max_cycles"])
            os.replace(ref_trace + ".tmp", ref_trace)
        ref_end = parse_trace(ref_trace)[1] or ""
        # a construct the reference does not model: nothing to compare
        res = {"seed": seed, "diff": diff or (None if ref_end.startswith("END unsupported")
                                              else compare(ref_trace, dut_trace))}
        if not res["diff"]:
            bad = check_trace(recs)
            if bad:
                res["diff"] = {"index": bad[0], "diffs": [bad[1]]}
    recs, end = parse_trace(ref_trace)
    res["ref_end"] = end
    res["boundaries"] = len(recs)
    dm = disasm_map(base + ".elf")
    cov = Counter()
    for r in recs:
        t = r.split()
        if t[2] == "1" and re.fullmatch(r"[0-9a-f]+", t[3] + t[4]): # not X (a broken DUT)
            op = int(t[4], 16)
            if op >> 12 in (0xA, 0xF): # objdump shows line-F words as FPU ops
                cov["ILLEGAL_LINEA" if op >> 12 == 0xA else "ILLEGAL_LINEF"] += 1
                continue
            ins = dm.get(int(t[3], 16))
            if ins:
                c = classify(*ins)
                cov[c or f"?{ins[0]}"] += 1
    res["coverage"] = cov
    vec = Counter()
    for r in recs:
        t = r.split()
        if "X" in t:
            x = t[t.index("X") + 1:]
            x = x[:x.index("V")] if "V" in x else x
            vec.update(int(v) for v in x if v.isdigit() and int(v) > 1)  # 0 1 = reset
    res["vectors"] = vec
    if res["diff"] and res["diff"].get("ref"):
        ipc = int(res["diff"]["ref"]["ipc"], 16)
        res["diff"]["asm"] = " ".join(dm.get(ipc, ("?", "")))
        res["diff"]["asm_prev"] = [" ".join(dm.get(int(p["ipc"], 16), ("?", "")))
                                   for p in res["diff"]["ref_prev"]]
    # A passing program's DUT trace is not needed again (it is never a cache)
    if not res["diff"] and not cfg["keep_traces"] and os.path.exists(dut_trace):
        os.remove(dut_trace)
    return res


def fmt_diff(res):
    d = res["diff"]
    lines = [f"  seed {res['seed']}: first difference at record {d['index']}: {', '.join(d['diffs'])}"]
    if "ref" in d:
        a, b = d["ref"], d["dut"]
        for p, s in zip(d["ref_prev"], d["asm_prev"]):
            lines.append(f"      {p['ipc']}  {s}")
        lines.append(f"    > {a['ipc']}  {d['asm']}      (the record of this instruction)")
        for k in d["diffs"]:
            if k == "W":
                keys = sorted(set(a["W"]) | set(b["W"]))
                w = [f"{x}: ref={a['W'].get(x, '--')} dut={b['W'].get(x, '--')}"
                     for x in keys if a["W"].get(x) != b["W"].get(x)]
                lines.append("      writes differ: " + "; ".join(w[:8]))
            else:
                # a merged record can list many vectors (an interrupt storm)
                cut = lambda v: v if len(v) <= 60 else v[:60] + f"... ({len(v.split())} values)"
                lines.append(f"      {k:4s} ref={cut(a[k])} dut={cut(b[k])}")
    elif "ref_len" in d:
        lines.append(f"      ref: {d.get('ref_len')} records, {d.get('ref_end')}")
        lines.append(f"      dut: {d.get('dut_len')} records, {d.get('dut_end')}")
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dut-rtl", default=os.path.join(ROOT, "rtl"))
    ap.add_argument("--seeds", type=int, default=100)
    ap.add_argument("--seed-start", type=int, default=1)
    ap.add_argument("--dut-latency", type=int, default=0)
    ap.add_argument("--max-cycles", type=int, default=500000,
                    help="per program; generated programs finish in about 10-30k cycles")
    ap.add_argument("--gen-args", default="", help="extra arguments for gen_prog.py")
    ap.add_argument("-j", "--jobs", type=int, default=os.cpu_count())
    ap.add_argument("--dut-only", action="store_true",
                    help="no reference: check the DUT against the 68000 trace rules, the memory "
                         "protocol and program completion (for constructs the reference does not "
                         "model)")
    ap.add_argument("--keep-traces", action="store_true",
                    help="keep the DUT traces of passing programs too (by default only those of "
                         "failing programs stay in build/cosim/dut_traces)")
    ap.add_argument("--discard-dut", action="store_true",
                    help="at the end, delete the DUT's simulator and every DUT trace, failing "
                         "programs' too (for a DUT built once, such as mutate.py's mutants)")
    ap.add_argument("--json", help="write results as JSON")
    ap.add_argument("--stop-after", type=int, default=5, help="list at most this many failing seeds")
    a = ap.parse_args()

    os.makedirs(BUILD, exist_ok=True)
    ref_exe, ref_key = (None, "none") if a.dut_only else build_musashi()
    dut_vvp, dut_key = build_sim(os.path.abspath(a.dut_rtl), a.dut_latency, "dut",
                                 os.environ.get("NX68_DEFS", "").split())
    gen_args = a.gen_args.split()
    gkey = file_hash([GEN, LINK]) + "-" + hashlib.sha1(a.gen_args.encode()).hexdigest()[:6]
    pdir = os.path.join(BUILD, "programs", gkey)
    ref_cache = os.path.join(BUILD, "ref_traces", f"{ref_key}-{gkey}")
    dut_dir = os.path.join(BUILD, "dut_traces", f"{dut_key}-{gkey}")
    for d in (pdir, ref_cache, dut_dir):
        os.makedirs(d, exist_ok=True)

    cfg = {"pdir": pdir, "gen_args": gen_args, "ref_exe": ref_exe, "dut_vvp": dut_vvp,
           "ref_cache": ref_cache, "dut_dir": dut_dir, "max_cycles": a.max_cycles,
           "vvp_bin": make_var("VVP"), "dut_only": a.dut_only, "keep_traces": a.keep_traces}
    seeds = range(a.seed_start, a.seed_start + a.seeds)
    print("reference: " + ("none (--dut-only)" if a.dut_only else f"Musashi ({MUSASHI})"))
    print(f"dut:       {os.path.abspath(a.dut_rtl)} (latency {a.dut_latency})")
    print(f"programs:  {len(seeds)} seeds from {a.seed_start}, {a.jobs} jobs")

    results = []
    with cf.ProcessPoolExecutor(max_workers=a.jobs) as ex:
        for res in ex.map(run_seed, [(s, cfg) for s in seeds]):
            results.append(res)

    fails = [r for r in results if r["diff"]]
    ends = Counter((r["ref_end"] or "none").split()[1] if r["ref_end"] else "none" for r in results)
    cov = Counter()
    for r in results:
        cov.update(r["coverage"])
    insns = sum(v for v in cov.values())
    names = sorted(x[:-len(".json.bin")] for x in os.listdir(os.path.join(TB, "step", "SingleStepTests", "v1")))
    hit = [n for n in names if cov.get(n)]
    miss = [n for n in names if not cov.get(n)]

    print(f"\ncompared: {len(results)} programs, {sum(r['boundaries'] for r in results)} records, "
          f"{insns} instructions")
    print(f"reference program endings: {dict(ends)}")
    print(f"single-step classes exercised: {len(hit)}/{len(names)}"
          + (f"  missing: {' '.join(miss)}" if miss else ""))
    vec = Counter()
    for r in results:
        vec.update(r["vectors"])
    print("exception vectors taken: " + ", ".join(
        f"{VECTOR_NAMES.get(v, v)} {n}" for v, n in sorted(vec.items())))
    unk = {k: v for k, v in cov.items() if k.startswith("?")}
    if unk:
        print(f"unclassified mnemonics: {dict(unk)}")
    # (with --dut-only the trace is the DUT's: a program it does not finish is a failure above)
    unfinished = [] if a.dut_only else \
        [r["seed"] for r in results if not (r["ref_end"] or "").startswith("END halt")]
    if unfinished:
        # a program the reference cannot finish is a generator or testbench problem
        print(f"\nREFERENCE DID NOT FINISH seeds {unfinished[:20]}")
    if fails:
        where = "deleted, --discard-dut" if a.discard_dut else dut_dir
        print(f"\nMISMATCH in {len(fails)}/{len(results)} programs (DUT traces: {where})")
        for r in fails[:a.stop_after]:
            print(fmt_diff(r))
    else:
        print("\nall programs match")
    if a.discard_dut:
        shutil.rmtree(dut_dir, ignore_errors=True)
        if os.path.exists(dut_vvp):
            os.remove(dut_vvp)
    else:
        try:
            os.rmdir(dut_dir) # only if no trace was kept
        except OSError:
            pass

    if a.json:
        with open(a.json, "w") as f:
            json.dump({"programs": len(results), "failed": [r["seed"] for r in fails],
                       "instructions": insns, "coverage": dict(cov),
                       "vectors": {str(k): v for k, v in sorted(vec.items())},
                       "ends": dict(ends), "unfinished": unfinished}, f, indent=1)
    sys.exit(1 if fails or unfinished else 0)


if __name__ == "__main__":
    main()
