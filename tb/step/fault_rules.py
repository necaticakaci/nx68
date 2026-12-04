#!/usr/bin/env python3
# Copyright 2026 Necati Çakacı
# SPDX-License-Identifier: GPL-2.0-or-later
"""Tabulate what the 68000 commits when an instruction takes an address error.

Reads the single-step vectors (tb/step/SingleStepTests/v1) and, for every case
that ends in an address error, records:
  * the faulting access (read or write, from the 're'/'we' bus transaction)
    and which operand it belongs to (source or destination EA);
  * for each address register used by a (An)+ or -(An) operand, whether it
    changed, by how much, relative to the initial value;
  * how many bus cycles completed before the fault.

The result is the ground truth for the controller's fault commit rules.
Usage:
  fault_rules.py [--files 'MOVE.*' ...] [--markdown out.md]
"""
import argparse
import fnmatch
import os
import sys
from collections import Counter, defaultdict
from struct import unpack_from

SST = os.path.join(os.path.dirname(os.path.abspath(__file__)), "SingleStepTests")
sys.path.insert(0, SST)
from decode import decode_test  # noqa: E402

V1 = os.path.join(SST, "v1")


def tests(path):
    content = open(path, "rb").read()
    magic, n = unpack_from("<II", content, 0)
    assert magic == 0x1A3F5D71
    ptr = 8
    for _ in range(n):
        ptr, t = decode_test(content, ptr)
        yield t


def areg(st, n):
    """A0..A7 of a state (A7 = SSP or USP by the S bit)."""
    if n < 7:
        return st["a%d" % n]
    return st["ssp"] if st["sr"] & 0x2000 else st["usp"]


def ea_fields(name, op):
    """(role, mode, reg) for the EA operands that use address-register
    post-increment or pre-decrement, per instruction family."""
    fam = name.split(".")[0]
    out = []
    if fam in ("ADDX", "SUBX", "ABCD", "SBCD") and op & 0x0008:
        # -(Ay),-(Ax): Ry in 2-0 (source), Rx in 11-9 (destination)
        out.append(("src", 4, op & 7))
        out.append(("dst", 4, (op >> 9) & 7))
        return out
    if fam == "CMP" and (op & 0xF138) == 0xB108:
        # CMPM (Ay)+,(Ax)+
        out.append(("src", 3, op & 7))
        out.append(("dst", 3, (op >> 9) & 7))
        return out
    if fam in ("MOVE", "MOVEA") or name.startswith("MOVE."):
        if (op >> 12) in (1, 2, 3):
            out.append(("src", (op >> 3) & 7, op & 7))
            out.append(("dst", (op >> 6) & 7, (op >> 9) & 7))
            return [x for x in out if x[1] in (3, 4)]
    m, r = (op >> 3) & 7, op & 7
    if m in (3, 4):
        out.append(("ea", m, r))
    return out


def classify(t, name):
    ini, fin = t["initial"], t["final"]
    op = ini["prefetch"][0]
    tr = t["transactions"]
    fault = [x for x in tr if x[0] in ("re", "we")]
    if not fault:
        return None
    f = fault[0]
    done = [x for x in tr[:tr.index(f)] if x[0] in ("r", "w", "t")]
    # data cycles completed before the fault (fc 1/5 = data), and program fetches
    data_before = sum(1 for x in done if x[2] in (1, 5))
    fields = ea_fields(name, op)
    deltas = []
    for role, mode, reg in fields:
        a0 = areg(ini, reg)
        # A7 in supervisor mode also receives the exception frame: skip it
        if reg == 7:
            deltas.append((role, mode, "A7"))
            continue
        d = (areg(fin, reg) - a0) & 0xFFFFFFFF
        if d & 0x80000000:
            d -= 1 << 32
        deltas.append((role, mode, d))
    return {"rw": "R" if f[0] == "re" else "W", "data_before": data_before,
            "deltas": tuple(deltas), "size": name.split(".")[1] if "." in name else "-"}


MODE = {3: "(An)+", 4: "-(An)"}


def ram_word(st, addr):
    m = {a: v for a, v in st["ram"]}
    return (m.get(addr, 0) << 8) | m.get(addr + 1, 0)


def frame(t, name):
    """Group-0 frame of an address-error case against the faulting access:
    stacked PC - opcode address, stacked fault address - bus address,
    stacked IR == opcode."""
    ini, fin = t["initial"], t["final"]
    tr = t["transactions"]
    fault = [x for x in tr if x[0] in ("re", "we")]
    if not fault:
        return None
    op_pc = (ini["pc"] - 4) & 0xFFFFFF
    sp = fin["ssp"]
    pc = (ram_word(fin, sp + 10) << 16) | ram_word(fin, sp + 12)
    fa = (ram_word(fin, sp + 2) << 16) | ram_word(fin, sp + 4)
    ir = ram_word(fin, sp + 6)
    ops = ini["prefetch"]
    return {"pc_off": (pc - op_pc) & 0xFFFFFF, "fa_off": (fa - fault[0][3]) & 0xFFFFFF,
            "ir": "op" if ir == ops[0] else ("pf1" if ir == ops[1] else "other"),
            "rw": "R" if fault[0][0] == "re" else "W"}


def frames(names):
    rows = []
    for n in names:
        agg = Counter()
        tot = 0
        for t in tests(os.path.join(V1, n + ".json.bin")):
            f = frame(t, n)
            if f is None:
                continue
            tot += 1
            op = t["initial"]["prefetch"][0]
            ea = f"{(op >> 3) & 7}"
            agg[(f["rw"], ea, f["pc_off"], f["fa_off"], f["ir"])] += 1
        for k, c in agg.most_common():
            rows.append((n,) + k + (c, tot))
    hdr = ("file", "rw", "ea mode", "stacked PC - opcode PC", "fault addr - bus addr", "IR", "cases", "of")
    w = [max(len(str(r[i])) for r in rows + [hdr]) for i in range(len(hdr))]
    print("  ".join(str(x).ljust(w[i]) for i, x in enumerate(hdr)))
    for r in rows:
        print("  ".join(str(x).ljust(w[i]) for i, x in enumerate(r)))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--files", nargs="*", default=["*"])
    ap.add_argument("--markdown")
    ap.add_argument("--frames", action="store_true",
                    help="tabulate group-0 frame contents instead of commit rules")
    a = ap.parse_args()

    names = sorted(f[:-len(".json.bin")] for f in os.listdir(V1) if f.endswith(".json.bin"))
    names = [n for n in names if any(fnmatch.fnmatch(n, p) for p in a.files)]
    if a.frames:
        return frames(names)
    rows = []
    for n in names:
        agg = defaultdict(Counter)
        total = 0
        for t in tests(os.path.join(V1, n + ".json.bin")):
            c = classify(t, n)
            if c is None:
                continue
            total += 1
            key = tuple((role, MODE.get(mode, mode)) for role, mode, _ in c["deltas"])
            val = (c["rw"], c["data_before"], tuple(d for _, _, d in c["deltas"]))
            agg[key][val] += 1
        if not total:
            continue
        for key, cnt in sorted(agg.items(), key=lambda kv: -sum(kv[1].values())):
            for (rw, db, ds), k in cnt.most_common():
                rows.append((n, " ".join(f"{r}={m}" for r, m in key) or "-", rw, db,
                             " ".join(str(d) for d in ds) or "-", k, total))
    hdr = ("file", "(An)+/-(An) operands", "fault", "data cycles before", "An deltas", "cases", "of")
    w = [max(len(str(r[i])) for r in rows + [hdr]) for i in range(len(hdr))]
    lines = ["  ".join(str(x).ljust(w[i]) for i, x in enumerate(hdr))]
    lines += ["  ".join(str(x).ljust(w[i]) for i, x in enumerate(r)) for r in rows]
    print("\n".join(lines))
    if a.markdown:
        with open(a.markdown, "w") as f:
            f.write("| " + " | ".join(hdr) + " |\n|" + "---|" * len(hdr) + "\n")
            for r in rows:
                f.write("| " + " | ".join(str(x) for x in r) + " |\n")


if __name__ == "__main__":
    main()
