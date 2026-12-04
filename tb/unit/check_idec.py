#!/usr/bin/env python3
# Copyright 2026 Necati Çakacı
# SPDX-License-Identifier: GPL-2.0-or-later
"""Check nx68_idec against two independent references, for all 65,536 opcodes:

  * binutils (m68k-linux-gnu-objdump -m m68k:68000): which opcodes are valid
    68000 instructions (every disagreement must be one of the known ones in
    KNOWN_ILLEGAL_HERE / KNOWN_LEGAL_HERE) and how many extension words each
    one has;
  * the single-step vectors (SingleStepTests): every opcode that occurs
    there must decode as a legal instruction (they were generated with MAME's
    microcoded 68000).

It also checks what the execute stage assumes about extension words: an
immediate operand (source, or BTST's destination) starts at word 0.

Input: idec_dump.txt from tb/unit/idec_dump_tb.v (opcode, class, priv, ext_n,
sk, sea, dk, dea, src_ext, dst_ext).
Runs under Linux.
"""
import os
import re
import subprocess
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
BUILD = os.path.join(ROOT, "build", "unit")
C_ILLEGAL, C_LINEA, C_LINEF = 27, 28, 29
SK_EA = DK_EA = 1
EA_IMM = 0o74
SLOT = 9   # opcode, 4 zero extension words, 4 NOPs: resynchronises every slot

# Opcodes on which the decoder and binutils may disagree, each for a known
# reason; any other disagreement, in either direction, fails the check.
KNOWN_ILLEGAL_HERE = {
    # SUBQ.B #n,An: the 68000 has no byte operations on address registers;
    # binutils decodes it (though not ADDQ.B #n,An)
    **{0x5108 | (d << 9) | r: "subq.b to An" for d in range(8) for r in range(8)},
    0x4AFC: "ILLEGAL: decoded as the illegal-instruction exception itself",
    0x4AFD: "binutils' swbeg.l assembler word, not a 68000 instruction",
}
KNOWN_LEGAL_HERE = {}


def objdump_lengths():
    """opcode -> length in words, or None if binutils does not decode it."""
    blob = bytearray()
    for op in range(65536):
        blob += op.to_bytes(2, "big") + bytes(8) + bytes.fromhex("4e71") * 4
    path = os.path.join(BUILD, "allops.bin")
    open(path, "wb").write(blob)
    out = subprocess.run(["m68k-linux-gnu-objdump", "-D", "-b", "binary", "-m", "m68k:68000", "-z",
                          "--adjust-vma=0", path], capture_output=True, text=True).stdout
    starts = {}
    lines = []
    for l in out.splitlines():
        m = re.match(r"\s*([0-9a-f]+):\t([0-9a-f ]+)\t(.*)", l)
        if m:
            lines.append((int(m.group(1), 16), m.group(3)))
    res = {}
    for i, (addr, text) in enumerate(lines):
        if addr % (SLOT * 2) == 0:
            op = addr // (SLOT * 2)
            nxt = lines[i + 1][0] if i + 1 < len(lines) else addr + 2
            res[op] = None if text.startswith(".short") else (nxt - addr) // 2
    return res


def step_opcodes():
    sys.path.insert(0, os.path.join(ROOT, "tb", "step"))
    from fault_rules import tests, V1
    ops = {}
    for f in sorted(os.listdir(V1)):
        if f.endswith(".json.bin"):
            for t in tests(os.path.join(V1, f)):
                ops.setdefault(t["initial"]["prefetch"][0], f[:-len(".json.bin")])
    return ops


def main():
    dump, desc = {}, {}
    for l in open(os.path.join(BUILD, "idec_dump.txt")):
        t = l.split()
        dump[int(t[0], 16)] = (int(t[1]), int(t[2]), int(t[3]))
        desc[int(t[0], 16)] = (int(t[4]), int(t[5], 8), int(t[6]), int(t[7], 8), int(t[8]), int(t[9]))
    ref = objdump_lengths()

    # legality against binutils (line A/F are "invalid" to binutils but are exceptions):
    # every disagreement must be a known one
    unexpected = []
    for name, ours_legal, known in (("illegal here, valid in binutils", False, KNOWN_ILLEGAL_HERE),
                                    ("legal here, invalid in binutils", True, KNOWN_LEGAL_HERE)):
        diff = [op for op, (cls, _, n) in dump.items()
                if op >> 12 not in (0xA, 0xF) and (cls != C_ILLEGAL) == ours_legal
                and (ref.get(op) is not None) != ours_legal]
        new = [op for op in diff if op not in known]
        gone = [op for op in known if op not in diff]
        print(f"{name}: {len(diff)} ({len(diff) - len(new)} known, {len(new)} unexpected)  "
              + " ".join("%04x" % x for x in new[:24]))
        if gone:   # binutils changed; the decoder is not wrong for that
            print(f"  note: {len(gone)} known differences no longer seen  "
                  + " ".join("%04x" % x for x in gone[:24]))
        unexpected += new
    # length of every opcode both consider legal
    lmis = [(op, 1 + n, ref[op]) for op, (cls, _, n) in dump.items()
            if cls not in (C_ILLEGAL, C_LINEA, C_LINEF) and ref.get(op) is not None and 1 + n != ref[op]]
    print(f"length mismatches: {len(lmis)}  " + " ".join("%04x:%d/%d" % x for x in lmis[:24]))
    # every opcode of the single-step vectors is legal here
    th = step_opcodes()
    thbad = [(op, name) for op, name in th.items()
             if dump[op][0] == C_ILLEGAL and name not in ("ILLEGAL",)]
    print(f"single-step opcodes: {len(th)}, decoded illegal here: {len(thbad)}  "
          + " ".join("%04x(%s)" % x for x in thbad[:20]))
    # immediates start at extension word 0 (nx68_exec reads them there)
    imm = [op for op, (sk, sea, dk, dea, sx, dx) in desc.items()
           if dump[op][0] not in (C_ILLEGAL, C_LINEA, C_LINEF) and
           ((sk == SK_EA and sea == EA_IMM and sx != 0) or (dk == DK_EA and dea == EA_IMM and dx != 0))]
    print(f"immediates not at extension word 0: {len(imm)}  " + " ".join("%04x" % x for x in imm[:24]))
    bad = len(unexpected) + len(lmis) + len(thbad) + len(imm)
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
