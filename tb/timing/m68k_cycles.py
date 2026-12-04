#!/usr/bin/env python3
# Copyright 2026 Necati Çakacı
# SPDX-License-Identifier: GPL-2.0-or-later
"""68000 instruction timing: the clock count of one instruction, from its
opcode, its extension words and the outcome of its execution (register
values, branch taken). A reference model for NX68's approximate 68000 speed
(nx68_pace), from the instruction execution times of the MC68000 user's
manual (section 8), J. Cwik's exact DIVU/DIVS algorithms, and the single-
step vectors where a table was not enough (ANDI.L #,Dn, CHK with a negative
register).

Run as a script it checks the model against the clock counts of the
single-step vectors (tb/step/SingleStepTests/v1) and prints how many it matches
per instruction file, split into cases without an exception, with an
exception the instruction raises itself (TRAP, TRAPV, CHK, divide by zero,
illegal, line A/F, privilege violation) and with an address error (not
modelled). The exit status is 1 if a case of the first two kinds differs.

  python3 tb/timing/m68k_cycles.py [--max N] [--files NAME...] [--show K]

cycles(op, ext, st) takes
  op   the opcode word
  ext  the extension words (a list, as many as the instruction has)
  st   what execution decided: a dict with any of
         'taken'   Bcc/DBcc: the branch was taken
         'dbexp'   DBcc: the counter expired
         'cc'      Scc: the condition was true
         'count'   shift/rotate by register: the count (register value)
         'src'     MULx/DIVx/CHK: the source operand (16 bits)
         'dst'     DIVx: the dividend (32 bits); CHK: the register
         'bit'     BCHG/BCLR/BSET on Dn: the bit number
         'n'       MOVEM: the number of registers
         'trap'    TRAPV/DIVx: the instruction trapped
         'user'    the instruction began in user mode
and returns the clock count, or None where the model has no answer.
"""
import argparse
import collections
import glob
import os
import sys

# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx EA
# effective address calculation time, (byte/word, long)
EA_T = {"dn": (0, 0), "an": (0, 0), "ind": (4, 8), "pi": (4, 8), "pd": (6, 10),
        "d16": (8, 12), "d8": (10, 14), "aw": (8, 12), "al": (12, 16),
        "pc16": (8, 12), "pc8": (10, 14), "imm": (4, 8)}


def ea_kind(m, r):
    return (["dn", "an", "ind", "pi", "pd", "d16", "d8"][m] if m < 7 else
            ["aw", "al", "pc16", "pc8", "imm", None, None, None][r])


def ea_t(kind, long_):
    return EA_T[kind][1 if long_ else 0]


# MOVE: rows source kind, columns destination kind (Dn, An, (An), (An)+,
# -(An), d16(An), d8(An,Xn), abs.W, abs.L)
MOVE_DST = ["dn", "an", "ind", "pi", "pd", "d16", "d8", "aw", "al"]
MOVE_BW = {
    "dn": [4, 4, 8, 8, 8, 12, 14, 12, 16], "an": [4, 4, 8, 8, 8, 12, 14, 12, 16],
    "ind": [8, 8, 12, 12, 12, 16, 18, 16, 20], "pi": [8, 8, 12, 12, 12, 16, 18, 16, 20],
    "pd": [10, 10, 14, 14, 14, 18, 20, 18, 22], "d16": [12, 12, 16, 16, 16, 20, 22, 20, 24],
    "d8": [14, 14, 18, 18, 18, 22, 24, 22, 26], "aw": [12, 12, 16, 16, 16, 20, 22, 20, 24],
    "al": [16, 16, 20, 20, 20, 24, 26, 24, 28], "pc16": [12, 12, 16, 16, 16, 20, 22, 20, 24],
    "pc8": [14, 14, 18, 18, 18, 22, 24, 22, 26], "imm": [8, 8, 12, 12, 12, 16, 18, 16, 20]}
MOVE_L = {
    "dn": [4, 4, 12, 12, 12, 16, 18, 16, 20], "an": [4, 4, 12, 12, 12, 16, 18, 16, 20],
    "ind": [12, 12, 20, 20, 20, 24, 26, 24, 28], "pi": [12, 12, 20, 20, 20, 24, 26, 24, 28],
    "pd": [14, 14, 22, 22, 22, 26, 28, 26, 30], "d16": [16, 16, 24, 24, 24, 28, 30, 28, 32],
    "d8": [18, 18, 26, 26, 26, 30, 32, 30, 34], "aw": [16, 16, 24, 24, 24, 28, 30, 28, 32],
    "al": [20, 20, 28, 28, 28, 32, 34, 32, 36], "pc16": [16, 16, 24, 24, 24, 28, 30, 28, 32],
    "pc8": [18, 18, 26, 26, 26, 30, 32, 30, 34], "imm": [12, 12, 20, 20, 20, 24, 26, 24, 28]}

# JMP, JSR, LEA, PEA by control EA kind; MOVEM base, memory to registers
# and registers to memory
CTL = {"ind": (8, 16, 4, 12, 12, 8), "d16": (10, 18, 8, 16, 16, 12),
       "d8": (14, 22, 12, 20, 18, 14), "aw": (10, 18, 8, 16, 16, 12),
       "al": (12, 20, 12, 20, 20, 16), "pc16": (10, 18, 8, 16, 16, None),
       "pc8": (14, 22, 12, 20, 18, None), "pi": (None, None, None, None, 12, None),
       "pd": (None, None, None, None, None, 8)}


# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx data-dependent parts
def mulu_n(src):
    return bin(src & 0xFFFF).count("1")


def muls_n(src):
    v = (src & 0xFFFF) << 1
    return sum(((v >> i) & 1) != ((v >> (i + 1)) & 1) for i in range(16))


def divu_cycles(dividend, divisor):
    """DIVU without the EA: J. Cwik's exact algorithm (divisor != 0)."""
    dividend &= 0xFFFFFFFF
    divisor &= 0xFFFF
    if (dividend >> 16) >= divisor:
        return 10  # overflow
    mc = 38
    hd = divisor << 16
    for _ in range(15):
        t = dividend
        dividend = (dividend << 1) & 0xFFFFFFFF
        if t & 0x80000000:
            dividend = (dividend - hd) & 0xFFFFFFFF
        else:
            mc += 2
            if dividend >= hd:
                dividend = (dividend - hd) & 0xFFFFFFFF
                mc -= 1
    return mc * 2


def divs_cycles(dividend, divisor):
    """DIVS without the EA: J. Cwik's exact algorithm (divisor != 0)."""
    dividend = dividend - (1 << 32) if dividend & 0x80000000 else dividend
    divisor = divisor - (1 << 16) if divisor & 0x8000 else divisor
    mc = 6
    if dividend < 0:
        mc += 1
    if (abs(dividend) >> 16) >= abs(divisor):
        return (mc + 2) * 2  # overflow
    aq = abs(dividend) // abs(divisor)
    mc += 55
    if divisor >= 0:
        mc += -1 if dividend >= 0 else 1
    for _ in range(15):
        if not (aq & 0x8000):
            mc += 1
        aq = (aq << 1) & 0xFFFF
    return mc * 2


def sext16(v):
    v &= 0xFFFF
    return v - 0x10000 if v & 0x8000 else v


def privileged(op):
    """To SR (ANDI, EORI, ORI, MOVE), MOVE USP, RESET, STOP, RTE."""
    return (op in (0x027C, 0x0A7C, 0x007C, 0x4E70, 0x4E72, 0x4E73)
            or op & 0xFFC0 == 0x46C0 or op & 0xFFF0 == 0x4E60)


# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx the model
def cycles(op, ext, st):
    """68000 clocks of one instruction, with the exception processing of TRAP,
    TRAPV, CHK, a divide by zero, illegal and line A/F instructions and
    privilege violations (not of address errors, bus errors, interrupts and
    trace); None where the model has no answer."""
    hi = op >> 12
    m, r = (op >> 3) & 7, op & 7
    ek = ea_kind(m, r)
    size = (op >> 6) & 3  # 0 b, 1 w, 2 l in most groups
    L = size == 2
    if st.get("user") and privileged(op):
        return 34

    # 0000: immediate ops, bit ops, MOVEP
    if hi == 0x0:
        if op & 0x0100:
            if m == 1:                      # MOVEP
                return 24 if op & 0x40 else 16
            kind = (op >> 6) & 3            # BTST BCHG BCLR BSET, bit number in Dn
            if ek == "dn":
                big = st.get("bit", 0) & 31 >= 16
                return [6, 6 + 2 * big, 8 + 2 * big, 6 + 2 * big][kind]
            if ek == "imm":                 # BTST Dn,#imm
                return 10
            return [4, 8, 8, 8][kind] + ea_t(ek, False)
        sel = (op >> 9) & 7
        if sel == 4:                        # static bit ops, bit number in ext0
            kind = (op >> 6) & 3
            if ek == "dn":
                big = ext[0] & 31 >= 16
                return [10, 10 + 2 * big, 12 + 2 * big, 10 + 2 * big][kind]
            return [8, 12, 12, 12][kind] + ea_t(ek, False)
        if ek == "imm":                     # to CCR / SR
            return 20
        # ORI ANDI SUBI ADDI (EORI) CMPI
        if sel == 6:                        # CMPI
            if ek == "dn":
                return 14 if L else 8
            return (12 if L else 8) + ea_t(ek, L)
        if ek == "dn":
            if L:
                return 16                   # ANDI.L too (the vectors)
            return 8
        return (20 if L else 12) + ea_t(ek, L)

    # 0001-0011: MOVE, MOVEA
    if hi in (1, 2, 3):
        L = hi == 2
        dm, dr = (op >> 6) & 7, (op >> 9) & 7
        dk = ea_kind(dm, dr)
        return (MOVE_L if L else MOVE_BW)[ek][MOVE_DST.index(dk)]

    # 0100: miscellaneous
    if hi == 0x4:
        if op == 0x4E71: return 4                           # NOP
        if op == 0x4E70: return 132                         # RESET
        if op == 0x4E72: return 4                           # STOP
        if op == 0x4E73: return 20                          # RTE
        if op == 0x4E75: return 16                          # RTS
        if op == 0x4E76: return 34 if st.get("trap") else 4 # TRAPV
        if op == 0x4E77: return 20                          # RTR
        if op & 0xFFF0 == 0x4E40: return 34                 # TRAP
        if op & 0xFFF8 == 0x4E50: return 16                 # LINK
        if op & 0xFFF8 == 0x4E58: return 12                 # UNLK
        if op & 0xFFF0 == 0x4E60: return 4                  # MOVE USP
        if op & 0xFFC0 == 0x4E80: return CTL[ek][1]         # JSR
        if op & 0xFFC0 == 0x4EC0: return CTL[ek][0]         # JMP
        if op & 0xFFF8 == 0x4840: return 4                  # SWAP
        if op & 0xFFB8 == 0x4880: return 4                  # EXT
        if op & 0xF1C0 == 0x41C0: return CTL[ek][2]         # LEA
        if op & 0xFFC0 == 0x4840: return CTL[ek][3]         # PEA
        if op & 0xFB80 == 0x4880:                           # MOVEM
            n = st.get("n", bin(ext[0]).count("1"))
            per = 8 if op & 0x40 else 4
            if op & 0x0400:                 # memory to registers
                return CTL[ek][4] + per * n
            return CTL[ek][5] + per * n
        if op & 0xF1C0 == 0x4180:           # CHK
            d, s = sext16(st["dst"]), sext16(st["src"])
            if d < 0:                       # 38 if Dn - src is positive
                dif = (d - s) & 0xFFFF      # as 16 bits, V ignored
                return (38 if 0 < dif < 0x8000 else 40) + ea_t(ek, False)
            return (38 if d > s else 10) + ea_t(ek, False)
        if op & 0xFFC0 == 0x40C0:           # MOVE from SR
            return 6 if ek == "dn" else 8 + ea_t(ek, False)
        if op & 0xFFC0 in (0x44C0, 0x46C0): # MOVE to CCR / SR
            return 12 + ea_t(ek, False)
        if op & 0xFFC0 == 0x4800:           # NBCD
            return 6 if ek == "dn" else 8 + ea_t(ek, False)
        if op & 0xFFC0 == 0x4AC0:           # TAS (ILLEGAL is 4AFC, below)
            if op == 0x4AFC:
                return 34
            return 4 if ek == "dn" else 10 + ea_t(ek, False)
        if op & 0xFF00 == 0x4A00:           # TST
            return 4 + ea_t(ek, L)
        if op & 0xF900 == 0x4000 and size != 3: # NEGX CLR NEG NOT
            if ek == "dn":
                return 6 if L else 4
            return (12 if L else 8) + ea_t(ek, L)
        return None

    # 0101: ADDQ SUBQ Scc DBcc
    if hi == 0x5:
        if size == 3:
            if m == 1:                      # DBcc
                if not st.get("taken") and not st.get("dbexp"):
                    return 12               # condition true
                return 14 if st.get("dbexp") else 10
            if ek == "dn":
                return 6 if st.get("cc") else 4
            return 8 + ea_t(ek, False)
        if ek == "dn":
            return 8 if L else 4
        if ek == "an":
            return 8
        return (12 if L else 8) + ea_t(ek, L)

    # 0110: Bcc BRA BSR
    if hi == 0x6:
        cond = (op >> 8) & 15
        if cond == 1:
            return 18                       # BSR
        if cond == 0 or st.get("taken"):
            return 10
        return 8 if op & 0xFF else 12

    # 0111: MOVEQ
    if hi == 0x7:
        return 4

    # 1000 OR/DIVU/DIVS/SBCD, 1100 AND/MULU/MULS/ABCD/EXG
    if hi in (0x8, 0xC):
        if size == 3:
            signed = bool(op & 0x100)
            if hi == 0xC:                   # MULU / MULS
                n = muls_n(st["src"]) if signed else mulu_n(st["src"])
                return 38 + 2 * n + ea_t(ek, False)
            if st.get("trap"):              # divide by zero
                return 38 + ea_t(ek, False)
            f = divs_cycles if signed else divu_cycles
            return f(st["dst"], st["src"]) + ea_t(ek, False)
        if op & 0x1F0 == 0x100:             # ABCD / SBCD
            return 18 if op & 8 else 6
        if hi == 0xC and op & 0x130 == 0x100: # EXG
            return 6
        return std_op(op, ek, size)

    # 1001 SUB, 1101 ADD (with SUBA/ADDA, SUBX/ADDX), 1011 CMP/CMPA/EOR/CMPM
    if hi in (0x9, 0xD, 0xB):
        if size == 3:                       # ADDA / SUBA / CMPA
            L = bool(op & 0x100)
            if hi == 0xB:
                return 6 + ea_t(ek, L)
            if L:
                return 6 + ea_t(ek, True) + (2 if ek in ("dn", "an", "imm") else 0)
            return 8 + ea_t(ek, False)
        if op & 0x130 == 0x100 and hi != 0xB: # ADDX / SUBX
            if op & 8:
                return 30 if L else 18
            return 8 if L else 4
        if hi == 0xB and op & 0x100:
            if m == 1:                      # CMPM
                return 20 if L else 12
            if ek == "dn":                  # EOR Dn,Dn
                return 8 if L else 4
            return (12 if L else 8) + ea_t(ek, L)
        if hi == 0xB:                       # CMP <ea>,Dn
            return (6 if L else 4) + ea_t(ek, L)
        return std_op(op, ek, size)

    # 1110: shifts and rotates
    if hi == 0xE:
        if size == 3:                       # memory, by one
            return 8 + ea_t(ek, False)
        if op & 0x20:
            n = st["count"] & 63
        else:
            n = (op >> 9) & 7 or 8
        return (8 if L else 6) + 2 * n

    # 1010 / 1111: line A / line F
    if hi in (0xA, 0xF):
        return 34
    return None


def std_op(op, ek, size):
    """ADD, SUB, AND, OR with a data register (not EOR, CMP)."""
    L = size == 2
    if op & 0x100:                          # Dn,<ea>
        return (12 if L else 8) + ea_t(ek, L)
    if L:                                   # <ea>,Dn
        return 6 + ea_t(ek, True) + (2 if ek in ("dn", "an", "imm") else 0)
    return 4 + ea_t(ek, False)


# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx what nx68_legacy sees
# nx68_pace (PACE = 1 in nx68_legacy) knows an instruction's opcode, the S
# bit it began with, whether its next PC is not the sequential one, and how
# many data words it moved; not its extension words or operands. Where the
# clock count depends on what it does not know, it takes these:
AVG_SHIFT    = 8      # shift count from a register (real code shifts by little)
AVG_MUL      = 54     # MULU, MULS: 38 + 2 x 8, half the bits
AVG_DIVU     = 116    # the means over operands without overflow
AVG_DIVS     = 139
AVG_CHK_TRAP = 39     # 38 or 40
AVG_SCC_DN   = 5      # 4 or 6
AVG_DBCC_NT  = 13     # not taken: 12 (condition true) or 14 (expired);
                      # DBT always 12, DBF (DBRA) always 14
AVG_BIT_BIG  = 1      # BCHG, BCLR, BSET on Dn: 2 more for bits 16-31


def approx(op, s, flow, nd):
    """The clocks nx68_pace gives an instruction: op the opcode, s the S bit
    it began with, flow its next PC is not the sequential one (Bcc, DBcc:
    taken; CHK, TRAPV, DIVU, DIVS: trapped), nd the data words it moved
    (MOVEM). Exact where these suffice, else with the means above; an
    encoding the model does not know counts as illegal (34)."""
    hi = op >> 12
    m, r = (op >> 3) & 7, op & 7
    ek = ea_kind(m, r)
    size = (op >> 6) & 3
    L = size == 2
    if not s and privileged(op):
        return 34
    if hi == 0xE and size != 3 and op & 0x20:    # shift count in a register
        return (8 if L else 6) + 2 * AVG_SHIFT
    if hi == 0xC and size == 3:                  # MULU, MULS
        return AVG_MUL + ea_t(ek, False)
    if hi == 0x8 and size == 3:                  # DIVU, DIVS
        return (38 if flow else AVG_DIVS if op & 0x100 else AVG_DIVU) + ea_t(ek, False)
    if op & 0xF1C0 == 0x4180:                    # CHK
        return (AVG_CHK_TRAP if flow else 10) + ea_t(ek, False)
    if hi == 0x5 and size == 3 and m == 0:       # Scc Dn
        return AVG_SCC_DN
    if hi == 0x5 and size == 3 and m == 1:       # DBcc
        cond = (op >> 8) & 15
        return 10 if flow else 12 if cond == 0 else 14 if cond == 1 else AVG_DBCC_NT
    if hi == 0x0 and ek == "dn" and (op & 0x100 or (op >> 9) & 7 == 4): # bit ops on Dn
        kind = (op >> 6) & 3
        base = [6, 6, 8, 6][kind] if op & 0x100 else [10, 10, 12, 10][kind]
        return base + (AVG_BIT_BIG if kind else 0)
    if op & 0xFB80 == 0x4880 and m >= 2:         # MOVEM: 4 per word
        return CTL[ek][4 if op & 0x400 else 5] + 4 * nd
    got = cycles(op, [0, 0, 0, 0], {"taken": flow, "trap": flow, "user": not s})
    return 34 if got is None else got


def case_times(t):
    """A vector's clock count and approx()'s for it; approx None when the
    instruction takes an address error (not modelled)."""
    op = t["initial"]["prefetch"][0]
    ext = ext_words(t)
    cat = category(t)
    if cat == "addr":
        return t["length"], None
    st = outcome(t, op, ext)
    flow = bool(st.get("taken")) or cat == "exc"
    nd = 0
    if op & 0xFB80 == 0x4880 and (op >> 3) & 7 >= 2:
        nd = bin(ext[0]).count("1") * (2 if op & 0x40 else 1)
    return t["length"], approx(op, not st["user"], flow, nd)


# xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx checking against the vectors
def ext_words(t):
    """The instruction's words after the opcode: the second prefetch word, then
    RAM from the recorded PC on."""
    ram = dict(t["initial"]["ram"])
    pc = t["initial"]["pc"]
    ws = [t["initial"]["prefetch"][1]]
    for k in range(4):
        a = (pc + 2 * k) & 0xFFFFFF
        ws.append((ram.get(a, 0) << 8) | ram.get(a + 1, 0))
    return ws


def outcome(t, op, ext):
    """What execution decided, from the recorded states (see cycles())."""
    i, f = t["initial"], t["final"]
    regs = [i[f"d{k}"] for k in range(8)]
    st = {}
    hi = op >> 12
    ea_m, ea_r = (op >> 3) & 7, op & 7
    if hi == 0x6 or (hi == 0x5 and (op >> 6) & 3 == 3 and ea_m == 1):
        # taken: the final PC is not the next instruction's (+4: prefetch)
        nlen = 4 if hi == 0x5 or not op & 0xFF else 2
        st["taken"] = f["pc"] != (i["pc"] - 4 + nlen + 4) & 0xFFFFFFFF
        if hi == 0x5 and st["taken"] is False:
            # DBcc: condition true, or the counter expired (Dn.w went to -1)
            st["dbexp"] = (f[f"d{ea_r}"] & 0xFFFF) == 0xFFFF and (i[f"d{ea_r}"] & 0xFFFF) == 0
    if hi == 0x5 and (op >> 6) & 3 == 3 and ea_m == 0:
        st["cc"] = (f[f"d{ea_r}"] & 0xFF) == 0xFF
    if hi == 0xE and (op >> 6) & 3 != 3:
        st["count"] = regs[(op >> 9) & 7]
    if hi == 0x0 and op & 0x0100 and ea_m == 0:
        st["bit"] = regs[(op >> 9) & 7]
    if (hi in (0x8, 0xC) and (op >> 6) & 3 == 3) or op & 0xF1C0 == 0x4180:
        st["src"] = source_word(t, op, ext)
        st["dst"] = regs[(op >> 9) & 7]
    st["user"] = not i["sr"] & 0x2000
    return st


def source_word(t, op, ext):
    """The 16-bit source operand of MULx/DIVx/CHK: from a register, the
    extension word, memory at a PC-relative address, or the vector's first
    data read."""
    i = t["initial"]
    m, r = (op >> 3) & 7, op & 7
    if m == 0:
        return i[f"d{r}"] & 0xFFFF
    if m == 7 and r == 4:
        return ext[0]
    if m == 7 and r in (2, 3):
        base = i["pc"] - 2     # the extension word's address
        if r == 2:
            ea = base + sext16(ext[0])
        else:
            x = ext[0] >> 12 & 7
            xv = i[f"d{x}"] if not ext[0] & 0x8000 else \
                i[f"a{x}"] if x < 7 else i["ssp" if i["sr"] & 0x2000 else "usp"]
            xv = xv if ext[0] & 0x800 else sext16(xv)
            ea = base + ((ext[0] & 0xFF) ^ 0x80) - 0x80 + xv
        ram = dict(i["ram"])
        ea &= 0xFFFFFF
        return (ram.get(ea, 0) << 8) | ram.get(ea + 1, 0)
    for tr in t["transactions"]:
        if tr[0] == "r" and tr[2] in (1, 5) and tr[4] == ".w":
            return tr[5]
    return None


def category(t):
    """'none' (no exception), 'addr' (address error) or 'exc' (another)."""
    ks = [tr[0] for tr in t["transactions"]]
    if "re" in ks or "we" in ks:
        return "addr"
    # an exception: a vector read, and the final PC is the handler (+4: prefetch)
    rd = {tr[3]: tr[5] for tr in t["transactions"]
          if tr[0] == "r" and tr[2] == 5 and tr[3] < 0x400}
    pc = (t["final"]["pc"] - 4) & 0xFFFFFF
    vec = any(a % 4 == 0 and a + 2 in rd and ((rd[a] << 16) | rd[a + 2]) & 0xFFFFFF == pc
              for a in rd)
    return "exc" if vec else "none"


def main():
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "step", "SingleStepTests"))
    from decode import decode_test # noqa: E402
    from struct import unpack_from # noqa: E402
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--max", type=int, default=2500, help="vectors per file")
    ap.add_argument("--files", nargs="*", help="instruction files (default: all)")
    ap.add_argument("--show", type=int, default=0, help="print this many misses per file")
    ap.add_argument("--approx", action="store_true",
                    help="check approx() instead: how often nx68_pace's count is the 68000's")
    a = ap.parse_args()
    if a.approx:
        return main_approx(a, decode_test, unpack_from)
    vdir = os.path.join(os.path.dirname(__file__), "..", "step", "SingleStepTests", "v1")
    files = sorted(glob.glob(os.path.join(vdir, "*.json.bin")))
    if a.files:
        files = [f for f in files if os.path.basename(f)[:-9] in a.files]
    tot = collections.Counter()
    print(f"{'file':14s}{'none':>12s}{'exception':>12s}{'addr error':>12s}   (matched / cases)")
    for path in files:
        name = os.path.basename(path)[:-9]
        content = open(path, "rb").read()
        magic, num = unpack_from("<II", content, 0)
        ptr = 8
        c = collections.Counter()
        shown = 0
        for _ in range(min(a.max, num)):
            ptr, t = decode_test(content, ptr)
            op = t["initial"]["prefetch"][0]
            ext = ext_words(t)
            cat = category(t)
            try:
                st = outcome(t, op, ext)
                st["trap"] = cat == "exc"
                got = cycles(op, ext, st)
            except (KeyError, TypeError, IndexError):
                got = None
            ok = got == t["length"]
            c[(cat, ok)] += 1
            tot[(cat, ok)] += 1
            if not ok and cat != "addr" and shown < a.show:
                shown += 1
                print(f"    miss {t['name']:36s} model {got} vector {t['length']}")
        cols = "".join(f"{c[(k, True)]:>6d}/{c[(k, True)] + c[(k, False)]:<5d}"
                       for k in ("none", "exc", "addr"))
        print(f"{name:14s}{cols}")
    print("total        " + "".join(f"{tot[(k, True)]:>6d}/{tot[(k, True)] + tot[(k, False)]:<5d}"
                                    for k in ("none", "exc", "addr")))
    return 1 if tot[("none", False)] or tot[("exc", False)] else 0


def main_approx(a, decode_test, unpack_from):
    """approx() against the vectors: per file the cases where it gives the
    68000's count, and the mean of |approx - 68000| over the others."""
    vdir = os.path.join(os.path.dirname(__file__), "..", "step", "SingleStepTests", "v1")
    files = sorted(glob.glob(os.path.join(vdir, "*.json.bin")))
    if a.files:
        files = [f for f in files if os.path.basename(f)[:-9] in a.files]
    n_all = eq_all = err_all = 0
    print(f"{'file':14s}{'equal':>14s}{'mean error':>12s}   (cases without an address error)")
    for path in files:
        name = os.path.basename(path)[:-9]
        content = open(path, "rb").read()
        magic, num = unpack_from("<II", content, 0)
        ptr = 8
        n = eq = err = 0
        for _ in range(min(a.max, num)):
            ptr, t = decode_test(content, ptr)
            exact, got = case_times(t)
            if got is None:
                continue
            n += 1
            eq += got == exact
            err += abs(got - exact)
        n_all, eq_all, err_all = n_all + n, eq_all + eq, err_all + err
        if n:
            print(f"{name:14s}{eq:>7d}/{n:<6d}{err / max(1, n - eq):>12.1f}")
    print(f"{'total':14s}{eq_all:>7d}/{n_all:<6d}{err_all / max(1, n_all - eq_all):>12.1f}"
          f"   {100.0 * eq_all / max(1, n_all):.2f} % equal")
    return 0


if __name__ == "__main__":
    sys.exit(main())
