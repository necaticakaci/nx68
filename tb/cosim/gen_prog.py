#!/usr/bin/env python3
# Copyright 2026 Necati Çakacı
# SPDX-License-Identifier: GPL-2.0-or-later
"""Random 68000 program generator for NX68 co-simulation.

Produces a GNU as (Motorola syntax) source file that exercises the whole 68000
instruction set in instruction *sequences* -- the thing the single-step suite
cannot see. The same seed always produces the same program.

Memory map (64 KB, the co-sim memory ignores address bits above 15):
    0x0000-0x03FF  vector table                         read-only
    0x0400-0x0FFF  runtime: start-up and handlers       read-only
    0x1000-0x5FFF  generated code                       read-only
    0x6000-0x7EFF  data area A (abs.W reachable)        read/write
    0x7F00-0x7FFF  control cells (NEXT_SEG, IRQ, BERR, END), written only at
                   their exact address (not through stray pointers)
    0x8000-0xBFFF  data area B                          read/write
    0xC000-0xDFFF  user stack       (top 0xDFF0)        read/write
    0xE000-0xFFFF  supervisor stack (top 0xFFF0)        read/write
Code being read-only means no self-modifying code, so prefetch depth cannot
change architectural results. Data accesses with address bits 23..20 = 0xB
(0xB00000-0xBFFFFF) end in a bus error (nx68_cosim_tb.v), except in
reference-compatible programs, which switch that off at start-up (a random
pointer can reach the region, and bus-error behaviour is what the reference
comparison leaves out).

Interrupts are raised by the program itself, at points that do not depend on
core timing: with the mask at 7 it writes 0xA50L to IRQ_CELL (IPL = L), waits
a few instructions, then lowers the mask (MOVE to SR, ANDI to SR, STOP, or the
switch to user mode). The interrupt must be taken right after the instruction
that lowers the mask; its handler releases IPL and returns with RTE. The
same handler serves vectors 64 + 8L and 24 (spurious interrupt), which a core
with an interrupt acknowledge can be given (nx68_dut.v, NX68_LEGACY).

Program structure: a sequence of segments. Each segment first stores the
address of the next one in NEXT_SEG. Every exception handler resets the
supervisor stack and continues at NEXT_SEG, so any fault simply ends the
current segment. TRAP #1 and trace exceptions return with RTE instead, which
exercises RTE. Segments always start in supervisor mode; a segment that drops
to user mode ends with TRAP #0. Only forward branches, bounded DBcc loops and
balanced subroutine calls are generated, so programs terminate. The last
segment releases IPL, writes END_MAGIC to END_CELL and executes STOP; with
--double-fault, four programs in five end instead in a double bus fault: they
write 0xDF0000nn to END_CELL (nn: the bus errors the testbench signals before
the core halts), move SSP into the bus-error region and take a TRAP, access
the region or execute RTE (2 bus errors: the first access, then the bus
error exception's first stack write), or move SSP to an odd address and take
a TRAP (0 bus errors: an odd stack pointer halts before any access).
"""
import argparse
import random

RO_END      = 0x6000
DATA_A      = (0x6000, 0x7E00)
NEXT_SEG    = 0x7F00
IRQ_CELL    = 0x7F10
BERR_CELL   = 0x7F20
BERR_BASE   = 0xB00000
END_CELL    = 0x7FF0
DATA_B      = (0x8000, 0xC000)
USP_TOP     = 0xDFF0
SSP_TOP     = 0xFFF0
END_MAGIC   = 0xC0DEDBAD

CONDS_B  = ["hi", "ls", "cc", "cs", "ne", "eq", "vc", "vs", "pl", "mi", "ge", "lt", "gt", "le"]
CONDS_ALL = ["t", "f"] + CONDS_B


class Gen:
    def __init__(self, seed, segments, seg_len, odd_addr_rate, exclude=(), no_trace=False,
                 ref_compat=False, fetch_berr=False, double_fault=False):
        self.r = random.Random(seed)
        self.seed = seed
        self.segments = segments
        self.seg_len = seg_len
        self.odd_rate = odd_addr_rate
        self.out = []
        self.lbl = 0
        self.recent = []          # recently written data registers
        self.reserved = set()     # registers the current construct must not clobber
        self.user_mode = False
        self.trace = False
        self.in_sub = False
        self.in_loop = False      # inside a DBcc body: A7 must not drift per iteration
        self.force_even = False   # the next EA must be aligned
        self.pending = []         # pointers stepped by the instruction being built
        # ref_compat: leave out what the reference (Musashi) does not model the
        # 68000's way: bus errors, address errors (what an instruction has
        # changed when it faults), BCD on invalid operands, STOP while tracing
        # (Musashi takes a trace exception after it, the 68000 none); and let
        # no flag the 68000 leaves undefined reach a later instruction
        # (undefined_flags())
        self.ref_compat = ref_compat
        self.double_fault = double_fault and not ref_compat
        self.no_trace = no_trace
        if ref_compat:
            exclude = tuple(exclude) + ("i_berr",)
        if ref_compat or not fetch_berr:
            exclude = tuple(exclude) + ("i_fetch_berr",)
        self.par = {a: "even" for a in self.PTRS}   # pointer parity (see ptr())
        self._exclude(exclude)

    def _exclude(self, exclude):
        # --exclude: drop instruction generators (e.g. to look past a known bug)
        unknown = set(exclude) - {n for n, _ in self.SIMPLE + self.COMPLEX}
        if unknown:
            raise ValueError(f"unknown generators: {sorted(unknown)}")
        self.SIMPLE = [(n, w) for n, w in self.SIMPLE if n not in exclude]
        self.COMPLEX = [(n, w) for n, w in self.COMPLEX if n not in exclude]

    # xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx utils
    def emit(self, s, setup=False):
        """setup: a line an operand needs before its instruction (a pointer
        or index load), which runs before the instruction's own steps."""
        self.out.append("    " + s)
        if not setup:
            for a in self.pending:
                self.par[a] = "unknown"
            self.pending = []

    def label(self, name):
        self.out.append(name + ":")

    def new_label(self, p="L"):
        self.lbl += 1
        return f"{p}{self.lbl}"

    def ch(self, seq, weights=None):
        return self.r.choices(seq, weights=weights, k=1)[0]

    def imm(self, size):
        r = self.r.random()
        if r < 0.25:
            v = self.r.choice([0, 1, -1, 0x7F, 0x80, 0x7FFF, 0x8000, 0x7FFFFFFF, 0x80000000, 0xFF, 0xFFFF])
        else:
            v = self.r.getrandbits(32)
        bits = {"b": 8, "w": 16, "l": 32}[size]
        return f"#0x{v & ((1 << bits) - 1):x}"

    def dreg(self, avoid=()):
        avoid = set(avoid) | self.reserved
        pool = [f"d{i}" for i in range(8) if f"d{i}" not in avoid]
        if self.recent and self.r.random() < 0.45:
            rec = [x for x in self.recent if x not in avoid]
            if rec:
                return self.r.choice(rec)
        return self.r.choice(pool)

    # Address registers. a0-a3 are pointers kept inside the data areas; a4/a5
    # are scratch registers that receive arbitrary values. Pointer parity is
    # tracked so that word/long accesses are usually aligned: an unaligned
    # access ends the segment with an address error, which is wanted now and
    # then but would otherwise dominate.
    PTRS = ("a0", "a1", "a2", "a3")
    SCRATCH = ("a4", "a5")

    def areg(self, avoid=(), allow_sp=False):
        """Any address register, for reads (e.g. a source operand)."""
        avoid = set(avoid) | self.reserved
        pool = [f"a{i}" for i in range(6) if f"a{i}" not in avoid]
        if allow_sp and not self.in_sub and not self.in_loop and self.r.random() < 0.1:
            return "a7"
        return self.r.choice(pool)

    def adst(self, avoid=()):
        """An address register that is about to receive an arbitrary value."""
        avoid = set(avoid) | self.reserved
        if self.r.random() < 0.85:
            pool = [a for a in self.SCRATCH if a not in avoid]
        else:
            pool = [a for a in self.PTRS if a not in avoid]
        a = self.r.choice(pool)
        self.clobber(a)
        return a

    def clobber(self, a):
        if a in self.par:
            self.par[a] = "unknown"

    def ptr(self, size, allow_sp=False, avoid=()):
        """A pointer for a memory access of `size`, realigned if needed. A
        pointer whose value is unknown (it received an arbitrary value, e.g. the
        USP) is always pointed back into a data area first: through it a write
        could land on a live return address. Reference programs use no A7
        operands (they could read an old exception frame, whose stacked flags
        may be undefined; i_stack still pushes and pops)."""
        if allow_sp and not self.ref_compat and not self.in_sub and not self.in_loop and self.r.random() < 0.1:
            return "a7"
        avoid = set(avoid) | self.reserved
        a = self.r.choice([p for p in self.PTRS if p not in avoid])
        # force_even does not trust the parity tracking, which does not follow
        # every instruction that changes an address register
        if self.force_even or self.par[a] == "unknown" or \
                (size != "b" and self.par[a] != "even" and (self.ref_compat or self.r.random() < 0.8)):
            self.repoint(a)
        return a

    def step(self, a, size):
        """Account for (An)+ / -(An) on a pointer. In reference programs the
        parity is no longer known: the step may lie in a block that does not
        run, or after a fault that ends the segment."""
        if a in self.par and size == "b":
            if self.ref_compat:
                self.pending.append(a)      # when the instruction is emitted
            else:
                self.par[a] = {"even": "odd", "odd": "even"}.get(self.par[a], "unknown")

    def join(self, before):
        """After a block that may not run (reference programs): a pointer whose
        parity the block changed is unknown."""
        if self.ref_compat:
            for a in self.par:
                if self.par[a] != before[a]:
                    self.par[a] = "unknown"

    def even_index(self, size):
        """An index register, usually loaded with a small even value first."""
        x = self.dreg()
        if size != "b" and (self.force_even or self.ref_compat or self.r.random() < 0.7):
            self.emit(f"moveq #{self.r.randrange(-32, 32) & ~1},{x}", setup=True)
            self.wrote(x)
        return x

    def wrote(self, reg):
        if reg.startswith("d"):
            self.recent = ([reg] + [x for x in self.recent if x != reg])[:3]
        else:
            self.clobber(reg)

    def data_addr(self, size, areas=(DATA_A, DATA_B)):
        lo, hi = self.ch(list(areas))
        a = self.r.randrange(lo, hi - 8)
        a &= ~1
        if size != "b" and not self.force_even and not self.ref_compat and self.r.random() < self.odd_rate:
            a |= 1
        return a

    # xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx addressing
    # kinds: all, data, mem, ctrl, alt, data_alt, mem_alt
    def ea(self, kind, size):
        modes = []
        if kind in ("all", "data", "alt", "data_alt"):
            modes.append(("dn", 30))
        if kind in ("all", "alt") and size != "b":
            modes.append(("an", 8))
        if kind in ("all", "data", "mem", "alt", "data_alt", "mem_alt"):
            modes += [("ind", 10), ("pi", 8), ("pd", 8)]
        modes += [("d16", 8), ("idx", 6), ("absw", 4), ("absl", 4)]
        if kind in ("all", "data", "mem", "ctrl"):
            modes += [("pcd", 3), ("pcx", 2)]
        if kind in ("all", "data"):
            modes.append(("imm", 8))
        if kind == "ctrl":
            modes = [m for m in modes if m[0] not in ("pi", "pd")]
            modes.append(("ind", 10))
        m = self.ch([x[0] for x in modes], [x[1] for x in modes])
        if m == "dn":
            return self.dreg()
        if m == "an":
            return self.areg()
        if m == "ind":
            return f"({self.ptr(size, allow_sp=True)})"
        if m == "pi":
            a = self.ptr(size, allow_sp=True)
            self.step(a, size)
            return f"({a})+"
        if m == "pd":
            a = self.ptr(size, allow_sp=True)
            self.step(a, size)
            return f"-({a})"
        if m == "d16":
            # (a scratch base can point anywhere, an old exception frame too)
            base = self.ptr(size) if (size != "b" or self.ref_compat or self.r.random() < 0.7) else self.areg()
            return f"({self.r.randrange(-64, 64) & ~1},{base})"
        if m == "idx":
            x = self.even_index(size) + self.ch([".w", ".w", ".l"])
            return f"({self.r.randrange(-32, 32) & ~1},{self.ptr(size)},{x})"
        if m == "absw":
            # data area A stays below the control cells; now and then the
            # read-only region (reads work, writes are dropped)
            area = DATA_A if self.r.random() < 0.9 else (0x0400, RO_END)
            return f"(0x{self.data_addr(size, (area,)):x}).w"
        if m == "absl":
            return f"(0x{self.data_addr(size):x}).l"
        if m == "pcd":
            return f"({self.r.randrange(-64, 64) & ~1},pc)"
        if m == "pcx":
            return f"({self.r.randrange(-16, 16) & ~1},pc,{self.even_index(size)}.w)"
        return self.imm(size)

    @staticmethod
    def is_dn(ea):
        return len(ea) == 2 and ea[0] == "d"

    # xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx instructions
    def sz(self, allow_b=True):
        return self.ch(["b", "w", "l"] if allow_b else ["w", "l"])

    def i_move(self):
        s = self.sz()
        src = self.ea("all", s)
        dst = self.ea("data_alt", s)
        self.emit(f"move.{s} {src},{dst}")
        if self.is_dn(dst):
            self.wrote(dst)

    def i_movea(self):
        s = self.sz(False)
        src = self.ea('all', s)
        self.emit(f"movea.{s} {src},{self.adst()}")

    def i_nop(self):
        self.emit("nop")

    def i_moveq(self):
        d = self.dreg()
        self.emit(f"moveq #{self.r.randrange(-128, 128)},{d}")
        self.wrote(d)

    def i_arith(self):
        op = self.ch(["add", "sub", "and", "or", "cmp"])
        s = self.sz()
        if op == "cmp" or self.r.random() < 0.6:
            kind = "data" if op in ("and", "or") else "all"
            d = self.dreg()
            self.emit(f"{op}.{s} {self.ea(kind, s)},{d}")
            if op != "cmp":
                self.wrote(d)
        else:
            self.emit(f"{op}.{s} {self.dreg()},{self.ea('mem_alt', s)}")

    def i_eor(self):
        s = self.sz()
        self.emit(f"eor.{s} {self.dreg()},{self.ea('data_alt', s)}")

    def i_addr_arith(self):
        op = self.ch(["adda", "suba", "cmpa"])
        s = self.sz(False)
        src = self.ea('all', s)
        dst = self.areg() if op == "cmpa" else self.adst()
        self.emit(f"{op}.{s} {src},{dst}")

    def i_immop(self):
        op = self.ch(["addi", "subi", "andi", "ori", "eori", "cmpi"])
        s = self.sz()
        self.emit(f"{op}.{s} {self.imm(s)},{self.ea('data_alt', s)}")

    def i_quick(self):
        op = self.ch(["addq", "subq"])
        s = self.sz()
        dst = self.ea("alt" if s != "b" else "data_alt", s)
        n = self.r.randint(1, 8)
        if n % 2 and dst in self.PTRS:
            self.clobber(dst)
        self.emit(f"{op}.{s} #{n},{dst}")

    def i_x(self):
        op = self.ch(["addx", "subx"])
        s = self.sz()
        if self.r.random() < 0.6:
            d = self.dreg()
            self.emit(f"{op}.{s} {self.dreg()},{d}")
            self.wrote(d)
        else:
            ay = self.ptr(s)
            ax = self.ptr(s)
            self.step(ay, s)
            self.step(ax, s)
            self.emit(f"{op}.{s} -({ay}),-({ax})")

    def i_cmpm(self):
        s = self.sz()
        ay = self.ptr(s)
        ax = self.ptr(s)
        self.step(ay, s)
        self.step(ax, s)
        self.emit(f"cmpm.{s} ({ay})+,({ax})+")

    def i_unary(self):
        op = self.ch(["not", "neg", "negx", "clr", "tst"])
        s = self.sz()
        self.emit(f"{op}.{s} {self.ea('data_alt', s)}")

    def i_misc_reg(self):
        k = self.r.randrange(4)
        d = self.dreg()
        if k == 0:
            self.emit(f"ext.w {d}")
        elif k == 1:
            self.emit(f"ext.l {d}")
        elif k == 2:
            self.emit(f"swap {d}")
        else:
            a = self.ch([self.dreg(), self.areg()])
            b = self.ch([self.dreg(), self.areg()])
            self.emit(f"exg {a},{b}")
            self.wrote(a)
            self.wrote(b)
            return
        self.wrote(d)

    def undefined_flags(self):
        """After an instruction that leaves flags undefined (DIVU/DIVS on
        overflow, ABCD/SBCD/NBCD, CHK): in reference programs a TST sets N, Z,
        V and C at once, so no later instruction reads them (the reference
        does not set them as the 68000 does; run_cosim.py masks them in the
        instruction's own record). X is defined in all of these cases."""
        if self.ref_compat:
            self.emit(f"tst.l {self.dreg()}")

    def i_muldiv(self):
        op = self.ch(["mulu", "muls", "divu", "divs"], [3, 3, 2, 2])
        d = self.dreg()
        self.emit(f"{op}.w {self.ea('data', 'w')},{d}")
        self.wrote(d)
        if op.startswith("div"):
            self.undefined_flags()

    def i_bcd(self):
        op = self.ch(["abcd", "sbcd", "nbcd"])
        if self.ref_compat:
            return self.i_bcd_valid(op)
        if op == "nbcd":
            self.emit(f"nbcd {self.ea('data_alt', 'b')}")
        elif self.r.random() < 0.6:
            self.emit(f"{op} {self.dreg()},{self.dreg()}")
        else:
            ay = self.ptr("b")
            ax = self.ptr("b")
            self.step(ay, "b")
            self.step(ax, "b")
            self.emit(f"{op} -({ay}),-({ax})")

    def i_bcd_valid(self, op):
        """BCD on valid BCD operands (reference programs): ANDI #0x99 leaves
        digits 0, 1, 8 and 9. On other operands the 68000's results are not
        Musashi's. Memory operands through pointers placed at least 2 bytes
        into a data area, so that the bytes below them are writable."""
        def fresh(a):
            self.emit(f"lea (0x{self.data_addr('b') + 2:x}).l,{a}")
            self.par[a] = "even"

        if op == "nbcd":
            if self.r.random() < 0.5:
                d = self.dreg()
                self.emit(f"andi.b #0x99,{d}")
                self.emit(f"nbcd {d}")
                self.wrote(d)
            else:
                a = self.ptr("b")
                fresh(a)
                off = self.r.randrange(-2, 32) & ~1
                self.emit(f"andi.b #0x99,({off},{a})")
                self.emit(f"nbcd ({off},{a})")
        elif self.r.random() < 0.6:
            dy, dx = self.dreg(), self.dreg()
            self.emit(f"andi.b #0x99,{dy}")
            self.emit(f"andi.b #0x99,{dx}")
            self.emit(f"{op} {dy},{dx}")
            self.wrote(dx)
        else:
            ay = self.ptr("b")
            ax = self.ptr("b")
            fresh(ay)
            if ax != ay:
                fresh(ax)
            self.emit(f"andi.b #0x99,(-1,{ay})")
            self.emit(f"andi.b #0x99,({-2 if ax == ay else -1},{ax})")
            self.step(ay, "b")
            self.step(ax, "b")
            self.emit(f"{op} -({ay}),-({ax})")
        self.undefined_flags()

    def i_shift(self):
        op = self.ch(["asl", "asr", "lsl", "lsr", "rol", "ror", "roxl", "roxr"])
        r = self.r.random()
        if r < 0.2:
            self.emit(f"{op}.w {self.ea('mem_alt', 'w')}")
            return
        s = self.sz()
        d = self.dreg()
        if r < 0.6:
            self.emit(f"{op}.{s} #{self.r.randint(1, 8)},{d}")
        else:
            self.emit(f"{op}.{s} {self.dreg()},{d}")
        self.wrote(d)

    def i_bit(self):
        op = self.ch(["btst", "bchg", "bclr", "bset"])
        kind = "data" if op == "btst" else "data_alt"
        if self.r.random() < 0.5:
            src = self.dreg()
        else:
            src = f"#{self.r.randrange(0, 40)}"
        dst = self.ea(kind, "b")
        if dst.startswith("#") and src.startswith("#"):
            dst = self.dreg()            # BTST #n,#imm does not exist
        self.emit(f"{op} {src},{dst}")

    def i_scc(self):
        self.emit(f"s{self.ch(CONDS_ALL)} {self.ea('data_alt', 'b')}")

    def i_tas(self):
        self.emit(f"tas {self.ea('data_alt', 'b')}")

    def i_chk(self):
        self.emit(f"chk.w {self.ea('data', 'w')},{self.dreg()}")
        self.undefined_flags()

    def i_lea_pea(self):
        if self.r.random() < 0.6:
            src = self.ea('ctrl', 'l')
            self.emit(f"lea {src},{self.adst()}")
        elif not self.in_sub:
            self.emit(f"pea {self.ea('ctrl', 'l')}")
            self.emit(f"addq.l #4,a7")

    def i_movem(self):
        s = self.sz(False)
        base = self.ptr(s)
        pool = [i for i in range(15)
                if (f"d{i}" if i < 8 else f"a{i - 8}") not in self.reserved | {base}]
        regs = sorted(self.r.sample(pool, self.r.randint(1, 6)))
        names = [f"d{i}" if i < 8 else f"a{i - 8}" for i in regs]
        lst = "/".join(names)
        if self.r.random() < 0.5:
            mode = self.ch(["pd", "ind", "d16", "absl"])
            dst = {"pd": f"-({base})", "ind": f"({base})", "d16": f"(8,{base})",
                   "absl": f"(0x{self.data_addr(s):x}).l"}[mode]
            self.emit(f"movem.{s} {lst},{dst}")
        else:
            mode = self.ch(["pi", "ind", "d16", "absl", "pcd"])
            src = {"pi": f"({base})+", "ind": f"({base})", "d16": f"(8,{base})",
                   "absl": f"(0x{self.data_addr(s):x}).l", "pcd": "(0,pc)"}[mode]
            self.emit(f"movem.{s} {src},{lst}")
            for n in names:
                self.wrote(n)

    def i_movep(self):
        s = self.sz(False)
        a = self.ptr("b") if self.ref_compat else self.areg()
        if self.r.random() < 0.5:
            self.emit(f"movep.{s} {self.dreg()},({self.r.randrange(0, 32)},{a})")
        else:
            d = self.dreg()
            self.emit(f"movep.{s} ({self.r.randrange(0, 32)},{a}),{d}")
            self.wrote(d)

    def i_ccr(self):
        k = self.r.randrange(5)
        if k == 0:
            self.emit(f"move.w {self.ea('data', 'w')},ccr")
        elif k == 1:
            self.emit(f"move.w sr,{self.ea('data_alt', 'w')}")
        else:
            op = self.ch(["andi", "ori", "eori"])
            self.emit(f"{op}.b #0x{self.r.getrandbits(8):x},ccr")

    def i_sr_safe(self):
        """SR changes that keep S=1, T=0 (supervisor only)."""
        if self.user_mode:
            return self.i_privileged_probe()
        k = self.r.randrange(4)
        ipl = self.r.randrange(8) << 8
        ccr = self.r.getrandbits(5)
        if k == 0:
            self.emit(f"move.w #0x{0x2000 | ipl | ccr:x},sr")
        elif k == 1:
            self.emit(f"andi.w #0x{0x2000 | self.r.getrandbits(13):x},sr")
        elif k == 2:
            self.emit(f"ori.w #0x{self.r.getrandbits(13) & 0x071F:x},sr")
        else:
            self.emit(f"eori.w #0x{self.r.getrandbits(13) & 0x071F:x},sr")

    def i_privileged_probe(self):
        # In user mode this raises a privilege violation and ends the segment.
        self.emit(self.ch(["move.w #0x2700,sr", "andi.w #0xffff,sr", "move.l a0,usp",
                           "reset", "rte"]))

    def i_usp(self):
        if self.user_mode:
            return
        if self.r.random() < 0.5:
            self.emit(f"move.l usp,{self.adst()}")
        else:
            a = self.adst()
            self.emit(f"lea (0x{USP_TOP - self.r.randrange(0, 64) * 2:x}).l,{a}")
            self.emit(f"move.l {a},usp")

    def i_traps(self):
        k = self.ch(["trap1", "trapv", "illegal", "linea", "linef", "divz", "reset"],
                    [6, 3, 1, 1, 1, 1, 1])
        if k == "reset":
            if self.user_mode:
                return
            self.emit("reset")
        elif k == "trap1":
            self.emit("trap #1") # handler returns with RTE
        elif k == "trapv":
            self.emit("trapv")
        elif k == "illegal":
            self.emit("illegal")
        elif k == "linea":
            self.emit(f".word 0x{0xA000 | self.r.getrandbits(12):x}")
        elif k == "linef":
            self.emit(f".word 0x{0xF000 | self.r.getrandbits(12):x}")
        else:
            d = self.dreg()
            self.emit(f"moveq #0,{d}")
            self.emit(f"divu.w {d},{self.dreg()}")

    # xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx interrupts and bus errors
    def irq_raise(self, level):
        """Drive IPL to `level` with the mask at 7, so nothing happens yet."""
        self.emit("ori.w #0x0700,sr")
        self.emit(f"move.w #0x{0xA500 | level:x},(0x{IRQ_CELL:x}).w")
        # IPL goes through a synchroniser: give it time before the mask drops
        self.emit("nop")
        self.emit("nop")
        self.emit(f"tst.w (0x{IRQ_CELL:x}).w")

    def i_irq(self):
        """An interrupt at a point fixed by the program (supervisor only)."""
        if self.user_mode:
            return
        level = self.r.randint(1, 6)
        self.irq_raise(level)
        k = self.ch(["sr", "andi", "stop", "masked"],
                    [3, 3, 0 if self.ref_compat and self.trace else 2, 2])
        ccr = self.r.getrandbits(5)
        if k == "masked":
            # the mask stays at or above the level: no interrupt, then release IPL
            m = self.r.randint(level, 7)
            self.emit(f"andi.w #0x{0xF8FF | (m << 8):x},sr")
            for _ in range(self.r.randint(0, 3)):
                self.simple()
            self.emit(f"move.w #0,(0x{IRQ_CELL:x}).w")
            self.emit("nop")
            self.emit("nop")
            return
        m = self.r.randint(0, level - 1)
        if k == "sr":
            t = 0x8000 if self.trace else 0
            self.emit(f"move.w #0x{t | 0x2000 | (m << 8) | ccr:x},sr")
        elif k == "andi":
            self.emit(f"andi.w #0x{0xF8E0 | (m << 8) | ccr:x},sr")
        else:
            self.emit(f"stop #0x{0x2000 | (m << 8) | ccr:x}")   # wakes up at once

    def i_fetch_berr(self):
        """A jump into the bus-error region, whose fetches end in a bus error
        except in the first 4 bytes of each 16-byte block (nx68_cosim_tb.v); a core
        with FETCH_BERR = 1 takes it as it uses such a word. Either straight to a
        faulting word, or to a 16-byte aligned pad of this program seen through the
        region: MULU and NOP run, then the next opcode faults, fetched ahead while
        MULU ran (a word that waited in the fetch queue); or a NOP and a MOVE.L
        whose immediate faults (extension words). Control does not come back."""
        k = self.ch([0, 1, 2], [1, 2, 1])
        if k == 0:
            t = BERR_BASE | (self.r.randrange(0x100, 0xFF00) & ~0xF) | (2 * self.r.randrange(2, 8))
            if self.r.randrange(2):
                self.emit(f"jmp (0x{t:x}).l")
            else:
                a = self.adst()
                self.emit(f"lea (0x{t:x}).l,{a}")
                self.emit(f"jmp ({a})")
            return
        pad = self.new_label("P")
        self.emit(f"jmp (0x{BERR_BASE:x}+{pad}).l")
        self.out.append("    .balign 16")
        self.label(pad)
        if k == 1:
            self.emit("mulu.w d0,d1")
            self.emit("nop")
            self.emit("nop")                        # faults: waited in the queue
        else:
            self.emit("nop")
            self.emit("move.l #0x12345678,d1")     # its immediate faults

    def i_berr(self):
        """A data access that ends in a bus error."""
        base = BERR_BASE | (self.r.randrange(0x100, 0xFF00) & ~3)
        k = self.ch(["rd", "wr", "pi", "pd", "rmw", "movem", "cross"], [3, 3, 2, 2, 2, 2, 2])
        a = self.r.choice([x for x in self.SCRATCH if x not in self.reserved])
        if k in ("rd", "wr", "pi", "pd"):
            s = self.sz()
            d = self.dreg()
            if k == "rd":
                self.emit(f"move.{s} (0x{base:x}).l,{d}")
                self.wrote(d)
            elif k == "wr":
                self.emit(f"move.{s} {d},(0x{base:x}).l")
            else:
                self.emit(f"lea (0x{base + (8 if k == 'pd' else 0):x}).l,{a}")
                self.wrote(a)
                if k == "pi":
                    self.emit(f"move.{s} ({a})+,{d}")
                    self.wrote(d)
                else:
                    self.emit(f"move.{s} {d},-({a})")
        elif k == "rmw":
            self.emit(f"lea (0x{base:x}).l,{a}")
            self.wrote(a)
            s = self.sz()
            self.emit(self.ch([f"addq.{s} #{self.r.randint(1, 8)},({a})", f"not.{s} ({a})",
                               f"neg.{s} ({a})", f"tas ({a})",
                               f"bchg #{self.r.randrange(8)},({a})"]))
        elif k == "movem":
            self.emit(f"lea (0x{base:x}).l,{a}")
            self.wrote(a)
            s = self.sz(False)
            pool = [f"d{i}" for i in range(8) if f"d{i}" not in self.reserved]
            regs = sorted(self.r.sample(pool, self.r.randint(1, 4)))
            lst = "/".join(regs)
            if self.r.random() < 0.5:
                self.emit(f"movem.{s} {lst},({a})")
            else:
                self.emit(f"movem.{s} ({a})+,{lst}")
                for n in regs:
                    self.wrote(n)
        else:
            # a long access whose second word is the first in the bus-error region
            d = self.dreg()
            if self.r.random() < 0.5:
                self.emit(f"move.l (0x{BERR_BASE - 2:x}).l,{d}")
                self.wrote(d)
            else:
                self.emit(f"move.l {d},(0x{BERR_BASE - 2:x}).l")

    # xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx control flow
    def i_branch(self):
        """Forward conditional branch over a short random block."""
        over = self.new_label()
        c = self.ch(CONDS_B + ["ra"], [1] * len(CONDS_B) + [2])
        size = self.ch(["s", "w"])
        self.emit(f"b{c}.{size} {over}")
        before = dict(self.par)
        for _ in range(self.r.randint(1, 4)):
            self.simple()
        self.join(before)
        self.label(over)

    def i_dbcc_loop(self):
        if "d7" in self.reserved:
            return
        top = self.new_label()
        self.emit(f"moveq #{self.r.randint(0, 6)},d7")
        self.label(top)
        if self.ref_compat:
            # a later iteration starts from the pointers the body left
            self.par = {a: "unknown" for a in self.PTRS}
        self.reserved.add("d7")
        self.in_loop = True
        for _ in range(self.r.randint(1, 4)):
            self.simple()
        self.in_loop = False
        self.reserved.discard("d7")
        # mostly dbf (= dbra); the other conditions may leave the loop early
        self.emit(f"db{self.ch(CONDS_ALL, [1, 8] + [1] * (len(CONDS_ALL) - 2))} d7,{top}")

    def i_sub(self):
        """Balanced subroutine: defined inline behind a branch, then called."""
        if self.in_sub:
            return
        sub, over = self.new_label("S"), self.new_label()
        self.emit(f"bra.w {over}")
        self.label(sub)
        self.in_sub = True
        for _ in range(self.r.randint(1, 5)):
            self.simple()
        self.in_sub = False
        if self.r.random() < 0.3:
            self.emit("move.w #0,ccr")
        self.emit("rts")
        self.label(over)
        k = self.r.randrange(4)
        if k == 0:
            self.emit(f"bsr.w {sub}")
        elif k == 1:
            self.emit(f"jsr ({sub},pc)")
        elif k == 2:
            self.emit(f"jsr ({sub}).l")
        else:
            a = self.adst()
            self.emit(f"lea ({sub}).l,{a}")
            self.emit(f"jsr ({a})")

    def i_jmp(self):
        over = self.new_label()
        k = self.r.randrange(3)
        if k == 0:
            self.emit(f"jmp ({over},pc)")
        elif k == 1:
            self.emit(f"jmp ({over}).l")
        else:
            a = self.adst()
            self.emit(f"lea ({over}).l,{a}")
            self.emit(f"jmp ({a})")
        before = dict(self.par)
        self.simple()      # skipped
        self.join(before)
        self.label(over)

    def i_link(self):
        if self.in_sub or "a6" in self.reserved:
            return
        self.emit(f"link a6,#{-(self.r.randrange(0, 16) * 2)}")
        self.reserved.add("a6")
        for _ in range(self.r.randint(0, 3)):
            self.simple()
        self.reserved.discard("a6")
        self.emit("unlk a6")

    def i_rtr(self):
        if self.in_sub:
            return
        tgt = self.new_label()
        self.emit(f"pea ({tgt},pc)")
        self.emit(f"move.w #0x{self.r.getrandbits(5):x},-(a7)")
        self.emit("rtr")
        before = dict(self.par)
        self.simple()      # skipped
        self.join(before)
        self.label(tgt)

    def i_stack(self):
        if self.in_sub:
            return
        s = self.sz(False)
        self.emit(f"move.{s} {self.ea('all', s)},-(a7)")
        d = self.dreg()
        self.emit(f"move.{s} (a7)+,{d}")
        self.wrote(d)

    def repoint(self, a=None):
        """Point an address register at an aligned location in a data area."""
        if a is None:
            a = self.r.choice([p for p in self.PTRS if p not in self.reserved])
        self.emit(f"lea (0x{self.data_addr('b'):x}).l,{a}", setup=True)
        if a in self.par:
            self.par[a] = "even"

    # xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx selection
    SIMPLE = [
        ("i_move", 16), ("i_movea", 3), ("i_moveq", 4), ("i_arith", 14), ("i_eor", 2),
        ("i_addr_arith", 4), ("i_immop", 6), ("i_quick", 5), ("i_x", 3), ("i_unary", 5),
        ("i_cmpm", 1),
        ("i_misc_reg", 3), ("i_muldiv", 3), ("i_bcd", 2), ("i_shift", 7), ("i_bit", 4),
        ("i_scc", 2), ("i_tas", 1), ("i_chk", 1), ("i_lea_pea", 3), ("i_movem", 2),
        ("i_movep", 1), ("i_ccr", 2), ("i_stack", 2), ("i_nop", 1),
    ]
    COMPLEX = [
        ("i_branch", 5), ("i_dbcc_loop", 3), ("i_sub", 2), ("i_jmp", 1), ("i_link", 1),
        ("i_rtr", 1), ("i_traps", 1), ("i_sr_safe", 1), ("i_usp", 1),
        ("i_irq", 1.5), ("i_berr", 0.5), ("i_fetch_berr", 1),
    ]

    def simple(self):
        name = self.ch([x[0] for x in self.SIMPLE], [x[1] for x in self.SIMPLE])
        getattr(self, name)()

    def any_insn(self):
        if self.r.random() < 0.06:
            self.repoint()
        if self.r.random() < 0.18:
            name = self.ch([x[0] for x in self.COMPLEX], [x[1] for x in self.COMPLEX])
            getattr(self, name)()
        else:
            self.simple()

    # xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx program
    def segment(self, k):
        self.label(f"seg_{k}")
        self.emit(f"move.l #seg_{k + 1},(0x{NEXT_SEG:x}).w")
        # (sp)+ accesses can walk the stack upwards; past 0xFFFF it would alias
        # the vector table, so every segment starts from the top of stack
        self.emit(f"lea (0x{SSP_TOP:x}).l,a7")
        self.user_mode = False
        if self.ref_compat:
            # the previous segment may have ended early, at a fault
            self.par = {a: "unknown" for a in self.PTRS}
        for a in self.r.sample(self.PTRS, 2):
            self.repoint(a)
        mode = self.ch(["super", "user", "trace", "user_trace"],
                       [70, 18, 0, 0] if self.no_trace else [70, 18, 8, 4])
        self.trace = mode in ("trace", "user_trace")
        if mode in ("user", "user_trace"):
            self.emit(f"lea (0x{USP_TOP:x}).l,a0")
            self.emit("move.l a0,usp")
            self.repoint("a0")          # a0 must not stay pointed at the user stack
            if self.r.random() < 0.25:
                # interrupt taken as the core enters user mode (mask drops to 0)
                self.irq_raise(self.r.randint(1, 6))
                self.emit("move.w #0x8000,sr" if mode == "user_trace" else "andi.w #0xd8ff,sr")
            else:
                self.emit("move.w #0x8000,sr" if mode == "user_trace" else "andi.w #0xdfff,sr")
            self.user_mode = True
        elif mode == "trace":
            self.emit("ori.w #0x8000,sr")
        n = self.seg_len if mode not in ("trace", "user_trace") else max(4, self.seg_len // 8)
        for _ in range(n):
            self.any_insn()
        if mode == "trace":
            self.emit("andi.w #0x7fff,sr")
        if self.user_mode:
            self.emit("trap #0")  # back to supervisor, next segment

    def program(self):
        o = self.out
        o.append("| NX68 co-simulation program, generated")
        o.append(f"| seed={self.seed} segments={self.segments} seg_len={self.seg_len}")
        o.append("    .text")
        o.append("    .global _start")
        # vector table
        o.append("vectors:")
        o.append(f"    .long 0x{SSP_TOP:x}")
        o.append("    .long _start")
        for v in range(2, 256):
            if v == 9:
                o.append("    .long h_rte")  # trace: resume
            elif v == 33:
                o.append("    .long h_rte")  # TRAP #1: resume
            elif 25 <= v <= 30 or v == 24 or (72 <= v <= 112 and v % 8 == 0):
                # autovector levels 1-6; spurious; acknowledged 64 + 8L: resume
                o.append("    .long h_irq")
            else:
                o.append(f"    .long h_{v}" if v < 64 else "    .long h_default")
        o.append("    .org 0x400")
        # handlers
        o.append("h_rte:")
        o.append("    rte")
        o.append("h_irq:")
        o.append(f"    move.w #0,(0x{IRQ_CELL:x}).w")  # release IPL, then let it settle
        o.append("    nop")
        o.append("    nop")
        o.append("    rte")
        for v in list(range(2, 64)) + ["default"]:
            if v in (9, 24, 33) or v in range(25, 31):
                continue
            o.append(f"h_{v}:")
            if v in (2, 3):
                # the fault address, IR and stacked PC of a group-0 frame differ
                # between implementations (the 68000's depend on its microcode
                # timing): overwrite them so a later read of the stack cannot
                # carry the difference into a register
                o.append("    clr.l (2,a7)")
                o.append("    clr.w (6,a7)")
                o.append("    clr.l (10,a7)")
            o.append(f"    lea (0x{SSP_TOP:x}).l,a7")
            o.append(f"    move.l (0x{NEXT_SEG:x}).w,-(a7)")
            o.append("    rts")
        # start-up: deterministic register values
        o.append("_start:")
        for i in range(8):
            o.append(f"    move.l #0x{self.r.getrandbits(32):08x},d{i}")
        for i in range(7):
            o.append(f"    lea (0x{self.data_addr('b'):x}).l,a{i}")
        o.append(f"    lea (0x{USP_TOP:x}).l,a0")
        o.append("    move.l a0,usp")
        o.append(f"    lea (0x{self.data_addr('b'):x}).l,a0")
        o.append("    move.w #0x2700,sr")
        if self.ref_compat:
            o.append(f"    move.w #0xbe00,(0x{BERR_CELL:x}).w")
        o.append("    jmp (seg_0).l")
        o.append("    .org 0x1000")
        for k in range(self.segments):
            self.segment(k)
        # end
        o.append(f"seg_{self.segments}:")
        o.append(f"    move.w #0,(0x{IRQ_CELL:x}).w")
        k = self.r.randrange(5) if self.double_fault else 0
        if k == 0:
            o.append(f"    move.l #0x{END_MAGIC:x},(0x{END_CELL:x}).w")
            o.append("    stop #0x2700")
        else:
            # a double bus fault (see the module docstring)
            o.append(f"    move.l #0x{0xDF000000 | (0 if k == 4 else 2):x},(0x{END_CELL:x}).w")
            bad = BERR_BASE | (self.r.randrange(0x100, 0xFF00) & ~1)
            o.append(f"    lea (0x{0xFD01 if k == 4 else bad:x}).l,a7")
            if k in (1, 4):
                o.append("    trap #2")
            elif k == 2:
                o.append(f"    tst.w (0x{BERR_BASE | (self.r.randrange(0x100, 0xFF00) & ~1):x}).l")
            else:
                o.append("    rte")
        o.append("code_end:")
        # data: fill both data areas with random bytes
        o.append(f"    .org 0x{DATA_A[0]:x}")
        o.append("data_a:")
        self.fill(DATA_A[1] - DATA_A[0])
        o.append(f"    .org 0x{DATA_B[0]:x}")
        o.append("data_b:")
        self.fill(DATA_B[1] - DATA_B[0])
        return "\n".join(o) + "\n"

    def fill(self, n):
        for i in range(0, n, 16):
            bs = [self.r.getrandbits(8) for _ in range(16)]
            self.out.append("    .byte " + ",".join(f"0x{b:02x}" for b in bs))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--seed", type=int, required=True)
    ap.add_argument("--segments", type=int, default=24)
    ap.add_argument("--seg-len", type=int, default=40)
    ap.add_argument("--odd-rate", type=float, default=0.03,
                    help="probability that a generated data address is odd (address errors)")
    ap.add_argument("--no-trace", action="store_true", help="no trace-mode segments")
    ap.add_argument("--ref-compatible", action="store_true",
                    help="for the comparison with Musashi: no bus errors, no address errors "
                         "(aligned data addresses), valid BCD operands, no STOP while tracing; "
                         "a TST after an instruction that leaves flags undefined")
    ap.add_argument("--fetch-berr", action="store_true",
                    help="jumps into the bus-error region (a core with FETCH_BERR = 1)")
    ap.add_argument("--double-fault", action="store_true",
                    help="most programs end in a double bus fault (a core that halts on one)")
    ap.add_argument("--exclude", nargs="*", default=[], metavar="GEN",
                    help="instruction generators to leave out, e.g. i_movem i_berr")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    src = Gen(a.seed, a.segments, a.seg_len, a.odd_rate, a.exclude, a.no_trace,
              a.ref_compatible, a.fetch_berr, a.double_fault).program()
    with open(a.out, "w") as f:
        f.write(src)


if __name__ == "__main__":
    main()
