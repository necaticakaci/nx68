#!/usr/bin/env python3
# Copyright 2026 Necati Çakacı
# SPDX-License-Identifier: GPL-2.0-or-later
"""Run single cases of the single-step vectors through the core-level
testbench, optionally with a per-cycle trace of the core's ports and debug
interface.

  one_case.py ADD.w 039             # case whose name starts with 039
  one_case.py ADD.w d872 --trace    # first case whose name contains d872

Runs under Linux from any directory; builds build/one_case/*.vvp from
rtl/ (with +TRACE support) when the sources changed. NX68_DEFS in the
environment passes build options as for make, e.g. NX68_DEFS=-DNX68_WB.
"""
import argparse
import glob
import hashlib
import os
import re
import subprocess
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
OUT = os.path.join(ROOT, "build", "one_case")

MON = r"""
`timescale 1ns/1ps
`include "nx68_arch.vh"
module one_case_mon;
    always @(negedge nx68_step_tb.clk)
        if ($test$plusargs("TRACE") && nx68_step_tb.rst_n)
            $display("cyc  start=%b bnd=%b halt=%b ipc=%h op=%h npc=%h | f:%b %h %b %h | d:%b %b %h %h %b %h",
                nx68_step_tb.dbg_insn_start, nx68_step_tb.dbg_boundary, nx68_step_tb.dbg_halted,
                nx68_step_tb.dbg_insn_pc[23:0], nx68_step_tb.dbg_insn_op, nx68_step_tb.dbg_next_pc[23:0],
                nx68_step_tb.fetch_req, nx68_step_tb.fetch_addr, nx68_step_tb.fetch_ack, nx68_step_tb.fetch_data,
                nx68_step_tb.data_req, nx68_step_tb.data_rw, nx68_step_tb.data_addr, nx68_step_tb.data_wdata,
                nx68_step_tb.data_ack, nx68_step_tb.data_rdata);
    // execute-stage internals (names of nx68_exec; debugging aid only)
    always @(negedge nx68_step_tb.clk)
        if ($test$plusargs("XTRACE") && nx68_step_tb.rst_n)
            $display("  e: st=%0d new=%b ra_a=%0d ra_b=%0d rd_a=%h rd_b=%h agu=%b%b ea=%h addr=%h go=%b exc=%b done=%b we=%b wa=%0d wd=%h sr_we=%b sr_in=%h",
                nx68_step_tb.`NX68_CORE.u_exec.st, nx68_step_tb.`NX68_CORE.u_exec.st_new,
                nx68_step_tb.`NX68_CORE.u_exec.ra_a, nx68_step_tb.`NX68_CORE.u_exec.ra_b,
                nx68_step_tb.`NX68_CORE.u_exec.rd_a, nx68_step_tb.`NX68_CORE.u_exec.rd_b,
                nx68_step_tb.`NX68_CORE.u_exec.agu_dst, nx68_step_tb.`NX68_CORE.u_exec.agu_idx,
                nx68_step_tb.`NX68_CORE.u_exec.ea, nx68_step_tb.`NX68_CORE.u_exec.a_addr, nx68_step_tb.`NX68_CORE.u_exec.go,
                nx68_step_tb.`NX68_CORE.u_exec.exc_now, nx68_step_tb.`NX68_CORE.u_exec.done,
                nx68_step_tb.`NX68_CORE.u_exec.we, nx68_step_tb.`NX68_CORE.u_exec.wa, nx68_step_tb.`NX68_CORE.u_exec.wd,
                nx68_step_tb.`NX68_CORE.u_exec.sr_we, nx68_step_tb.`NX68_CORE.u_exec.sr_in);
endmodule
"""


def sh(cmd, **kw):
    r = subprocess.run(cmd, capture_output=True, text=True, **kw)
    if r.returncode:
        sys.exit(f"failed: {' '.join(cmd)}\n{r.stdout}{r.stderr}")
    return r.stdout


def listed(rtl, f):
    return [os.path.join(rtl, l.split("#")[0].strip())
            for l in open(os.path.join(rtl, f)) if l.split("#")[0].strip()]


def build():
    os.makedirs(OUT, exist_ok=True)
    rtl = os.path.join(ROOT, "rtl")
    common = os.path.join(ROOT, "tb", "common")
    defs = os.environ.get("NX68_DEFS", "").split()
    files = listed(rtl, "nx68_core.f")
    for macro, flist in (("NX68_WB", "nx68_wb.f"), ("NX68_LEGACY", "nx68_legacy.f")):
        if any(d == f"-D{macro}" or d.startswith(f"-D{macro}=") for d in defs):
            files += listed(rtl, flist)
    heads = sorted(glob.glob(os.path.join(rtl, "*.vh")) + glob.glob(os.path.join(common, "*.vh")))
    tbs = [os.path.join(common, "nx68_mem_model.v"), os.path.join(common, "nx68_dut.v"),
           os.path.join(ROOT, "tb", "step", "nx68_step_tb.v")]
    mon = os.path.join(OUT, "mon.v")
    open(mon, "w").write(MON)
    h = hashlib.sha1(b"".join(open(f, "rb").read() for f in files + heads + tbs + [mon]) +
                     " ".join(defs).encode()).hexdigest()[:12]
    vvp = os.path.join(OUT, f"one_case-{h}.vvp")
    if not os.path.exists(vvp):
        iverilog = sh(["make", "-s", "print-IVERILOG"], cwd=ROOT).strip().splitlines()[-1]
        sh([iverilog, "-g2005", f"-I{rtl}", f"-I{common}", "-DCONTINUE_ON_FAIL"] + defs +
           ["-o", vvp] + files + tbs + [mon])
    return vvp


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("instr")
    ap.add_argument("match", help="prefix of the case number or a substring of the case name")
    ap.add_argument("--trace", action="store_true")
    ap.add_argument("--xtrace", action="store_true", help="also trace execute-stage internals")
    ap.add_argument("--strict", action="store_true")
    a = ap.parse_args()

    full = os.path.join(OUT, "batch_all.txt")
    os.makedirs(OUT, exist_ok=True)
    sh([sys.executable, os.path.join(ROOT, "tb", "step", "generate_batch.py"),
        "--instr", a.instr, "--max", "2500", "--out", full], cwd=ROOT)
    text = open(full).read()
    blocks = re.split(r"(?m)^(?=TEST )", text)
    head, cases = blocks[0], blocks[1:]
    sel = [c for c in cases if c.split("\n", 1)[0][5:].startswith(a.match)] or \
          [c for c in cases if a.match in c.split("\n", 1)[0]]
    if not sel:
        sys.exit("no matching case")
    one = os.path.join(OUT, "batch_one.txt")
    open(one, "w").write(re.sub(r"BATCH_SIZE \d+", "BATCH_SIZE 1", head) + sel[0])
    print(sel[0].split("\n", 1)[0])
    vvp = build()
    vvp_bin = sh(["make", "-s", "print-VVP"], cwd=ROOT).strip().splitlines()[-1]
    args = [vvp_bin, "-n", vvp, f"+BATCH_FILE={one}"]
    if not a.strict:
        args.append("+LENIENT")
    if a.trace:
        args.append("+TRACE")
    if a.xtrace:
        args.append("+XTRACE")
    r = subprocess.run(args, capture_output=True, text=True, timeout=60)
    print(r.stdout[-20000:])


if __name__ == "__main__":
    main()
