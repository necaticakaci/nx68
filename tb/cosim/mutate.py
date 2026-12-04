#!/usr/bin/env python3
# Copyright 2026 Necati Çakacı
# SPDX-License-Identifier: GPL-2.0-or-later
"""Measure how well the co-simulation against Musashi finds bugs: put one
defect at a time into a copy of rtl/ and check that run_cosim.py reports a
mismatch on reference-compatible programs.

The defects are synthetic, one per class: flags, BCD, interrupt entry and
priority, trace after an exception, and one only instruction sequences show
(a stale fetch after a branch). A defect that survives means the
co-simulation alone would miss that class. Each runs at its own DUT memory
latency (0, or 3 where only wait states reach the defect) unless
--dut-latency gives one for all.

Nothing of a mutant stays in build/: its copy of rtl/, its simulator and
its DUT traces are deleted after its run (the programs and the reference
traces are shared caches and stay).

Example:
  mutate.py --seeds 20
  mutate.py --seeds 20 --dut-latency 3 --only fetch_stale
"""
import argparse
import os
import re
import shutil
import subprocess
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
WORK = os.path.join(ROOT, "build", "cosim", "mutants")

# (name, file, old, new, what it breaks[, DUT latency])
MUTATIONS = [
    ("addx_z_sticky", "nx68_alu.v",
     "out_z = op_xz ? (in_z && a_z) : a_z;",
     "out_z = a_z;",
     "ADDX/SUBX/NEGX clear Z instead of keeping it"),
    ("abcd_adjust", "nx68_alu.v",
     "b_hi = b_c ? b_lo[7:0] + 8'h60 : b_lo[7:0];",
     "b_hi = b_c ? b_lo[7:0] + 8'h50 : b_lo[7:0];",
     "ABCD corrects the tens digit by 5 instead of 6"),
    ("irq_entry_mask", "nx68_exec.v",
     "x_lvl <= irq_lvl;",
     "x_lvl <= irq_lvl - 3'd1;",
     "interrupt entry sets the mask one below the level"),
    ("irq_mask_ge", "nx68_exec.v",
     "(ipl > sr[10:8])",
     "(ipl >= sr[10:8])",
     "an interrupt at the mask level is taken"),
    ("trace_after_exc", "nx68_exec.v",
     "t_exc <= trace_after && (exc_vec == 8'd5",
     "t_exc <= 1'b0 && (exc_vec == 8'd5",
     "no trace exception after TRAP, TRAPV, CHK or divide by zero"),
    ("fetch_stale", "nx68_fetch.v",
     "wire incoming   = fetch_ack && (disc == 2'd0) && !redirect;",
     "wire incoming   = fetch_ack && !redirect;",
     "a fetch issued before a branch is not dropped (sequence-only)", 3),
]


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--dut-latency", type=int, default=None,
                    help="DUT memory latency for every mutation (default: each its own)")
    ap.add_argument("-j", "--jobs", type=int, default=os.cpu_count())
    ap.add_argument("--only", nargs="*", help="run only these mutations")
    a = ap.parse_args()

    rtl = os.path.join(ROOT, "rtl")
    results = []
    for name, fn, old, new, what, *lat in MUTATIONS:
        if a.only and name not in a.only:
            continue
        latency = a.dut_latency if a.dut_latency is not None else (lat[0] if lat else 0)
        d = os.path.join(WORK, name)
        shutil.rmtree(d, ignore_errors=True)
        shutil.copytree(rtl, d)
        p = os.path.join(d, fn)
        s = open(p).read()
        if s.count(old) != 1:
            shutil.rmtree(d, ignore_errors=True)
            results.append((name, "NOT APPLIED", what))
            print(f"{name:18s} NOT APPLIED (pattern found {s.count(old)}x)")
            continue
        open(p, "w").write(s.replace(old, new))
        r = subprocess.run([sys.executable, os.path.join(ROOT, "tb", "cosim", "run_cosim.py"),
                            "--dut-rtl", d, "--seeds", str(a.seeds), "--gen-args=--ref-compatible",
                            "--dut-latency", str(latency), "-j", str(a.jobs), "--stop-after", "1",
                            "--discard-dut"],
                           capture_output=True, text=True)
        shutil.rmtree(d, ignore_errors=True)
        m = re.search(r"MISMATCH in (\d+)/(\d+)", r.stdout)
        if m:
            status = f"caught {m.group(1)}/{m.group(2)} programs"
        elif "all programs match" in r.stdout:
            status = "SURVIVED"
        else:
            status = "ERROR: " + (r.stdout + r.stderr).strip().splitlines()[-1][:80]
        results.append((name, status, what))
        status += f", latency {latency}"
        print(f"{name:18s} {status:37s} {what}", flush=True)

    try:
        os.rmdir(WORK)
    except OSError:
        pass
    caught = sum(1 for r in results if r[1].startswith("caught"))
    print(f"\n{caught}/{len(results)} mutations caught by co-simulation ({a.seeds} programs each)")
    sys.exit(0 if caught == len(results) else 1)


if __name__ == "__main__":
    main()
