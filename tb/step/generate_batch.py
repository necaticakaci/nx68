#!/usr/bin/python3
# Copyright 2026 Necati Çakacı
# SPDX-License-Identifier: GPL-2.0-or-later
"""Write the single-step vectors of one instruction file as a batch file for
tb/step/nx68_step_tb.v (+BATCH_FILE). The cases are read with decode.py of
the SingleStepTests vectors (tb/step/SingleStepTests)."""
import os
import sys
import glob
import argparse
from struct import unpack_from

HERE = os.path.dirname(os.path.abspath(__file__))
V1 = os.path.join(HERE, "SingleStepTests", "v1")
sys.path.insert(0, os.path.join(HERE, "SingleStepTests"))
sys.path.insert(0, os.path.join(HERE, "..", "timing"))
import decode       # noqa: E402
import m68k_cycles  # noqa: E402

REGS = decode.REG_ORDER[:17] # D0-D7, A0-A6, USP, SSP
BUS_KIND = {'r': 1, 'w': 2, 't': 3} # the testbench's: 1 read, 2 write, 3 TAS


def words(ram):
    """decode.py's RAM bytes (high byte first, then low) as (address, word)."""
    return [(ram[i][0], (ram[i][1] << 8) | ram[i + 1][1]) for i in range(0, len(ram), 2)]


def bus(transactions):
    """The bus cycles as (address, kind, function code). Idle cycles and the
    accesses an address error stops before AS are left out."""
    return [(t[3] & 0xFFFFFF, BUS_KIND[t[0]], t[2] & 7) for t in transactions if t[0] in BUS_KIND]


def generate_batch(infilename, outfilename, max_tests=1000):
    if not os.path.exists(infilename):
        print(f"Error: File {infilename} not found.")
        sys.exit(1)

    print(f"Reading {infilename} and generating {outfilename}...")
    with open(infilename, 'rb') as infile:
        content = infile.read()

    ptr = 0
    magic_num, num_tests = unpack_from('<II', content, ptr)
    assert magic_num == 0x1A3F5D71
    ptr += 8

    count = min(num_tests, max_tests)

    with open(outfilename, 'w') as outfile:
        outfile.write(f"BATCH_SIZE {count}\n\n")

        for i in range(count):
            ptr, t = decode.decode_test(content, ptr)
            init = t['initial']
            fin = t['final']

            outfile.write(f"TEST {t['name'].replace(' ', '_')}\n")

            # Initial registers
            outfile.write("INIT_REG")
            for r in REGS:
                outfile.write(f" {init[r]:08X}")
            outfile.write(f" {init['sr']:04X}")
            outfile.write(f" {init['pc']:08X}")
            outfile.write(f" {init['prefetch'][0]:04X}")
            outfile.write(f" {init['prefetch'][1]:04X}\n")

            # Initial RAM
            ram = words(init['ram'])
            outfile.write(f"INIT_RAM {len(ram)}\n")
            for addr, val in ram:
                outfile.write(f"{addr:08X} {val:04X}\n")

            # Final registers
            outfile.write("FINAL_REG")
            for r in REGS:
                outfile.write(f" {fin[r]:08X}")
            outfile.write(f" {fin['sr']:04X}")
            outfile.write(f" {fin['pc']:08X}\n")

            # Final RAM
            ram = words(fin['ram'])
            outfile.write(f"FINAL_RAM {len(ram)}\n")
            for addr, val in ram:
                outfile.write(f"{addr:08X} {val:04X}\n")

            # The 68000's bus cycles: address, kind, function code
            cycles = bus(t['transactions'])
            outfile.write(f"BUS {len(cycles)}\n")
            for addr, kind, fc in cycles:
                outfile.write(f"{addr:06X} {kind} {fc}\n")

            # The 68000's clocks, and nx68_pace's (tb/timing/m68k_cycles.py
            # approx(); -1: an address error, not modelled)
            exact, approx = m68k_cycles.case_times(t)
            outfile.write(f"CYC {exact} {-1 if approx is None else approx}\n")

            outfile.write("\n")

    print(f"Successfully generated {count} test cases.")


def main():
    parser = argparse.ArgumentParser(description="NX68 Single-Step Batch Generator")
    parser.add_argument("--instr", required=True, help="Instruction name to batch (e.g. ADD.w)")
    parser.add_argument("--max", type=int, default=1000, help="Maximum number of test cases to include")
    parser.add_argument("--out", default="test_cases_batch.txt", help="Output batch text file path")
    args = parser.parse_args()

    pattern = os.path.join(V1, f"{args.instr}.json.bin")
    files = glob.glob(pattern)

    if not files:
        print(f"Error: Could not find test bin for instruction '{args.instr}' in {V1}")
        sys.exit(1)

    generate_batch(files[0], args.out, args.max)


if __name__ == "__main__":
    main()
