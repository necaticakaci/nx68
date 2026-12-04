/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * File: bench.h
 * Description: Measurement markers of the benchmarks.
 *
 * The benchmark testbenches watch data writes to these addresses:
 *   MARK_START(id)  start counting cycles (and, on NX68, started instructions)
 *   MARK_STOP(id)   stop and report the counts for benchmark `id`
 *   RESULT(v)       checksum of the benchmark just stopped; the same binary
 *                   must produce the same checksum on every core
 *   DONE            written by crt0 when main returns (main's return value) or
 *                   by the crash handler (0xDEADDEAD); ends the simulation on
 *                   cores without a halted signal
 * The addresses sit above the stack (SSP starts at 0xFE00).
 *
 * With -DBENCH_HOST the suite builds as a native program that prints the
 * checksums; run_bench.py uses it for the expected values.
 */
#ifndef NX68_BENCH_H
#define NX68_BENCH_H

#define MARK_START_ADDR 0xFF00u
#define MARK_STOP_ADDR  0xFF04u
#define RESULT_ADDR     0xFF08u
#define DONE_ADDR       0xFF0Cu

#ifdef BENCH_HOST
#include <stdio.h>
static unsigned bench_cur_id;
#define MARK_START(id)  (bench_cur_id = (id))
#define MARK_STOP(id)   ((void)0)
#define RESULT(v)       printf("HOST id=%u result=%08x\n", bench_cur_id, (unsigned)(v))
#else
#define MARK_START(id)  (*(volatile unsigned long *)MARK_START_ADDR = (unsigned long)(id))
#define MARK_STOP(id)   (*(volatile unsigned long *)MARK_STOP_ADDR  = (unsigned long)(id))
#define RESULT(v)       (*(volatile unsigned long *)RESULT_ADDR     = (unsigned long)(v))

void *memcpy(void *d, const void *s, unsigned long n);
void *memset(void *d, int c, unsigned long n);
#endif

#endif
