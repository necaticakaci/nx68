/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * File: m68kfpu.c
 * Description: Stands in for Musashi's FPU (m68kfpu.c, included by
 *              m68kcpu.c), which is not part of this repository. On a 68000
 *              Musashi takes line F opcodes as the line F exception and never
 *              calls these; if one is called, the reference stops.
 */

#include <stdio.h>
#include <stdlib.h>

void m68040_fpu_op0(void)
{
    fprintf(stderr, "musashi_tb: FPU instruction (not emulated)\n");
    exit(2);
}

void m68040_fpu_op1(void)
{
    fprintf(stderr, "musashi_tb: FPU instruction (not emulated)\n");
    exit(2);
}
