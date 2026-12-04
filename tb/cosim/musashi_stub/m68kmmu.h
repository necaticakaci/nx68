/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * File: m68kmmu.h
 * Description: Stands in for Musashi's PMMU (m68kmmu.h, included by
 *              m68kcpu.c), which is not part of this repository. The PMMU is
 *              configured off (musashi_conf.h): addresses are never
 *              translated, and a PMMU instruction stops the reference.
 */

uint pmmu_translate_addr(uint addr_in)
{
    return addr_in;
}

void m68881_mmu_ops(void)
{
    fprintf(stderr, "musashi_tb: PMMU instruction (not emulated)\n");
    exit(2);
}
