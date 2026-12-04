/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * File: softfloat.h
 * Description: Stands in for SoftFloat's softfloat.h, which Musashi's
 *              m68kcpu.h includes. Musashi's CPU state holds the FPU
 *              registers as floatx80; a 68000 never uses them, so only the
 *              type is needed (an 80-bit extended value: sign and exponent,
 *              64-bit mantissa).
 */

#ifndef SOFTFLOAT_STUB_H
#define SOFTFLOAT_STUB_H

typedef struct {
    unsigned short     high;
    unsigned long long low;
} floatx80;

#endif
