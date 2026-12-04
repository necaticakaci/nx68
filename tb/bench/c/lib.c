/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * File: lib.c
 * Description: Minimal freestanding helpers that gcc may call implicitly.
 */

#include "../bench.h"

void *memcpy(void *d, const void *s, unsigned long n)
{
    unsigned char *dp = d;
    const unsigned char *sp = s;
    while (n--) *dp++ = *sp++;
    return d;
}

void *memset(void *d, int c, unsigned long n)
{
    unsigned char *dp = d;
    while (n--) *dp++ = (unsigned char)c;
    return d;
}

/* Signed division and unsigned modulo.
 *
 * The libgcc shipped for m68k-linux-gnu is built for the 68020: __divsi3,
 * __modsi3 and __umodsi3 call __udivsi3 with BSR.L (0x61FF + 32-bit
 * displacement). On a 68000 that opcode is BSR.S with displacement -1, an odd
 * target, so every signed division would take an address error. These
 * replacements keep libgcc's __udivsi3 (a leaf that only uses DIVU) and stop
 * the three wrappers from being linked in.
 */
extern unsigned long __udivsi3(unsigned long a, unsigned long b);

long __divsi3(long a, long b)
{
    int neg = 0;
    unsigned long ua = (unsigned long)a, ub = (unsigned long)b, q;
    if (a < 0) { ua = 0u - ua; neg = !neg; }
    if (b < 0) { ub = 0u - ub; neg = !neg; }
    q = __udivsi3(ua, ub);
    return neg ? -(long)q : (long)q;
}

unsigned long __umodsi3(unsigned long a, unsigned long b)
{
    return a - __udivsi3(a, b) * b;
}

long __modsi3(long a, long b)
{
    unsigned long ua = (unsigned long)a, ub = (unsigned long)b, r;
    if (a < 0) ua = 0u - ua;
    if (b < 0) ub = 0u - ub;
    r = ua - __udivsi3(ua, ub) * ub;
    return a < 0 ? -(long)r : (long)r;  /* sign follows the dividend */
}
