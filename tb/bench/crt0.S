/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * File: crt0.S
 * Description: Reset vectors and start-up of the benchmarks.
 *
 * SSP starts at 0xFE00, below the marker cells at 0xFF00. Every other
 * exception stops the core, so a crash shows up as a missing result.
 */

    .text
    .global _start
vectors:
    .long 0xFE00
    .long _start
    .rept 254
    .long crash
    .endr
    .org 0x400
_start:
    lea     __bss_start,%a0
    lea     __bss_end,%a1
1:  cmpa.l  %a1,%a0
    bcc.s   2f
    clr.b   (%a0)+
    bra.s   1b
2:  jsr     main
    move.l  %d0,0xFF0C
    stop    #0x2700
crash:
    move.l  #0xDEADDEAD,0xFF08
    move.l  #0xDEADDEAD,0xFF0C
    stop    #0x2700
