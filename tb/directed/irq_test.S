/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * File: irq_test.S
 * Description: Program of the interrupt test (nx68_irq_tb.v). Four tests
 *              run one after another. Each is a workload of MOVE.L and
 *              DIVU.W pairs between two writes to the control cell: the
 *              first tells the testbench to drive IPL, the second to check
 *              what was taken. Every vector leads to one handler, which
 *              stores the SR it runs with and returns.
 */

        .equ    CTL,    0xff20          | control cell: test number, then 0x80 + number
        .equ    SRCELL, 0xff22          | the SR the handler ran with

        .text
        .long   0x00008000              | initial SSP
        .long   start                   | initial PC
        .rept   254
        .long   handler
        .endr

start:
        move.w  #0x2700,%sr             | supervisor, mask 7
        move.l  #100000,%d0           | dividend
        moveq   #7,%d2                  | divisor: no overflow, never zero
        moveq   #1,%d3                  | test number
next:
        move.w  %d3,CTL                 | the test begins
        cmp.w   #4,%d3
        bne.s   1f
        move.w  #0x2300,%sr             | test 4 runs at mask 3
1:
        move.w  #63,%d4
2:
        move.l  %d0,%d1
        divu.w  %d2,%d1
        dbra    %d4,2b
        move.w  #0x2700,%sr
        move.w  %d3,%d5
        or.w    #0x80,%d5
        move.w  %d5,CTL                 | the test ends
        addq.w  #1,%d3
        cmp.w   #5,%d3
        bne.s   next
        move.w  #0x600d,CTL             | all tests done
3:
        stop    #0x2700
        bra.s   3b

handler:
        move.w  %sr,SRCELL
        rte
