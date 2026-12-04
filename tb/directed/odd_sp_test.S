/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * File: odd_sp_test.S
 * Description: Program of the odd stack pointer test (nx68_prog_tb.v).
 *              Instructions that pop from an odd stack pointer: in user
 *              mode an address error, whose frame goes to the (even) SSP,
 *              and the handler runs; in supervisor mode the frame cannot be
 *              written and the 68000 halts (a double bus fault).
 *
 * Test 1: RTS in user mode with an odd USP: an address error.
 * Test 2: RTR in user mode with an odd USP: an address error.
 * Test 3: RTR (RTE with --defsym HALT_RTE=1) in supervisor mode with an odd
 *         SSP: a double bus fault.
 *
 * The address error handler checks the frame (14 bytes at SSP): the special
 * status word's defined bits (read, in an instruction, user data: 0x11), the
 * fault address (the odd USP), the SR stacked (the one the instruction began
 * with). The stacked PC and IR depend on the 68000's microcode and are not
 * checked; nor is the USP after the fault.
 *
 * Codes written to CTL: n, test n begins; 0x80 + n, test n passed; 0xBAxn,
 * test n failed (x: what); 0xDF00 + n, test n must end in a double bus
 * fault; 0x600D, all done.
 */

        .equ    CTL,     0xff20         | control cell (nx68_prog_tb.v)
        .equ    SSP_TOP, 0xfff0
        .equ    USP_ODD, 0xdf01
        .equ    SR_USER, 0x0015         | user mode, X Z C set: stacked as it is

vectors:
        .long   SSP_TOP                 | initial SSP
        .long   start                   | initial PC
        .long   unexpected              | bus error
        .long   addr_err                | address error
        .rept   252
        .long   unexpected
        .endr

start:
        moveq   #1,%d3                  | test 1: RTS, user mode, odd USP
        lea     test2,%a5               | where the handler goes on
        move.w  %d3,CTL
        move.l  #USP_ODD,%a0
        move.l  %a0,%usp
        move.w  #SR_USER,%sr
        rts
        bra     no_fault

test2:
        moveq   #2,%d3                  | test 2: RTR, user mode, odd USP
        lea     test3,%a5
        move.w  %d3,CTL
        move.l  #USP_ODD,%a0
        move.l  %a0,%usp
        move.w  #SR_USER,%sr
        rtr
        bra     no_fault

test3:
        moveq   #3,%d3                  | test 3: supervisor mode, odd SSP
        move.w  %d3,CTL
        move.w  #0xdf03,CTL             | a double bus fault must follow
        move.l  #0xfff1,%sp
.ifdef HALT_RTE
        rte
.else
        rtr
.endif
        bra     no_fault

| An address error: check the frame, then go on with the next test
addr_err:
        cmpa.l  #SSP_TOP-14,%sp         | a 14-byte frame on SSP
        bne.s   bad_ssp
        move.w  (%sp),%d0               | special status word
        and.w   #0x1f,%d0
        cmp.w   #0x11,%d0               | read, in an instruction, user data
        bne.s   bad_ssw
        move.l  2(%sp),%d0              | fault address
        and.l   #0xffffff,%d0
        cmp.l   #USP_ODD,%d0
        bne.s   bad_addr
        cmp.w   #SR_USER,8(%sp)         | stacked SR
        bne.s   bad_sr
        move.w  %d3,%d0
        or.w    #0x80,%d0
        move.w  %d0,CTL                 | test passed
        lea     SSP_TOP,%sp
        jmp     (%a5)

bad_ssp:  move.w  #0xba10,%d0
          bra.s   fail
bad_ssw:  move.w  #0xba20,%d0
          bra.s   fail
bad_addr: move.w  #0xba30,%d0
          bra.s   fail
bad_sr:   move.w  #0xba40,%d0
          bra.s   fail
no_fault: move.w  #0xba50,%d0           | the pop did not fault
          bra.s   fail
unexpected:
        move.w  #0xba60,%d0             | another exception
fail:
        or.w    %d3,%d0
        move.w  %d0,CTL
1:
        stop    #0x2700
        bra.s   1b
