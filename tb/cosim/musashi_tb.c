/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * File: musashi_tb.c
 * Description: Co-simulation reference: runs a program image on Musashi in
 *              the environment of nx68_cosim_tb.v and writes its trace, one
 *              record per instruction, for run_cosim.py to compare with the
 *              core's.
 *
 * A record covers an instruction and the exception sequences that follow it
 * before the next instruction starts (trace, interrupt, the exception the
 * instruction took): run_cosim.py merges the core's records the same way
 * (nx68_cosim_tb.v writes one per boundary). The format is that of
 * nx68_cosim_tb.v, with k always 1; the first record also lists the reset
 * vectors (X 0 1), which Musashi reads as immediates.
 *
 * The environment, as in nx68_cosim_tb.v and nx68_mem_model.v:
 *   memory      64 KB, the upper address bits ignored; read-only below
 *               0x6000; the cells (0x7F00-0x7FFF) and the stacks
 *               (0xC000-0xFFFF) written only at their exact 24-bit address.
 *               A dropped write is still recorded. Longs are two word
 *               accesses, the first at the lower address.
 *   vectors     a data read (or PC-relative read) at a 24-bit address below
 *               0x400 with bits 1-0 clear logs vector address / 4, with the
 *               testbench's mapping of acknowledged interrupts (72..112 in
 *               steps of 8 -> 24 + L, 24 -> 24 + the level driven).
 *   interrupts  a word write of 0xA50L (L = 1..6) to IRQ_CELL (0x7F10) drives
 *               the level L, any other write there releases it. Musashi is
 *               given the level only between instructions: inside one it
 *               would take the interrupt within MOVE, ANDI or EORI to SR
 *               (m68ki_set_sr), before a trace the instruction is owed, where
 *               the 68000 and the core take it after the instruction.
 *   bus errors  not modelled: a data access or fetch at 0xB00000-0xBFFFFF
 *               before the program writes 0xBE00 to BERR_CELL (0x7F20) ends
 *               the run as unsupported. So does a word or long PC-relative
 *               read at an odd address, which Musashi performs where the
 *               68000 takes an address error.
 *   group 0     the words of a bus or address error frame that the core's
 *               records do not compare (fault address, IR, stacked PC;
 *               run_cosim.py's mask_group0) are left out of the record.
 *               Musashi reads an exception's vector with PC set to the
 *               vector's address, after it pushed the frame: that read gives
 *               the frame's position.
 *
 * Two things of the 68000 that Musashi does not do are added here, with
 * Musashi's own functions: the trace exception after TRAP, TRAPV, CHK or
 * divide by zero when T was set (Musashi's exception clears the pending
 * trace), and the line F exception for every line F opcode (Musashi runs
 * MOVE16, a 68040 instruction, on a 68000 too).
 *
 * The run ends like the testbench's: STOP with the level released (halt), a
 * double bus fault (double_fault), STOP with a level the mask holds off
 * (stuck), or after +MAX_INSNS instructions (max_cycles).
 *
 * Usage: musashi_tb +IMAGE=<hex, one byte per line> +TRACE=<file>
 *                   [+MAX_INSNS=<n>]
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "m68kcpu.h"

#define IRQ_CELL  0x007F10u
#define BERR_CELL 0x007F20u

static unsigned char mem[0x10000];
static unsigned      irq_level;             // the level the program drives
static int           berr_off;              // BERR_CELL written: no bus-error region
static const char   *unsupported;           // a construct the reference does not model
static unsigned      unsupported_pc;

// The record being collected
static unsigned char  wval[0x10000];
static unsigned char  wtouch[0x10000];
static unsigned short wlist[4096];
static int            wcount;
static unsigned       mlist[40];             // group-0 frame bytes left out
static int            mcount;
static unsigned       vlist[16];
static int            vcount;
static unsigned       ipc, iop;             // the instruction of the record
static int            started;
static int            t_start;              // T was set as the instruction started
static int            last_vec = -1;        // the exception vector it fetched last
static long           boundaries, insns;
static FILE          *tf;

static void stop_unsupported(const char *what)
{
    if (!unsupported) {
        unsupported = what;
        unsupported_pc = REG_PPC;
    }
}

static int is_protected(unsigned a)
{
    unsigned m = a & 0xFFFFu;
    return m < 0x6000u || (m != a && ((m >= 0x7F00u && m < 0x8000u) || m >= 0xC000u));
}

static void berr_region(unsigned a)
{
    if (!berr_off && (a >> 20) == 0xBu)
        stop_unsupported("bus error region");
}

static void note_vec(unsigned a)
{
    unsigned v;
    if (a >= 0x400u || (a & 3u))
        return;
    v = a >> 2;
    if (v >= 72 && v <= 112 && (v & 7u) == 0)
        v = 24 + ((v >> 3) & 7u);
    else if (v == 24)
        v = 24 + irq_level;
    if (vcount < 16)
        vlist[vcount] = v;
    vcount++;
}

static void note_byte(unsigned a, unsigned v)
{
    if (!wtouch[a]) {
        wtouch[a] = 1;
        if (wcount < 4096)
            wlist[wcount] = (unsigned short)a;
        wcount++;
    }
    wval[a] = (unsigned char)v;
}

static unsigned peek16(unsigned a)
{
    return ((unsigned)mem[a & 0xFFFFu] << 8) | mem[(a + 1) & 0xFFFFu];
}

// xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
// Data accesses
// xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
static unsigned rd8(unsigned a)
{
    berr_region(a);
    note_vec(a);
    return mem[a & 0xFFFFu];
}

static unsigned rd16(unsigned a)
{
    berr_region(a);
    note_vec(a);
    return peek16(a);
}

static unsigned rd32(unsigned a)
{
    unsigned hi, lo;
    // An exception's vector: Musashi pushed the frame and set PC to the
    // vector's address (m68ki_jump_vector; an interrupt reads its vector
    // otherwise, and is not needed here)
    if (a < 0x400u && a == ADDRESS_68K(REG_PC))
        last_vec = (int)(a >> 2);
    if (a < 0x400u && a == ADDRESS_68K(REG_PC) && ((a >> 2) == 2 || (a >> 2) == 3)) {
        static const int skip[10] = {2, 3, 4, 5, 6, 7, 10, 11, 12, 13};
        int i;
        for (i = 0; i < 10 && mcount < 40; i++)
            mlist[mcount++] = (REG_A[7] + skip[i]) & 0xFFFFu;
    }
    hi = rd16(a);
    lo = rd16(a + 2);
    return (hi << 16) | lo;
}

static void wr16(unsigned a, unsigned be, unsigned v)
{
    berr_region(a);
    if (be & 2u)
        note_byte(a & 0xFFFFu, v >> 8);
    if (be & 1u)
        note_byte((a | 1u) & 0xFFFFu, v & 0xFFu);
    if (!is_protected(a)) {
        if (be & 2u)
            mem[a & 0xFFFFu] = (unsigned char)(v >> 8);
        if (be & 1u)
            mem[(a | 1u) & 0xFFFFu] = (unsigned char)v;
    }
    if (a == IRQ_CELL)
        irq_level = (be == 3u && (v >> 3) == 0x14A0u && (v & 7u) != 7u) ? (v & 7u) : 0;
    if (a == BERR_CELL && be == 3u && v == 0xBE00u)
        berr_off = 1;
}

unsigned int m68k_read_memory_8(unsigned int a)  { return rd8(a); }
unsigned int m68k_read_memory_16(unsigned int a) { return rd16(a); }
unsigned int m68k_read_memory_32(unsigned int a) { return rd32(a); }

void m68k_write_memory_8(unsigned int a, unsigned int v)
{
    if (a & 1u)
        wr16(a & ~1u, 1u, v & 0xFFu);
    else
        wr16(a, 2u, (v & 0xFFu) << 8);
}

void m68k_write_memory_16(unsigned int a, unsigned int v)
{
    wr16(a, 3u, v & 0xFFFFu);
}

void m68k_write_memory_32(unsigned int a, unsigned int v)
{
    wr16(a, 3u, v >> 16);
    wr16(a + 2, 3u, v & 0xFFFFu);
}

void m68k_write_memory_32_pd(unsigned int a, unsigned int v)
{
    wr16(a + 2, 3u, v & 0xFFFFu);
    wr16(a, 3u, v >> 16);
}

// PC-relative operands are data-port reads; Musashi skips their address
// error check
static void pcrel_odd(unsigned a)
{
    if (a & 1u)
        stop_unsupported("odd PC-relative read");
}

unsigned int m68k_read_pcrelative_8(unsigned int a)  { return rd8(a); }
unsigned int m68k_read_pcrelative_16(unsigned int a) { pcrel_odd(a); return rd16(a); }
unsigned int m68k_read_pcrelative_32(unsigned int a) { pcrel_odd(a); return rd32(a); }

// Immediate reads are instruction fetches
unsigned int m68k_read_immediate_16(unsigned int a)
{
    berr_region(a);
    return peek16(a);
}

unsigned int m68k_read_immediate_32(unsigned int a)
{
    berr_region(a);
    return (peek16(a) << 16) | peek16(a + 2);
}

unsigned int m68k_read_disassembler_8(unsigned int a)  { return mem[a & 0xFFFFu]; }
unsigned int m68k_read_disassembler_16(unsigned int a) { return peek16(a); }
unsigned int m68k_read_disassembler_32(unsigned int a) { return (peek16(a) << 16) | peek16(a + 2); }

// xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
// Trace
// xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
static int masked(unsigned a)
{
    int i;
    for (i = 0; i < mcount; i++)
        if (mlist[i] == a)
            return 1;
    return 0;
}

static void emit_record(unsigned npc)
{
    int i;
    fprintf(tf, "B %ld 1 %06x %04x %06x D", ++boundaries, ipc, iop, npc & 0xFFFFFFu);
    for (i = 0; i < 8; i++)
        fprintf(tf, " %08x", REG_D[i]);
    fprintf(tf, " A");
    for (i = 0; i < 7; i++)
        fprintf(tf, " %08x", REG_A[i]);
    fprintf(tf, " U %08x S %08x SR %04x W", m68k_get_reg(NULL, M68K_REG_USP),
            m68k_get_reg(NULL, M68K_REG_ISP), m68k_get_reg(NULL, M68K_REG_SR));
    if (wcount > 4096)
        fprintf(tf, " OVERFLOW");
    for (i = 0; i < wcount && i < 4096; i++) {
        if (!masked(wlist[i]))
            fprintf(tf, " %04x=%02x", wlist[i], wval[wlist[i]]);
        wtouch[wlist[i]] = 0;
    }
    if (vcount > 0) {
        fprintf(tf, " X");
        for (i = 0; i < vcount && i < 16; i++)
            fprintf(tf, " %u", vlist[i]);
    }
    fprintf(tf, "\n");
    wcount = 0;
    mcount = 0;
    vcount = 0;
}

// Before each instruction (M68K_INSTRUCTION_HOOK): the previous record ends
void musashi_tb_hook(unsigned int pc)
{
    CPU_INT_LEVEL = 0;  // the level is given between instructions
    if (started)
        emit_record(pc);
    started = 1;
    ipc = pc & 0xFFFFFFu;
    iop = peek16(pc);
    insns++;
    t_start = FLAG_T1 != 0;
    last_vec = -1;
}

// Line F: a 68000 has no line F instruction. Musashi's opcode table is the
// same for every CPU type and its handlers check the type, but MOVE16 (a
// 68040 instruction, 0xF600-0xF63F) does not: on a 68000 it would run
extern void (*m68ki_instruction_jump_table[0x10000])(void);

static void line_f(void)
{
    m68ki_exception_1111();
}

// TRAP #n, TRAPV, CHK and divide by zero: the 68000 follows the exception
// with a trace exception if T was set as the instruction started (the stacked
// PC is the handler's); Musashi's exception clears the pending trace
static int traced_exception(int v)
{
    return v == 5 || v == 6 || v == 7 || (v >= 32 && v <= 47);
}

static int load_image(const char *path)
{
    FILE *f = fopen(path, "r");
    char line[64];
    unsigned a = 0, v;
    if (!f)
        return 0;
    while (a < sizeof mem && fgets(line, sizeof line, f))
        if (sscanf(line, "%x", &v) == 1)
            mem[a++] = (unsigned char)v;
    fclose(f);
    return 1;
}

static const char *plusarg(int argc, char **argv, const char *name)
{
    size_t n = strlen(name);
    int i;
    for (i = 1; i < argc; i++)
        if (argv[i][0] == '+' && !strncmp(argv[i] + 1, name, n) && argv[i][1 + n] == '=')
            return argv[i] + 2 + n;
    return NULL;
}

int main(int argc, char **argv)
{
    const char *image = plusarg(argc, argv, "IMAGE");
    const char *trace = plusarg(argc, argv, "TRACE");
    const char *max_s = plusarg(argc, argv, "MAX_INSNS");
    long max_insns = max_s ? atol(max_s) : 2000000;
    const char *reason = NULL;

    if (!image || !load_image(image)) {
        fprintf(stderr, "[ERROR] +IMAGE=<hex> required\n");
        return 2;
    }
    tf = fopen(trace ? trace : "trace.txt", "w");
    if (!tf) {
        fprintf(stderr, "[ERROR] cannot open trace file\n");
        return 2;
    }

    m68k_init();
    m68k_set_cpu_type(M68K_CPU_TYPE_68000);
    for (unsigned op = 0xF000; op <= 0xFFFF; op++)
        m68ki_instruction_jump_table[op] = line_f;
    m68k_pulse_reset();
    vlist[0] = 0;  // the reset vectors (read as immediates)
    vlist[1] = 1;
    vcount = 2;

    while (!reason) {
        CPU_INT_LEVEL = irq_level << 8;  // taken, if above the mask, before the next instruction
        m68k_execute(1);                 // one instruction
        if (t_start && traced_exception(last_vec) && !CPU_STOPPED)
            m68ki_exception_trace();
        t_start = 0;
        if (unsupported)
            reason = "unsupported";
        else if (CPU_STOPPED & STOP_LEVEL_HALT)
            reason = "double_fault";
        else if (CPU_STOPPED && irq_level == 0)
            reason = "halt";
        else if (CPU_STOPPED && irq_level <= ((m68k_get_reg(NULL, M68K_REG_SR) >> 8) & 7u))
            reason = "stuck";
        else if (insns >= max_insns)
            reason = "max_cycles";
    }
    if (!strcmp(reason, "halt") || !strcmp(reason, "stuck"))
        emit_record(REG_PC);  // the STOP
    if (unsupported)
        fprintf(tf, "END unsupported %s at %06x boundaries=%ld\n", unsupported,
                unsupported_pc & 0xFFFFFFu, boundaries);
    else
        fprintf(tf, "END %s cycles=0 boundaries=%ld proto_violations=0 berrs=0\n", reason, boundaries);
    fclose(tf);
    printf("MUSASHI END reason=%s boundaries=%ld\n", reason, boundaries);
    return 0;
}
