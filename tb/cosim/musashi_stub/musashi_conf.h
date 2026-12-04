/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * File: musashi_conf.h
 * Description: Musashi configuration of the co-simulation reference
 *              (musashi_tb.c), passed as MUSASHI_CNF. Sets the options the
 *              reference needs; Musashi's own m68kconf.h supplies the rest
 *              (each of its options is guarded by #ifndef).
 *
 * A 68000 only, without the FPU and the PMMU: the stubs in this directory
 * stand in for m68kfpu.c, m68kmmu.h and SoftFloat, which are not part of
 * this repository (their code is never reached on a 68000).
 */

#ifndef MUSASHI_CONF_H
#define MUSASHI_CONF_H

#define M68K_EMULATE_010            M68K_OPT_OFF
#define M68K_EMULATE_EC020          M68K_OPT_OFF
#define M68K_EMULATE_020            M68K_OPT_OFF
#define M68K_EMULATE_030            M68K_OPT_OFF
#define M68K_EMULATE_040            M68K_OPT_OFF
#define M68K_EMULATE_PMMU           M68K_OPT_OFF

// immediate reads are instruction fetches; data and PC-relative reads are
// data-port reads, and only those log exception vectors
#define M68K_SEPARATE_READS         M68K_OPT_ON

#define M68K_EMULATE_TRACE          M68K_OPT_ON
#define M68K_EMULATE_ADDRESS_ERROR  M68K_OPT_ON

// called before each instruction: a trace record ends there
#define M68K_INSTRUCTION_HOOK       M68K_OPT_SPECIFY_HANDLER
#define M68K_INSTRUCTION_CALLBACK(pc) musashi_tb_hook(pc)
void musashi_tb_hook(unsigned int pc);

#include "m68kconf.h"

#endif
