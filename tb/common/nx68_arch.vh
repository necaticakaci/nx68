/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * File: nx68_arch.vh
 * Description: Architectural state access.
 *
 * The only place core-level testbenches reach inside the core. Everything
 * else goes through the nx68_core debug ports (dbg_boundary, dbg_next_pc,
 * dbg_insn_start, dbg_insn_pc, dbg_insn_op, dbg_halted). If a core variant
 * stores architectural state somewhere else, only this file changes.
 *
 * Testbenches instantiate the core under test as `dut`, the shell
 * tb/common/nx68_dut.v. NX68_CORE is the path of nx68_core from the
 * testbench.
 */

`ifndef NX68_ARCH_VH
`define NX68_ARCH_VH

`ifdef NX68_WB
`define NX68_CORE dut.u_wb.u_core
`elsif NX68_LEGACY
`define NX68_CORE dut.u_leg.u_core
`else
`define NX68_CORE dut.u_core
`endif

// nx68_regfile keeps D0-D7 (0..7) and A0-A6 (8..14) in the byte arrays
// g_rf.b0..b3, for either RF_FF setting. A7 is not among them: it is usp or
// ssp depending on SR.S. ARCH_SET_D/ARCH_SET_A take a variable or an array
// element as the value (it is part-selected).
`define ARCH_RF(n)         {`NX68_CORE.u_regfile.g_rf.b3[(n)], `NX68_CORE.u_regfile.g_rf.b2[(n)], \
                            `NX68_CORE.u_regfile.g_rf.b1[(n)], `NX68_CORE.u_regfile.g_rf.b0[(n)]}
`define ARCH_D(i)           `ARCH_RF(i)
`define ARCH_A(i)           `ARCH_RF(8 + (i))
`define ARCH_SET_RF(n, v)  begin `NX68_CORE.u_regfile.g_rf.b0[(n)] = v[7:0];   `NX68_CORE.u_regfile.g_rf.b1[(n)] = v[15:8]; \
                                 `NX68_CORE.u_regfile.g_rf.b2[(n)] = v[23:16]; `NX68_CORE.u_regfile.g_rf.b3[(n)] = v[31:24]; end
`define ARCH_SET_D(i, v)   `ARCH_SET_RF(i, v)
`define ARCH_SET_A(i, v)   `ARCH_SET_RF(8 + (i), v)
`define ARCH_USP           `NX68_CORE.u_regfile.usp
`define ARCH_SSP           `NX68_CORE.u_regfile.ssp
`define ARCH_SR            `NX68_CORE.u_regfile.sr

`endif
