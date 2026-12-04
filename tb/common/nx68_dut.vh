/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * File: nx68_dut.vh
 * Description: What testbenches need to know about the core under test.
 *
 * The defaults of the options of tb/common/nx68_dut.v, and NX68_SLOW: how
 * many times slower than the native ports the core under test may run, by
 * which testbenches stretch their cycle limits. On the 68000 bus of
 * nx68_legacy an access takes four 68000 clocks of NX68_LEGACY_DIV clk
 * cycles each, where the native ports take one clk cycle.
 */

`ifndef NX68_DUT_VH
`define NX68_DUT_VH

`ifndef NX68_LEGACY_DIV
`define NX68_LEGACY_DIV 4
`endif
`ifndef NX68_LEGACY_WAIT
`define NX68_LEGACY_WAIT 0
`endif
`ifndef NX68_LEGACY_VPA
`define NX68_LEGACY_VPA 0
`endif
`ifndef NX68_LEGACY_DMA
`define NX68_LEGACY_DMA 0
`endif
`ifndef NX68_LEGACY_HALT
`define NX68_LEGACY_HALT 0
`endif
`ifndef NX68_FETCH_BERR
`define NX68_FETCH_BERR 0
`endif

`ifdef NX68_LEGACY
`define NX68_SLOW (16 * `NX68_LEGACY_DIV)
`else
`define NX68_SLOW 1
`endif

`endif
