/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * File: nx68_dut.v
 * Description: The core under test, as core-level testbenches see it.
 *
 * The testbenches instantiate this shell as `dut` in place of nx68_core; it
 * has nx68_core's ports and parameters.
 *
 * Built as it is, the shell holds nx68_core (instance u_core) and nothing
 * else. With NX68_WB defined it holds nx68_wb (instance u_wb) instead, with
 * both Wishbone buses turned back into the native ports by two simple
 * Wishbone slaves; with NX68_LEGACY, nx68_legacy (instance u_leg), with its
 * 68000 bus turned back into the native ports by a 68000 bus slave. The
 * testbenches, the memory model and all their checks then run unchanged
 * against the wrapper, and a checker stops the simulation when the wrapper
 * breaks a rule of its bus.
 *
 * Defines:  NX68_WB             test nx68_wb (needs rtl/nx68_wb.f)
 *           NX68_WB_CLASSIC=<m> 0 (default): B4 pipelined buses; slaves that
 *                               never stall answer with the native timing, so
 *                               cycle counts equal the native core's.
 *                               1: classic buses (CLASSIC = 1); slaves answer
 *                               one or more cycles after they see a request.
 *                               2: classic buses; slaves answer in the cycle
 *                               they see a request, when the memory model has
 *                               no wait (cycle counts equal the native
 *                               core's). Such a slave cannot be built on the
 *                               memory model's port, so the shell starts each
 *                               access from the core's own port inside u_wb,
 *                               and the checker requires the request on the
 *                               bus to be the one answered.
 *           NX68_WB_STALL=<p>   each cycle, with probability p percent, a
 *                               pipelined slave stalls, or a classic slave
 *                               (m = 1) is not ready yet (default 0)
 *           NX68_WB_IERR=<p>    the ibus slave answers a fetch with ibus_err
 *                               instead of ibus_ack with probability p
 *                               percent (default 0); the word comes with it,
 *                               so programs run on, and the checker follows
 *                               ibus_fault
 *           NX68_LEGACY         test nx68_legacy (needs rtl/nx68_legacy.f)
 *           NX68_LEGACY_DIV=<n> clk cycles per 68000 clock, 2 or more
 *                               (default 4); the shell makes enPhi1/enPhi2
 *           NX68_LEGACY_WAIT=<p> the 68000 bus slave delays DTACK or BERR by
 *                               a further clk cycle with probability p
 *                               percent in each (default 0)
 *           NX68_LEGACY_VPA=<p> the slave answers a data cycle with VPA (a
 *                               6800 cycle) with probability p percent
 *           NX68_LEGACY_DMA=<p> another master asks for the bus with
 *                               probability p percent at a rising edge
 *           NX68_LEGACY_HALT=<p> HALT goes low for 1-8 clocks with
 *                               probability p percent at a rising edge
 *           NX68_FETCH_BERR=<b> nx68_core's FETCH_BERR (default 0; nx68_legacy
 *                               has 1, nx68_wb 0)
 *           NX68_FETCH_DEPTH=<n>, NX68_FETCH_MAXOUT=<n>  the fetch queue's
 *                               (nx68_core, nx68_legacy; default: theirs)
 *           NX68_PACE=<b>       nx68_legacy's PACE (default 0): the single-
 *                               step testbench then checks nx68_pace's counts
 * Plusargs: +WB_SEED=<n>        seed of the stalls (else +MEM_SEED, else 1)
 *           +MEM_SEED=<n>       seed of the 68000 bus slave's waits
 *
 * fetch_err comes with fetch_ack: the fetch ended in a bus error (the
 * 68000 bus slave answers it with BERR; nx68_wb ignores it).
 * data_lock marks TAS's read and write (unknown with NX68_WB).
 * fetch_fc and data_fc are the core's function codes; with NX68_LEGACY the
 * FC pins of the bus cycle that made the request; unknown with NX68_WB.
 *
 * The defaults are in nx68_dut.vh, with NX68_SLOW, by which testbenches
 * stretch their cycle limits. Testbenches reach the core's state through
 * `NX68_CORE (nx68_arch.vh).
 */

`timescale 1ns/1ps
`include "nx68_dut.vh"
`ifdef NX68_LEGACY
`include "m68k_bus_check.vh"     // the 68000 bus checker
`endif

module nx68_dut #(
    parameter ENABLE_BCD = 1,
    parameter FAST_MUL   = 1,
    parameter RF_FF      = 0
) (
    input         clk,
    input         rst_n,

    output        fetch_req,
    output [23:0] fetch_addr,
    input  [15:0] fetch_data,
    input         fetch_ack,
    input         fetch_err,
    output [2:0]  fetch_fc,

    output        data_req,
    output        data_start,
    output        data_rw,
    output [23:0] data_addr,
    output [15:0] data_wdata,
    output [1:0]  data_size,
    input         data_ack,
    input  [15:0] data_rdata,
    output [2:0]  data_fc,
    output        data_lock,

    output [15:0] sr,
    input  [2:0]  ipl_n,
    input         berr_n,
    output        reset_out,

    output        dbg_boundary,
    output [31:0] dbg_next_pc,
    output        dbg_insn_start,
    output [31:0] dbg_insn_pc,
    output [15:0] dbg_insn_op,
    output        dbg_halted,
    output        halted         // stopped by a double bus fault
);

`ifdef NX68_WB

`ifndef NX68_WB_CLASSIC
`define NX68_WB_CLASSIC 0
`endif
`ifndef NX68_WB_STALL
`define NX68_WB_STALL 0
`endif
`ifndef NX68_WB_IERR
`define NX68_WB_IERR 0
`endif

    localparam CL = `NX68_WB_CLASSIC;  // 0 pipelined, 1 classic, 2 classic without wait

    wire        ibus_cyc, ibus_stb, ibus_ack, ibus_err, ibus_fault;
    wire [23:1] ibus_adr;
    wire [1:0]  ibus_sel;
    wire [15:0] ibus_dat_r;
    wire        dbus_cyc, dbus_stb, dbus_we, dbus_ack, dbus_err;
    wire [23:1] dbus_adr;
    wire [1:0]  dbus_sel;
    wire [15:0] dbus_dat_w, dbus_dat_r;
    reg         ibus_hold, dbus_hold;  // a pipelined slave stalls, a classic one is not ready
    reg         i_errpick;             // answer this cycle's fetch with ibus_err
    wire        ibus_stall = (CL == 0) && ibus_hold;
    wire        dbus_stall = (CL == 0) && dbus_hold;

    nx68_wb #(
        .ENABLE_BCD(ENABLE_BCD),
        .FAST_MUL(FAST_MUL),
        .RF_FF(RF_FF),
        .CLASSIC(CL != 0)
    ) u_wb (
        .clk(clk), .rst(!rst_n),
        .ibus_cyc(ibus_cyc), .ibus_stb(ibus_stb), .ibus_adr(ibus_adr), .ibus_sel(ibus_sel),
        .ibus_dat_r(ibus_dat_r), .ibus_ack(ibus_ack), .ibus_err(ibus_err),
        .ibus_stall(ibus_stall), .ibus_fault(ibus_fault),
        .dbus_cyc(dbus_cyc), .dbus_stb(dbus_stb), .dbus_we(dbus_we), .dbus_adr(dbus_adr),
        .dbus_sel(dbus_sel), .dbus_dat_w(dbus_dat_w), .dbus_dat_r(dbus_dat_r),
        .dbus_ack(dbus_ack), .dbus_err(dbus_err), .dbus_stall(dbus_stall),
        .ipl_n(ipl_n), .reset_out(reset_out), .halted(halted), .sr(sr),
        .dbg_boundary(dbg_boundary), .dbg_next_pc(dbg_next_pc),
        .dbg_insn_start(dbg_insn_start), .dbg_insn_pc(dbg_insn_pc),
        .dbg_insn_op(dbg_insn_op), .dbg_halted(dbg_halted)
    );
    assign fetch_fc  = 3'bxxx; // nx68_wb has none
    assign data_fc   = 3'bxxx;
    assign data_lock = 1'bx;

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Stalls and fetch errors
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    integer stall_seed;
    initial begin
        if (!$value$plusargs("WB_SEED=%d", stall_seed) &&
            !$value$plusargs("MEM_SEED=%d", stall_seed)) stall_seed = 1;
        ibus_hold = 1'b0;
        dbus_hold = 1'b0;
        i_errpick = 1'b0;
    end
    always @(posedge clk) begin
        ibus_hold <= ({$random(stall_seed)} % 100) < `NX68_WB_STALL;
        dbus_hold <= ({$random(stall_seed)} % 100) < `NX68_WB_STALL;
        if (`NX68_WB_IERR > 0)  // (keeps the stall pattern of a seed without it)
            i_errpick <= ({$random(stall_seed)} % 100) < `NX68_WB_IERR;
    end

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // ibus slave. Pipelined: a request taken is a native fetch request that
    // cycle. Classic: the request on the bus becomes a native fetch request
    // in its first cycle in which the slave is ready. Without wait: the
    // core's own requests. The answer is ibus_ack, or ibus_err when picked
    // (with the word all the same).
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    wire i_take   = ibus_cyc && ibus_stb && !ibus_stall;
    reg  ic_busy;  // classic: the request on the bus was issued
    wire ic_start = ibus_cyc && ibus_stb && !ic_busy && !ibus_hold;
    wire i_answer = (CL == 1) ? (ic_busy && fetch_ack) : fetch_ack;

    assign fetch_req  = (CL == 0) ? i_take : (CL == 1) ? ic_start : u_wb.fetch_req;
    assign fetch_addr = (CL == 2) ? u_wb.fetch_addr : {ibus_adr, 1'b0};
    assign ibus_ack   = i_answer && !i_errpick;
    assign ibus_err   = i_answer && i_errpick;
    assign ibus_dat_r = fetch_data;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) ic_busy <= 1'b0;
        else        ic_busy <= ic_start || (ic_busy && !fetch_ack);
    end

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // dbus slave. Pipelined: a request taken starts a native transaction that
    // cycle, which is held from a copy of the request until its acknowledge
    // or bus error (berr_n, answered as dbus_err). Classic: the request on the
    // bus, which stays unchanged until it is answered, starts a native
    // transaction in its first cycle in which the slave is ready. Without
    // wait: the core's own transactions.
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    wire        d_take   = dbus_cyc && dbus_stb && !dbus_stall;
    reg         dc_busy;   // classic: the request on the bus was started
    wire        dc_start = dbus_cyc && dbus_stb && !dc_busy && !dbus_hold;
    reg         d_busy;    // pipelined: taken, not yet answered
    reg         d_rw;
    reg  [23:0] d_addr;
    reg  [1:0]  d_size;
    reg  [15:0] d_wdata;

    // the request on the bus in the native port's terms
    wire        b_rw    = !dbus_we;
    wire [23:0] b_addr  = {dbus_adr, dbus_sel == 2'b01};
    wire [1:0]  b_size  = (dbus_sel != 2'b11) ? 2'b00 : 2'b01;
    wire        d_live  = (CL == 0) ? d_busy : (CL == 1) ? dc_busy : 1'b1; // may be answered

    assign data_req   = (CL == 0) ? (d_take || d_busy) : (CL == 1) ? (dc_start || dc_busy)   : u_wb.data_req;
    assign data_start = (CL == 0) ? d_take : (CL == 1) ? dc_start   : u_wb.data_start;
    assign data_rw    = (CL == 0) ? (d_take ? b_rw : d_rw)          : (CL == 1) ? b_rw       : u_wb.data_rw;
    assign data_addr  = (CL == 0) ? (d_take ? b_addr : d_addr)      : (CL == 1) ? b_addr     : u_wb.data_addr;
    assign data_size  = (CL == 0) ? (d_take ? b_size : d_size)      : (CL == 1) ? b_size     : u_wb.data_size;
    assign data_wdata = (CL == 0) ? (d_take ? dbus_dat_w : d_wdata) : (CL == 1) ? dbus_dat_w : u_wb.data_wdata;
    assign dbus_ack   = d_live && data_ack;
    assign dbus_err   = d_live && !berr_n;
    assign dbus_dat_r = data_rdata;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            d_busy  <= 1'b0;
            dc_busy <= 1'b0;
        end else begin
            d_busy  <= d_take || (d_busy && !(dbus_ack || dbus_err));
            dc_busy <= dc_start || (dc_busy && !(dbus_ack || dbus_err));
            if (d_take) begin
                d_rw    <= b_rw;
                d_addr  <= b_addr;
                d_size  <= b_size;
                d_wdata <= dbus_dat_w;
            end
        end
    end

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Wishbone checker: what the master must keep to
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    wire        i_ans = ibus_ack || ibus_err;
    wire        d_ans = dbus_ack || dbus_err;
    reg         i_held, d_held;    // last cycle's request is waiting: stalled
                                   // (pipelined) or not yet answered (classic)
    reg         i_errd;            // an ibus_err was answered since reset
    reg  [23:1] i_hadr;
    reg  [41:0] d_hreq;            // we, sel, adr, dat_w
    integer     i_open, d_open;    // pipelined: taken, not yet answered
    reg  [23:1] nf [0:3];          // without wait: fetches issued, oldest first
    integer     nf_n;
    reg  [41:0] nd;                // without wait: the data request issued last

    task wb_fail;
        input [8*64-1:0] msg;
        begin
            $display("[WB PROTOCOL] t=%0t: %0s", $time, msg);
            $finish;
        end
    endtask

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            i_held <= 1'b0;
            d_held <= 1'b0;
            i_errd <= 1'b0;
            i_open = 0;
            d_open = 0;
            nf_n   = 0;
        end else begin
            // (=== and !== below: an unknown value must fail a check, not skip it)
            if ((^{ibus_cyc, ibus_stb, dbus_cyc, dbus_stb}) === 1'bx)
                wb_fail("cyc or stb unknown");
            if (ibus_stb && (^ibus_adr) === 1'bx)
                wb_fail("ibus: a request with an unknown address");
            if (dbus_stb && (^{dbus_we, dbus_sel, dbus_adr, dbus_we ? dbus_dat_w : 16'd0}) === 1'bx)
                wb_fail("dbus: a request with unknown address, selects or data");
            if (ibus_stb && !ibus_cyc)
                wb_fail("ibus: stb without cyc");
            if (dbus_stb && !dbus_cyc)
                wb_fail("dbus: stb without cyc");
            if (i_held && !(ibus_stb && ibus_adr === i_hadr))
                wb_fail("ibus: a waiting request was changed or withdrawn");
            if (d_held && !(dbus_stb && {dbus_we, dbus_sel, dbus_adr, dbus_dat_w} === d_hreq))
                wb_fail("dbus: a waiting request was changed or withdrawn");
            if (ibus_stb && ibus_sel != 2'b11)
                wb_fail("ibus: not a word read");
            if (dbus_stb && dbus_sel == 2'b00)
                wb_fail("dbus: no byte selected");
            if (!ibus_cyc && i_open != 0)
                wb_fail("ibus: cyc fell with transfers outstanding");
            if (!dbus_cyc && d_open != 0)
                wb_fail("dbus: cyc fell with a transfer outstanding");
            if (ibus_fault !== i_errd)
                wb_fail("ibus: ibus_fault does not follow ibus_err");

            if (CL == 0) begin
                i_open = i_open + i_take - i_ans;
                d_open = d_open + d_take - d_ans;
                if (i_open > 3)
                    wb_fail("ibus: more than three transfers outstanding");
                if (d_open > 1)
                    wb_fail("dbus: a second transfer before the first was answered");
                if (i_open < 0 || d_open < 0)
                    wb_fail("an answer with no transfer outstanding (testbench slave)");
            end else begin
                if ((i_ans && !ibus_stb) || (d_ans && !dbus_stb))
                    wb_fail("an answer with no request on the bus (testbench slave)");
            end

            if (CL == 2) begin
                if (i_ans) begin
                    if (nf_n == 0 || ibus_adr !== nf[0])
                        wb_fail("ibus: the request on the bus is not the one answered");
                    nf[0] = nf[1]; nf[1] = nf[2]; nf[2] = nf[3];
                    nf_n = nf_n - 1;
                end
                if (fetch_req) begin
                    nf[nf_n] = fetch_addr[23:1];
                    nf_n = nf_n + 1;
                end
                if (d_ans && !({dbus_we, dbus_sel, dbus_adr} === nd[41:16] && (!dbus_we || dbus_dat_w === nd[15:0])))
                    wb_fail("dbus: the request on the bus is not the one answered");
                if (data_start)
                    nd = {!data_rw, (data_size == 2'b00) ? (data_addr[0] ? 2'b01 : 2'b10) : 2'b11,
                          data_addr[23:1], data_wdata};
            end

            i_held <= ibus_stb && ((CL != 0) ? !i_ans : ibus_stall);
            d_held <= dbus_stb && ((CL != 0) ? !d_ans : dbus_stall);
            i_errd <= i_errd || ibus_err;
            i_hadr <= ibus_adr;
            d_hreq <= {dbus_we, dbus_sel, dbus_adr, dbus_dat_w};
        end
    end

`elsif NX68_LEGACY

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // 68000 clock: a rising edge (enPhi1) every NX68_LEGACY_DIV clk cycles and
    // a falling edge (enPhi2) half-way
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    localparam DIV = `NX68_LEGACY_DIV;  // 2 or more
    reg  [7:0]  ph_cnt;
    initial ph_cnt = 8'd0;
    wire        enPhi1 = (ph_cnt == 8'd0);
    wire        enPhi2 = (ph_cnt == DIV / 2);
    always @(posedge clk)
        ph_cnt <= (ph_cnt == DIV - 1) ? 8'd0 : ph_cnt + 8'd1;

    wire        ASn, UDSn, LDSn, eRWn, oRESETn, oHALTEDn, FC0, FC1, FC2, E, VMAn, BGn;
    wire [23:1] eab;
    wire [15:0] oEdb;
    reg         DTACKn, BERRn, VPAn, HALTn, BRn, BGACKn;
    reg  [15:0] iEdb;

    nx68_legacy #(
        .ENABLE_BCD(ENABLE_BCD),
        .FAST_MUL(FAST_MUL),
        .RF_FF(RF_FF)
`ifdef NX68_FETCH_DEPTH
        , .FETCH_DEPTH(`NX68_FETCH_DEPTH)
`endif
`ifdef NX68_FETCH_MAXOUT
        , .FETCH_MAXOUT(`NX68_FETCH_MAXOUT)
`endif
`ifdef NX68_PACE
        , .PACE(`NX68_PACE)
`endif
    ) u_leg (
        .clk(clk), .HALTn(HALTn), .extReset(!rst_n), .pwrUp(!rst_n),
        .enPhi1(enPhi1), .enPhi2(enPhi2),
        .eRWn(eRWn), .ASn(ASn), .LDSn(LDSn), .UDSn(UDSn),
        .E(E), .VMAn(VMAn), .E_PosClkEn(), .E_NegClkEn(),
        .FC0(FC0), .FC1(FC1), .FC2(FC2), .BGn(BGn), .oRESETn(oRESETn), .oHALTEDn(oHALTEDn),
        .DTACKn(DTACKn), .VPAn(VPAn), .BERRn(BERRn), .BRn(BRn), .BGACKn(BGACKn),
        .IPL0n(ipl_n[0]), .IPL1n(ipl_n[1]), .IPL2n(ipl_n[2]),
        .iEdb(iEdb), .oEdb(oEdb), .eab(eab),
        .sr(sr),
        .dbg_boundary(dbg_boundary), .dbg_next_pc(dbg_next_pc),
        .dbg_insn_start(dbg_insn_start), .dbg_insn_pc(dbg_insn_pc),
        .dbg_insn_op(dbg_insn_op), .dbg_halted(dbg_halted)
    );
    assign reset_out = !oRESETn;
    assign halted    = !oHALTEDn;

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // 68000 bus slave. A cycle becomes a native request once its data strobes
    // are out (with AS for a read, a clock later for a write): the wrapper's
    // instruction fetches to the fetch port, the others to the data port (by
    // the wrapper's own flag: PC-relative operands are program space too, and
    // the memory model keeps the data port's rules). DTACK, or BERR for the
    // testbench's berr_n or fetch_err, follows the native answer, after random wait clk
    // cycles (NX68_LEGACY_WAIT percent each), and stays low with the read word
    // until AS or UDS/LDS rise (a read-modify-write keeps AS low for its
    // write, which is answered anew). A write therefore takes one wait state. A data cycle is
    // answered with VPA instead of DTACK with probability NX68_LEGACY_VPA
    // percent: the wrapper then ends it as a 6800 cycle.
    // An interrupt acknowledge (FC 7) is the slave's own: each is answered,
    // at random, with VPA (autovector 24 + L), DTACK with vector 24 + L,
    // DTACK with vector 64 + 8L, or BERR (spurious interrupt, vector 24),
    // D15-D8 and unused data 0xA5. The co-simulation's programs and trace treat
    // the last three like the autovector.
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    wire        b_strobe = !ASn && !(UDSn && LDSn);
    wire        b_prog   = u_leg.c_fetch;           // an instruction fetch (see above)
    wire        b_iack   = FC2 && FC1 && FC0;       // an interrupt acknowledge
    wire [2:0]  b_lvl    = eab[3:1];                // ... of this level
    reg  [1:0]  s_iack;                             // its answer: VPA, 24 + L, 64 + 8L, BERR
    integer     iack_seed, iack_pick;
    reg         s_busy;                             // native request out, not answered
    reg         s_ans;                              // answered: DTACK or BERR follows
    reg         s_berr;
    reg         s_vpa;                              // answer with VPA
    reg         s_dreq;                             // native data request held
    reg         s_hold;                             // a random wait in this clk cycle
    reg         s_vpick, m_pick, m_twopick, h_pick; // random choices, see below
    reg  [2:0]  m_len, h_len;
    integer     wait_seed;
    wire        s_start  = b_strobe && !s_busy && !s_ans;
    wire        s_answer = s_busy && (b_iack || (b_prog ? fetch_ack : (data_ack || !berr_n)));

    assign fetch_req  = s_start && b_prog;
    assign fetch_addr = {eab, 1'b0};
    assign data_start = s_start && !b_prog && !b_iack;
    assign data_req   = data_start || s_dreq;
    assign data_rw    = eRWn;
    assign data_addr  = {eab, UDSn};       // odd: LDS alone
    assign data_size  = (UDSn || LDSn) ? 2'b00 : 2'b01;
    assign data_wdata = oEdb;
    assign fetch_fc   = {FC2, FC1, FC0};
    assign data_fc    = {FC2, FC1, FC0};
    assign data_lock  = u_leg.data_lock;   // the core holds it with the request

    // (an option at 0 draws no numbers: the other options keep their pattern)
    initial begin
        if (!$value$plusargs("MEM_SEED=%d", wait_seed)) wait_seed = 1;
        iack_seed = wait_seed + 1000;  // its own sequence
        {s_hold, s_vpick, m_pick, m_twopick, h_pick} = 5'd0;
        {m_len, h_len} = 6'd0;
    end
    always @(posedge clk) begin
        s_hold <= ({$random(wait_seed)} % 100) < `NX68_LEGACY_WAIT;
        if (`NX68_LEGACY_VPA > 0)
            s_vpick <= ({$random(wait_seed)} % 100) < `NX68_LEGACY_VPA;
        if (`NX68_LEGACY_DMA > 0) begin
            m_pick    <= ({$random(wait_seed)} % 100) < `NX68_LEGACY_DMA;
            m_twopick <= ({$random(wait_seed)} % 4) == 0;
            m_len     <= $random(wait_seed);
        end
        if (`NX68_LEGACY_HALT > 0) begin
            h_pick <= ({$random(wait_seed)} % 100) < `NX68_LEGACY_HALT;
            h_len  <= $random(wait_seed);
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s_busy <= 1'b0;
            s_ans  <= 1'b0;
            s_berr <= 1'b0;
            s_vpa  <= 1'b0;
            s_dreq <= 1'b0;
            s_iack <= 2'd0;
            DTACKn <= 1'b1;
            BERRn  <= 1'b1;
            VPAn   <= 1'b1;
        end else begin
            if (s_start) begin
                iack_pick = {$random(iack_seed)} % 4;
                s_busy <= 1'b1;
                s_dreq <= !b_prog && !b_iack;
                s_vpa  <= b_iack ? (iack_pick == 0) : (!b_prog && s_vpick);
                s_iack <= iack_pick;
            end
            if (s_answer) begin
                s_busy <= 1'b0;
                s_dreq <= 1'b0;
                s_ans  <= 1'b1;
                if (b_iack) begin
                    s_berr <= (s_iack == 2'd3);
                    iEdb   <= {8'hA5, (s_iack == 2'd1) ? 8'd24 + {5'd0, b_lvl} :
                                      (s_iack == 2'd2) ? 8'd64 + {2'd0, b_lvl, 3'd0} : 8'hA5};
                end else begin
                    s_berr <= b_prog ? fetch_err : !data_ack;
                    iEdb   <= b_prog ? fetch_data : data_rdata;
                end
            end
            if (s_ans && !ASn && DTACKn && BERRn && VPAn && !s_hold) begin
                DTACKn <= s_berr || s_vpa;
                BERRn  <= !s_berr;
                VPAn   <= s_berr || !s_vpa;
            end
            if (ASn || (UDSn && LDSn)) begin
                s_ans  <= 1'b0;
                DTACKn <= 1'b1;
                BERRn  <= 1'b1;
                VPAn   <= 1'b1;
            end
        end
    end

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // The FC pins of a cycle are the function code the core gave its request:
    // a data request's while the core holds it, a fetch's as it asked (the
    // wrapper performs fetches in the order of the requests, stale ones too).
    // TAS's write (data_lock) comes in the AS cycle of its read.
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    reg  [2:0]  fcq [0:3];    // fetch requests waiting, oldest first
    integer     fcq_n, fcq_i;
    reg         lock_rd;      // TAS's read done in this AS cycle

    always @(posedge clk) begin
        if (!rst_n) begin
            fcq_n   = 0;
            lock_rd = 1'b0;
        end else begin
            if (s_start && b_prog) begin
                if (fcq_n == 0 || {FC2, FC1, FC0} !== fcq[0]) begin
                    $display("[68K PROTOCOL] t=%0t: a fetch with FC %0d, the core asked for %0d",
                             $time, {FC2, FC1, FC0}, fcq_n == 0 ? 3'bxxx : fcq[0]);
                    $finish;
                end
                for (fcq_i = 0; fcq_i < 3; fcq_i = fcq_i + 1) fcq[fcq_i] = fcq[fcq_i + 1];
                fcq_n = fcq_n - 1;
            end
            if (s_start && !b_prog && {FC2, FC1, FC0} !== u_leg.data_fc) begin
                $display("[68K PROTOCOL] t=%0t: a data cycle with FC %0d, the core's is %0d",
                         $time, {FC2, FC1, FC0}, u_leg.data_fc);
                $finish;
            end
            // TAS: its write in the cycle of its read (AS low in between)
            if (ASn)
                lock_rd = 1'b0;
            if (s_start && !b_prog && u_leg.data_lock) begin
                if (eRWn) begin
                    lock_rd = 1'b1;
                end else if (!lock_rd) begin
                    $display("[68K PROTOCOL] t=%0t: TAS's write not in the cycle of its read", $time);
                    $finish;
                end
            end
            if (u_leg.fetch_req) begin
                if (fcq_n == 4) begin
                    $display("[68K PROTOCOL] t=%0t: more than four fetches waiting", $time);
                    $finish;
                end
                fcq[fcq_n] = u_leg.fetch_fc;
                fcq_n = fcq_n + 1;
            end
        end
    end

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Another bus master: with probability NX68_LEGACY_DMA percent at a rising
    // edge it asks with BR (once BG from an earlier grant is back high) and
    // waits for BG; then it takes the bus with BGACK and releases BR
    // (three-wire arbitration), or, one time in four, keeps BR low instead
    // (two-wire), for 1-8 clocks. And HALT, low for 1-8 clocks with
    // probability NX68_LEGACY_HALT percent at a rising edge. All change at
    // rising edges.
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    localparam [2:0] M_IDLE = 3'd0, M_REQ = 3'd1, M_TAKE = 3'd2, M_OWN = 3'd3, M_TWO = 3'd4;
    reg  [2:0]  m_st, m_cnt, h_cnt;
    reg         m_two;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            m_st   <= M_IDLE;
            m_two  <= 1'b0;
            m_cnt  <= 3'd0;
            h_cnt  <= 3'd0;
            BRn    <= 1'b1;
            BGACKn <= 1'b1;
            HALTn  <= 1'b1;
        end else if (enPhi1) begin
            case (m_st)
                M_IDLE:   // not while an earlier grant is out
                    if (m_pick && BGn) begin
                        BRn   <= 1'b0;
                        m_two <= m_twopick;
                        m_st  <= M_REQ;
                    end
                M_REQ:
                    if (!BGn) begin
                        m_cnt <= m_len;
                        m_st  <= m_two ? M_TWO : M_TAKE;
                    end
                M_TAKE:   // the bus is free once AS is high
                    if (ASn) begin
                        BGACKn <= 1'b0;
                        BRn    <= 1'b1;
                        m_st   <= M_OWN;
                    end
                M_OWN:
                    if (m_cnt == 3'd0) begin
                        BGACKn <= 1'b1;
                        m_st   <= M_IDLE;
                    end else begin
                        m_cnt <= m_cnt - 3'd1;
                    end
                M_TWO:
                    if (m_cnt == 3'd0) begin
                        BRn  <= 1'b1;
                        m_st <= M_IDLE;
                    end else begin
                        m_cnt <= m_cnt - 3'd1;
                    end
                default:
                    m_st <= M_IDLE;
            endcase
            if (HALTn) begin
                if (h_pick) begin
                    HALTn <= 1'b0;
                    h_cnt <= h_len;
                end
            end else if (h_cnt == 3'd0) begin
                HALTn <= 1'b1;
            end else begin
                h_cnt <= h_cnt - 3'd1;
            end
        end
    end

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // 68000 bus checker: what the wrapper must keep to
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    m68k_bus_check u_check (
        .clk(clk), .rst_n(rst_n), .enPhi1(enPhi1), .enPhi2(enPhi2),
        .ASn(ASn), .UDSn(UDSn), .LDSn(LDSn), .eRWn(eRWn), .FC2(FC2), .FC1(FC1), .FC0(FC0),
        .eab(eab), .oEdb(oEdb), .E(E), .VMAn(VMAn), .BGn(BGn), .oRESETn(oRESETn),
        .DTACKn(DTACKn), .BERRn(BERRn), .HALTn(HALTn), .BRn(BRn), .BGACKn(BGACKn)
    );

`else

    nx68_core #(
        .ENABLE_BCD(ENABLE_BCD),
        .FAST_MUL(FAST_MUL),
        .RF_FF(RF_FF),
        .FETCH_BERR(`NX68_FETCH_BERR)
`ifdef NX68_FETCH_DEPTH
        , .FETCH_DEPTH(`NX68_FETCH_DEPTH)
`endif
`ifdef NX68_FETCH_MAXOUT
        , .FETCH_MAXOUT(`NX68_FETCH_MAXOUT)
`endif
    ) u_core (
        .clk(clk), .rst_n(rst_n),
        .fetch_req(fetch_req), .fetch_addr(fetch_addr),
        .fetch_data(fetch_data), .fetch_ack(fetch_ack), .fetch_err(fetch_err), .fetch_fc(fetch_fc),
        .data_req(data_req), .data_start(data_start), .data_rw(data_rw), .data_addr(data_addr),
        .data_wdata(data_wdata), .data_size(data_size),
        .data_ack(data_ack), .data_rdata(data_rdata), .data_fc(data_fc), .data_lock(data_lock),
        .sr(sr), .ipl_n(ipl_n), .berr_n(berr_n), .reset_out(reset_out), .halted(halted),
        .dbg_boundary(dbg_boundary), .dbg_next_pc(dbg_next_pc),
        .dbg_insn_start(dbg_insn_start), .dbg_insn_pc(dbg_insn_pc),
        .dbg_insn_op(dbg_insn_op), .dbg_halted(dbg_halted)
    );

`endif

endmodule
