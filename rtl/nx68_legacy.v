/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: CERN-OHL-W-2.0 OR GPL-2.0-or-later
 *
 * File: nx68_legacy.v
 * Description: nx68 core on a 68000 bus.
 *
 * Clock: clk, with the clock enables enPhi1 and enPhi2 marking the clk
 * cycles that end in a rising (enPhi1) or falling (enPhi2) edge of the
 * 68000 clock being emulated; they alternate. Outputs change and inputs are
 * sampled at those edges only, as on a 68000. The core itself runs on every
 * clk, so between bus cycles it executes faster than a 68000.
 *
 * One bus cycle at a time, in the 68000's bus states, two per 68000 clock:
 *   S0-S1  begins at a rising edge when a request waits and the bus is
 *          free: address, FC and write data are put out, R/W is high
 *   S2-S3  rising edge: AS low; UDS/LDS low for a read, R/W low for a write
 *   S4-S5  rising edge: UDS/LDS low for a write. DTACK and BERR are sampled
 *          at every falling edge; S4-S5 repeats until one of them was seen,
 *          or a 6800 cycle ends (wait states)
 *   S6-S7  falling edge: read data taken, AS and UDS/LDS high. The next
 *          cycle can begin at the following rising edge
 * TAS reads and writes as one read-modify-write cycle: AS stays low after
 * the read, R/W goes low at a rising edge once the core has its write out,
 * and the write goes on from S2-S3 (UDS/LDS low a clock later). No other
 * cycle begins and the bus is not granted in between.
 * A cycle takes four 68000 clocks without wait states. Data accesses go
 * before instruction fetches, which wait in a queue of three (the core
 * issues them without waiting). The word a cycle brings reaches the core in
 * the clk cycle after the falling edge that took it; a request the core
 * makes in that clk cycle (the low word of a long access) can begin at the
 * next rising edge.
 *
 * Pins:
 *   FC0-2     the core's function code of the access, as on a 68000: program
 *             space for fetches, PC-relative operands and the reset vectors,
 *             data space for the others; supervisor for exception frames,
 *             vectors and RTE's pops, else S when the core made the request
 *   BERRn     ends a data access with a bus error. An instruction fetch it
 *             ends brings the core a word marked faulty (FETCH_BERR = 1, the
 *             default): the core takes a bus error if it uses the word, as
 *             the 68000 does (NX68 fetches further ahead: a word it throws
 *             away does not fault). With FETCH_BERR = 0 such a fetch is
 *             completed as if acknowledged
 *   HALTn     low: no new bus cycle begins
 *   oRESETn   low for 124 68000 clocks for the RESET instruction, once the
 *             bus is idle; no bus cycle begins before it is high again
 *   E         the 6800 clock, a tenth of the 68000 clock (6 low, 4 high),
 *             running from power-up; E_PosClkEn / E_NegClkEn mark the clk
 *             cycles that end in its edges
 *   VPAn      low instead of DTACK: a 6800 cycle. VMA goes low at the falling
 *             edge two clocks before E rises, the cycle ends with its data
 *             taken as E falls, and VMA rises at the next rising edge
 *   BRn       another master asks for the bus: no new cycle begins, and BG
 *             goes low at the first rising edge with the bus idle
 *   BGACKn    another master has the bus: BG goes high, and no cycle begins
 *             while BGACK is low. BG also goes high when BR does (a request
 *             withdrawn, or two-wire arbitration without BGACK)
 *   oHALTEDn  low once the core halts on a double bus fault (a bus error or
 *             an odd stack pointer while it processes a bus or address error
 *             or the reset, or while it stacks with an odd SSP), until reset;
 *             no bus cycle begins
 * HALT, VPA, BR and BGACK are sampled at rising edges, DTACK and BERR at
 * falling edges.
 * Interrupts: with IACK = 1 (the default) as on a 68000, an interrupt
 * acknowledge cycle: FC 7, A23-A4 high, A3-A1 the level, a read with both
 * data strobes; DTACK with the vector number on D7-D0, VPA for the
 * autovector (a 6800 cycle), or BERR for a spurious interrupt. With IACK = 0
 * the core autovectors inside, without that cycle.
 * extReset and pwrUp are synchronous and active high; either resets the
 * core, and pwrUp also restarts E.
 * PACE = 1 (default 0): about a 68000's speed. nx68_pace counts the 68000's
 * clocks of each instruction the core finishes, and no bus cycle begins
 * while the core is ahead of them.
 */

module nx68_legacy #(
    parameter ENABLE_BCD   = 1,
    parameter FAST_MUL     = 1,
    parameter RF_FF        = 0,
    parameter IACK         = 1,
    parameter FETCH_BERR   = 1,
    parameter FETCH_DEPTH  = 4,
    parameter FETCH_MAXOUT = 1,  // one fetch out: the bus takes one cycle at a time
    parameter PACE         = 0   // 1: approx 68000 instruction clock timing
) (
    input             clk,
    input             HALTn,
    input             extReset,
    input             pwrUp,
    input             enPhi1,
    input             enPhi2,

    output reg        eRWn,
    output reg        ASn,
    output reg        LDSn,
    output reg        UDSn,
    output reg        E,
    output reg        VMAn,
    output            E_PosClkEn,
    output            E_NegClkEn,

    output            FC0,
    output            FC1,
    output            FC2,
    output reg        BGn,
    output reg        oRESETn,
    output            oHALTEDn,
    input             DTACKn,
    input             VPAn,
    input             BERRn,
    input             BRn,
    input             BGACKn,
    input             IPL0n,
    input             IPL1n,
    input             IPL2n,
    input      [15:0] iEdb,
    output reg [15:0] oEdb,
    output reg [23:1] eab,

    // nx68-only outputs
    output     [15:0] sr,
    output            dbg_boundary,
    output     [31:0] dbg_next_pc,
    output            dbg_insn_start,
    output     [31:0] dbg_insn_pc,
    output     [15:0] dbg_insn_op,
    output            dbg_halted
);

    wire        rst = extReset || pwrUp;

    wire        fetch_req;
    // verilator lint_off UNUSEDSIGNAL
    wire [23:0] fetch_addr; // even: bit 0 is not used
    wire [2:0]  fetch_fc;   // program space: only S is used
    wire        data_req;   // data_start marks the requests instead
    // verilator lint_on UNUSEDSIGNAL
    wire        data_start, data_rw;
    wire [23:0] data_addr;
    wire [15:0] data_wdata;
    wire [1:0]  data_size;
    wire [2:0]  data_fc;
    wire        data_lock;
    wire        core_reset;
    wire        core_halted;

    reg  [15:0] rdata;   // the word taken at the falling edge in S6-S7
    reg         done;    // clk cycle after that edge: it reaches the core
    reg         c_fetch; // the cycle is an instruction fetch
    reg         c_berr;  // cycle ended by BERR

    nx68_core #(
        .ENABLE_BCD(ENABLE_BCD),
        .FAST_MUL(FAST_MUL),
        .RF_FF(RF_FF),
        .IACK(IACK),
        .FETCH_BERR(FETCH_BERR),
        .FETCH_DEPTH(FETCH_DEPTH),
        .FETCH_MAXOUT(FETCH_MAXOUT)
    ) u_core (
        .clk(clk),
        .rst_n(!rst),
        .fetch_req(fetch_req),
        .fetch_addr(fetch_addr),
        .fetch_data(rdata),
        .fetch_ack(done && c_fetch),
        .fetch_err(c_berr),
        .fetch_fc(fetch_fc),
        .data_req(data_req),
        .data_start(data_start),
        .data_rw(data_rw),
        .data_addr(data_addr),
        .data_wdata(data_wdata),
        .data_size(data_size),
        .data_ack(done && !c_fetch && !c_berr),
        .data_rdata(rdata),
        .data_fc(data_fc),
        .data_lock(data_lock),
        .sr(sr),
        .ipl_n({IPL2n, IPL1n, IPL0n}),
        .berr_n(!(done && !c_fetch && c_berr)),
        .reset_out(core_reset),
        .halted(core_halted),
        .dbg_boundary(dbg_boundary),
        .dbg_next_pc(dbg_next_pc),
        .dbg_insn_start(dbg_insn_start),
        .dbg_insn_pc(dbg_insn_pc),
        .dbg_insn_op(dbg_insn_op),
        .dbg_halted(dbg_halted)
    );

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Requests waiting for the bus
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // A data request waits on the core's port (the core holds it until the
    // acknowledge); fetch requests are pulses and wait in a queue.
    reg         d_pend;        // a data request waits
    reg  [23:1] q0, q1, q2;    // fetch requests, oldest first
    reg         qs0, qs1, qs2; // and their S
    reg  [1:0]  qn;

    wire        d_want = d_pend || data_start;
    wire        f_want = (qn != 2'd0) || fetch_req;

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Bus cycle
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    localparam [2:0] B_IDLE = 3'd0, B_S0 = 3'd1, B_S2 = 3'd2, B_S4 = 3'd3, B_S6 = 3'd4,
                     B_RMW = 3'd5;  // AS held after TAS's read, waiting for its write

    reg  [2:0]  bs;                 // bus state, changes at rising edges
    reg         c_write;
    reg         c_lock;             // TAS's read: the cycle goes on with its write
    reg         rmw;                // AS held between that read and the write
    reg  [1:0]  c_ds;               // {UDS, LDS} of the cycle, 1 = asserted
    reg  [2:0]  fc;
    reg         dtack_s, berr_s;    // sampled low at the last falling edge
    reg         halt_s, vpa_s;      // HALTn, VPAn low at the last rising edge
    reg         br_s, bgack_s;      // BRn, BGACKn low at the last rising edge
    reg         rst_want;           // the RESET instruction asks for oRESETn
    reg  [6:0]  rst_cnt;            // 68000 clocks of oRESETn left
    reg         core_reset_d;
    reg  [3:0]  e_cnt;              // 68000 clocks into the E period, 0-9
    wire        e_end = !VMAn && e_cnt == 4'd9; // a 6800 cycle ends at E's falling edge

    assign {FC2, FC1, FC0} = fc;

    // The bus is the processor's unless it is halted, requested, granted or taken by another master
    wire bus_ours   = !halt_s && !br_s && !bgack_s && BGn;
    wire pace_hold; // PACE: ahead of a 68000
    wire can_start  = (bs == B_IDLE || bs == B_S6) && !rmw && !core_halted && (d_want || f_want) && bus_ours &&
                      !rst_want && rst_cnt == 7'd0 && !pace_hold;
    wire start      = enPhi1 && can_start;
    wire rmw_write  = enPhi1 && bs == B_RMW && d_want; // TAS's write goes on
    wire st_fetch   = start && !d_want;
    wire [1:0] d_ds = (data_size == 2'b00) ? (data_addr[0] ? 2'b01 : 2'b10) : 2'b11;

    // Fetch queue: with nothing waiting, a request goes straight out
    wire        f_pop  = st_fetch && qn != 2'd0;
    wire        f_push = fetch_req && !(st_fetch && qn == 2'd0);
    wire [1:0]  f_at   = qn - {1'b0, f_pop};

    always @(posedge clk) begin
        if (f_pop) begin
            {q0, qs0} <= {q1, qs1};
            {q1, qs1} <= {q2, qs2};
        end
        if (f_push) begin
            case (f_at)
                2'd0:    {q0, qs0} <= {fetch_addr[23:1], fetch_fc[2]};
                2'd1:    {q1, qs1} <= {fetch_addr[23:1], fetch_fc[2]};
                default: {q2, qs2} <= {fetch_addr[23:1], fetch_fc[2]};
            endcase
        end
    end

    always @(posedge clk) begin
        if (rst) begin
            bs      <= B_IDLE;
            ASn     <= 1'b1;
            UDSn    <= 1'b1;
            LDSn    <= 1'b1;
            eRWn    <= 1'b1;
            fc      <= 3'd0;
            eab     <= 23'd0;
            oEdb    <= 16'd0;
            c_fetch <= 1'b0;
            c_write <= 1'b0;
            c_lock  <= 1'b0;
            rmw     <= 1'b0;
            c_ds    <= 2'b00;
            c_berr  <= 1'b0;
            dtack_s <= 1'b0;
            berr_s  <= 1'b0;
            halt_s  <= 1'b0;
            vpa_s   <= 1'b0;
            br_s    <= 1'b0;
            bgack_s <= 1'b0;
            VMAn    <= 1'b1;
            BGn     <= 1'b1;
            done    <= 1'b0;
            d_pend  <= 1'b0;
            qn      <= 2'd0;
        end else begin
            done   <= enPhi2 && bs == B_S6;
            d_pend <= d_want && !start && !rmw_write;  // a start takes the data request first
            qn     <= qn + {1'b0, f_push} - {1'b0, f_pop};

            if (start) begin
                c_fetch <= !d_want;
                c_write <= d_want && !data_rw;
                c_lock  <= d_want && data_lock;
                c_ds    <= d_want ? d_ds : 2'b11;
                c_berr  <= 1'b0;
                fc      <= d_want ? data_fc : {(qn != 2'd0) ? qs0 : fetch_fc[2], 2'b10};
                eab     <= d_want ? data_addr[23:1] : (qn != 2'd0) ? q0 : fetch_addr[23:1];
                if (d_want) begin
                    oEdb <= data_wdata;
                end
            end

            if (enPhi1) begin
                halt_s  <= !HALTn;
                vpa_s   <= !VPAn;
                br_s    <= !BRn;
                bgack_s <= !BGACKn;
                if (!VMAn && e_cnt == 4'd0) begin // E has fallen
                    VMAn <= 1'b1;
                end
                // Arbitration: grant the bus once no cycle runs; take it back
                // when the other master has it (BGACK) or no longer wants it
                if (!BGn) begin
                    if (bgack_s || !br_s)
                        BGn <= 1'b1;
                end else if (br_s && !bgack_s && (bs == B_IDLE || bs == B_S6) && !rmw) begin
                    BGn <= 1'b0;
                end
                case (bs)
                    B_IDLE, B_S6: begin
                        eRWn <= 1'b1;
                        bs   <= rmw ? B_RMW : start ? B_S0 : B_IDLE;
                    end
                    B_RMW:
                        if (d_want) begin   // the write, same address and FC
                            rmw     <= 1'b0;
                            c_write <= 1'b1;
                            c_lock  <= 1'b0;
                            c_ds    <= d_ds;
                            c_berr  <= 1'b0;
                            eRWn    <= 1'b0;
                            oEdb    <= data_wdata;
                            bs      <= B_S2;
                        end
                    B_S0: begin
                        ASn <= 1'b0;
                        if (c_write)
                            eRWn <= 1'b0;
                        else
                            {UDSn, LDSn} <= ~c_ds;
                        bs <= B_S2;
                    end
                    B_S2: begin
                        if (c_write)
                            {UDSn, LDSn} <= ~c_ds;
                        bs <= B_S4;
                    end
                    B_S4:
                        if (dtack_s || berr_s || e_end) begin
                            c_berr <= berr_s;
                            bs     <= B_S6;
                        end
                    default:
                        bs <= B_IDLE;
                endcase
            end

            if (enPhi2) begin
                dtack_s <= !DTACKn;
                berr_s  <= !BERRn;
                // VPA: a 6800 cycle. VMA two clocks before E rises; the cycle
                // then ends so that its data is taken as E falls (e_end)
                if (VMAn && vpa_s && (bs == B_S2 || bs == B_S4) && e_cnt == 4'd3)
                    VMAn <= 1'b0;
                if (bs == B_S6) begin
                    // an acknowledge ended by VPA reads the autovector
                    rdata <= (fc == 3'b111 && !VMAn) ? {8'h00, 5'd3, eab[3:1]} : iEdb;
                    UDSn  <= 1'b1;
                    LDSn  <= 1'b1;
                    // TAS's read: AS stays low for the write (not after a bus error)
                    if (c_lock && !c_write && !c_berr)
                        rmw <= 1'b1;
                    else
                        ASn <= 1'b1;
                end
            end
        end
    end

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // RESET instruction: oRESETn low for 124 68000 clocks once the bus is idle
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    always @(posedge clk) begin
        if (rst) begin
            oRESETn      <= 1'b1;
            rst_want     <= 1'b0;
            rst_cnt      <= 7'd0;
            core_reset_d <= 1'b0;
        end else begin
            core_reset_d <= core_reset;
            if (core_reset && !core_reset_d)
                rst_want <= 1'b1;
            if (enPhi1) begin
                if (rst_want && bs == B_IDLE) begin
                    rst_want <= 1'b0;
                    rst_cnt  <= 7'd124;
                    oRESETn  <= 1'b0;
                end else if (rst_cnt != 7'd0) begin
                    rst_cnt <= rst_cnt - 7'd1;
                    if (rst_cnt == 7'd1) begin
                        oRESETn <= 1'b1;
                    end
                end
            end
        end
    end

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // E: a tenth of the 68000 clock, low for 6 and high for 4 clocks
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    assign E_PosClkEn = enPhi2 && e_cnt == 4'd5;
    assign E_NegClkEn = enPhi2 && e_cnt == 4'd9;

    always @(posedge clk) begin
        if (pwrUp) begin
            E     <= 1'b0;
            e_cnt <= 4'd0;
        end else if (enPhi2) begin
            if (E_PosClkEn) E <= 1'b1;
            if (E_NegClkEn) E <= 1'b0;
            e_cnt <= (e_cnt == 4'd9) ? 4'd0 : e_cnt + 4'd1;
        end
    end

    assign oHALTEDn = !core_halted;

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Approximate 68000 speed (PACE = 1): no bus cycle begins while the core
    // is ahead of the 68000 clocks of the work it finished
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    generate
        if (PACE != 0) begin : g_pace
            // verilator lint_off UNUSEDSIGNAL
            wire [7:0] cost; // for testbenches
            // verilator lint_on UNUSEDSIGNAL
            nx68_pace u_pace (
                .clk(clk),
                .rst(rst),
                .insn_start(dbg_insn_start),
                .insn_op(dbg_insn_op),
                .insn_pc(dbg_insn_pc[23:0]),
                .s(sr[13]),
                .boundary(dbg_boundary),
                .next_pc(dbg_next_pc[23:0]),
                .data_start(data_start),
                .iack(data_fc == 3'b111),
                .berr(done && !c_fetch && c_berr),
                .stopped(dbg_halted),
                .tick(enPhi1),
                .wait_st(bs == B_S4 && !(dtack_s || berr_s || e_end)),
                // from registers only (a request of this cycle counts from the
                // next): data_start and fetch_req come late in the core's cycle
                .bus_away(!bus_ours && (d_pend || qn != 2'd0) && (bs == B_IDLE || bs == B_S6)),
                .cost(cost),
                .hold(pace_hold)
            );
        end else begin : g_nopace
            assign pace_hold = 1'b0;
        end
    endgenerate

endmodule
