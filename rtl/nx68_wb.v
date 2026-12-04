/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: CERN-OHL-W-2.0 OR GPL-2.0-or-later
 *
 * File: nx68_wb.v
 * Description: nx68_core with Wishbone master interfaces: an instruction bus
 *              (ibus, reads only) and a data bus (dbus), B4 pipelined or, with
 *              CLASSIC = 1, classic (B3) cycles.
 *
 * Both buses are 16 bits wide with byte granularity: adr[23:1] addresses a
 * word and sel[1] selects its even byte, dat[15:8] (big-endian). Every
 * access is a single transfer; there are no burst tags. Slaves answer (ack
 * or err) no earlier than the cycle in which they see the request.
 *
 * ibus: the core issues fetch requests without waiting (one per cycle, up to
 * three outstanding after a redirect) and cannot be held, so requests the
 * bus has not taken wait in a queue of three. Pipelined: with the queue
 * empty a request goes out in the cycle the core makes it, and acknowledges
 * return in order. Classic: the oldest request is on the bus, from the queue,
 * until it is answered. The core has no bus error on fetches: ibus_err
 * completes the fetch like an acknowledge and sets ibus_fault until reset.
 *
 * dbus: one transfer at a time; data_start marks the cycle the core starts
 * one. The core holds address, data and direction until the acknowledge, and
 * may start the next transfer in the acknowledge cycle (the low word of a
 * long access does). Pipelined: stb is high in the start cycle and again
 * while stall is high, with the request straight from the core; a pipelined
 * slave answers in a later cycle than the one it takes the request in.
 * Classic: the request is registered in the start cycle and on the bus from
 * the next cycle until it is answered, so a slave may answer in the cycle it
 * sees it. dbus_err ends the access with a bus error.
 *
 * With CLASSIC = 1 every bus output comes from a register and ibus_stall /
 * dbus_stall are not used. A slave that answers in the cycle it sees the
 * request gives the native ports' cycle counts; one that answers a cycle
 * later adds a cycle to every transfer.
 *
 * rst is Wishbone's synchronous, active-high reset. There is no LOCK: with
 * other bus masters, TAS is not indivisible.
 */

module nx68_wb #(
    parameter ENABLE_BCD = 1,
    parameter FAST_MUL   = 1,
    parameter RF_FF      = 0,
    parameter CLASSIC    = 0  // 1: classic (B3) cycles instead of B4 pipelined
) (
    input                clk,
    input                rst,

    // Instruction bus: Wishbone master, reads only
    output               ibus_cyc,
    output               ibus_stb,
    output [23:1]        ibus_adr,
    output [1:0]         ibus_sel,
    input  [15:0]        ibus_dat_r,
    input                ibus_ack,
    input                ibus_err,
    // verilator lint_off UNUSEDSIGNAL
    input                ibus_stall,  // pipelined only
    // verilator lint_on UNUSEDSIGNAL
    output reg           ibus_fault,  // an ibus_err was seen (set until reset)

    // Data bus: Wishbone master
    output               dbus_cyc,
    output               dbus_stb,
    output               dbus_we,
    output [23:1]        dbus_adr,
    output [1:0]         dbus_sel,
    output [15:0]        dbus_dat_w,
    input  [15:0]        dbus_dat_r,
    input                dbus_ack,
    input                dbus_err,
    // verilator lint_off UNUSEDSIGNAL
    input                dbus_stall,  // pipelined only
    // verilator lint_on UNUSEDSIGNAL

    // As on nx68_core
    input  [2:0]         ipl_n,
    output               reset_out,
    output               halted,      // stopped by a double bus fault, until reset
    output [15:0]        sr,
    output               dbg_boundary,
    output [31:0]        dbg_next_pc,
    output               dbg_insn_start,
    output [31:0]        dbg_insn_pc,
    output [15:0]        dbg_insn_op,
    output               dbg_halted
);

    // CLASSIC as one bit, for the conditions below (a parameter given as
    // -GCLASSIC=1 is 32 bits wide, and some Verilator versions warn of
    // WIDTHTRUNC where it is used as a condition)
    localparam CL = (CLASSIC != 0);

    wire        fetch_req;
    // verilator lint_off UNUSEDSIGNAL
    wire [23:0] fetch_addr;        // even: bit 0 is not used
    wire        data_req;          // data_start marks the transfers instead
    wire [2:0]  fetch_fc, data_fc; // no function codes on these buses
    wire        data_lock;         // no LOCK either
    // verilator lint_on UNUSEDSIGNAL
    wire        data_start, data_rw;
    wire [23:0] data_addr;
    wire [15:0] data_wdata;
    wire [1:0]  data_size;

    nx68_core #(
        .ENABLE_BCD(ENABLE_BCD),
        .FAST_MUL(FAST_MUL),
        .RF_FF(RF_FF)
    ) u_core (
        .clk(clk),
        .rst_n(!rst),
        .fetch_req(fetch_req),
        .fetch_addr(fetch_addr),
        .fetch_data(ibus_dat_r),
        .fetch_ack(ibus_ack || ibus_err),
        .fetch_err(1'b0),
        .fetch_fc(fetch_fc),
        .data_req(data_req),
        .data_start(data_start),
        .data_rw(data_rw),
        .data_addr(data_addr),
        .data_wdata(data_wdata),
        .data_size(data_size),
        .data_ack(dbus_ack),
        .data_rdata(dbus_dat_r),
        .data_fc(data_fc),
        .data_lock(data_lock),
        .sr(sr),
        .ipl_n(ipl_n),
        .berr_n(!dbus_err),
        .reset_out(reset_out),
        .halted(halted),
        .dbg_boundary(dbg_boundary),
        .dbg_next_pc(dbg_next_pc),
        .dbg_insn_start(dbg_insn_start),
        .dbg_insn_pc(dbg_insn_pc),
        .dbg_insn_op(dbg_insn_op),
        .dbg_halted(dbg_halted)
    );

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Instruction bus
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    reg  [23:1] q0, q1, q2; // requests not yet taken, oldest first
    reg  [1:0]  qn;         // entries in the queue
    reg  [1:0]  i_outs;     // taken, not yet answered (pipelined)
    wire        q_empty = (qn == 2'd0);
    wire        i_done  = ibus_ack || ibus_err;
    wire        i_taken = !CL && ibus_stb && !ibus_stall;
    // Pipelined: the head leaves the queue when the bus takes it, and a
    // request goes straight out when nothing waits. Classic: every request
    // goes through the queue, and the head leaves it when it is answered.
    wire        i_pop   = !q_empty && (CL ? i_done : i_taken);
    wire        i_push  = fetch_req && (CL || !(q_empty && i_taken));
    wire [1:0]  i_at    = qn - {1'b0, i_pop}; // where a pushed request goes

    assign ibus_stb = !q_empty || (!CL && fetch_req);
    assign ibus_adr = (CL || !q_empty) ? q0 : fetch_addr[23:1];
    assign ibus_sel = 2'b11;
    assign ibus_cyc = ibus_stb || (i_outs != 2'd0);

    // Pop and push are independent: in the same cycle the queue moves up and
    // the new request lands behind what is left (i_at)
    always @(posedge clk) begin
        if (i_pop) begin
            q0 <= q1;
            q1 <= q2;
        end

        if (i_push) begin
            case (i_at)
                2'd0:    q0 <= fetch_addr[23:1];
                2'd1:    q1 <= fetch_addr[23:1];
                default: q2 <= fetch_addr[23:1];
            endcase
        end
    end

    always @(posedge clk) begin
        if (rst) begin
            qn         <= 2'd0;
            i_outs     <= 2'd0;
            ibus_fault <= 1'b0;
        end else begin
            qn         <= qn + {1'b0, i_push} - {1'b0, i_pop};
            if (!CL) begin
                i_outs <= i_outs + {1'b0, i_taken} - {1'b0, i_done};
            end
            ibus_fault <= ibus_fault || ibus_err;
        end
    end

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Data bus
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    wire        d_done  = dbus_ack || dbus_err;
    wire [1:0]  d_sel   = (data_size == 2'b00) ? (data_addr[0] ? 2'b01 : 2'b10) : 2'b11;

    // Pipelined: the request straight from the core
    reg  d_pend; // stb was not taken: repeat it
    reg  d_wait; // taken, not yet answered
    wire p_stb   = data_start || d_pend;
    wire d_taken = p_stb && !dbus_stall;

    // Classic: the request registered in the start cycle, on the bus until
    // it is answered; a start in the answer cycle puts the next one there
    reg         c_stb, c_we;
    reg  [23:1] c_adr;
    reg  [1:0]  c_sel;
    reg  [15:0] c_dat;

    assign dbus_stb   = CL ? c_stb : p_stb;
    assign dbus_cyc   = CL ? c_stb : (p_stb || d_wait);
    assign dbus_we    = CL ? c_we  : !data_rw;
    assign dbus_adr   = CL ? c_adr : data_addr[23:1];
    assign dbus_sel   = CL ? c_sel : d_sel;
    assign dbus_dat_w = CL ? c_dat : data_wdata;

    always @(posedge clk) begin
        if (rst) begin
            d_pend <= 1'b0;
            d_wait <= 1'b0;
            c_stb  <= 1'b0;
        end else if (CL) begin
            c_stb  <= data_start || (c_stb && !d_done);
        end else begin
            d_pend <= p_stb && dbus_stall;
            d_wait <= d_taken || (d_wait && !d_done);
        end
    end

    always @(posedge clk) begin
        if (CL && data_start) begin
            c_we  <= !data_rw;
            c_adr <= data_addr[23:1];
            c_sel <= d_sel;
            c_dat <= data_wdata;
        end
    end

endmodule
