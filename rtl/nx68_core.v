/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: CERN-OHL-W-2.0 OR GPL-2.0-or-later
 *
 * File: nx68_core.v
 * Description: Bus independent processor core: fetch queue -> decode stage ->
 *              execute stage, register file.
 */

module nx68_core #(
    parameter ENABLE_BCD   = 1, // 1: BCD instructions active 0: BCD instructions illegal
    parameter FAST_MUL     = 1, // MULU/MULS: 1: one DSP block, 4 cycles; 0: no DSP, 11 cycles
    parameter RF_FF        = 0, // 0: D0-D7/A0-A6 in distributed RAM 1: in flip-flops with reset
    parameter IACK         = 0, // 1: interrupt vector read in an IACK cycle 0: autovector
    parameter FETCH_BERR   = 0, // 1: fetch_err is a bus error if the word is executed 0: ignored
    parameter FETCH_DEPTH  = 4, // fetch queue size in words (2-4)
    parameter FETCH_MAXOUT = 2  // fetch requests in flight (1-2, one more right after a redirect)
) (
    input         clk,
    input         rst_n,

    // Instruction fetch port: pipelined requests, answered in order
    output        fetch_req,
    output [23:0] fetch_addr,
    input  [15:0] fetch_data,
    input         fetch_ack,
    input         fetch_err,   // with fetch_ack: bus error (used only if FETCH_BERR = 1)
    output [2:0]  fetch_fc,    // 68000 function code, for bus wrappers

    // Data port
    output        data_req,
    output        data_start,  // a transaction starts this cycle, for bus wrappers
    output        data_rw,     // 1: read, 0: write
    output [23:0] data_addr,
    output [15:0] data_wdata,
    output [1:0]  data_size,   // transfer size
    input         data_ack,
    input  [15:0] data_rdata,
    output [2:0]  data_fc,     // 68000 function code, for bus wrappers
    output        data_lock,   // TAS read or write (one indivisible access), for bus wrappers

    // Status register
    output [15:0] sr,

    // Interrupts, bus error, reset
    input  [2:0]  ipl_n,       // interrupt level, active low (synchronized inside)
    input         berr_n,      // bus error of a data port transaction, active low
    output        reset_out,   // RESET instruction is running
    output        halted,      // stopped by a double bus fault, until reset

    // Debug interface
    //
    //   dbg_boundary:    one-cycle pulse when an instruction (with any exception
    //                    it raised itself) or an exception/interrupt sequence
    //                    ends. Sample architectural state here; a pending trace
    //                    or interrupt is taken after it. It may come in the same
    //                    cycle as the next dbg_insn_start.
    //   dbg_next_pc:     address of the next instruction; valid at a boundary
    //                    and while dbg_halted.
    //   dbg_insn_start:  one-cycle pulse when an instruction starts.
    //   dbg_insn_pc:     its address; held until the next start.
    //   dbg_insn_op:     its opcode word; held until the next start.
    //   dbg_halted:      STOP state: waiting for an interrupt (a double bus
    //                    fault is reported by halted, not here).
    output        dbg_boundary,
    output [31:0] dbg_next_pc,
    output        dbg_insn_start,
    output [31:0] dbg_insn_pc,
    output [15:0] dbg_insn_op,
    output        dbg_halted
);

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Fetch queue
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    wire        redirect;
    wire [31:0] redirect_pc;
    wire [15:0] q_word;
    wire        q_valid, q_take, q_err;

    nx68_fetch #(.DEPTH(FETCH_DEPTH), .MAXOUT(FETCH_MAXOUT)) u_fetch (
        .clk(clk),
        .rst_n(rst_n),
        .redirect(redirect),
        .redirect_pc(redirect_pc),
        .stop(halted),
        .word(q_word),
        .word_err(q_err),
        .valid(q_valid),
        .take(q_take),
        .fetch_req(fetch_req),
        .fetch_addr(fetch_addr),
        .fetch_data(fetch_data),
        .fetch_ack(fetch_ack),
        .fetch_err((FETCH_BERR != 0) && fetch_err)
    );

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Decode stage
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    (* max_fanout = 64 *) wire e_take;
    wire        pk_valid;
    wire [15:0] pk_op;
    wire [31:0] pk_pc, pk_npc, pk_target, pk_pcx;
    wire [63:0] pk_ext;
    wire [4:0]  pk_cls, pk_alu;
    wire [1:0]  pk_size, pk_ssz, pk_sk, pk_dk, pk_fu, pk_src_ext, pk_dst_ext;
    wire [5:0]  pk_sea, pk_dea;
    wire        pk_rmw, pk_wb, pk_sext, pk_priv, pk_dir, pk_ferr;
    wire [23:0] pk_fa;
    wire [2:0]  pk_ccr;
    wire [7:0]  pk_q;
    wire [3:0]  pk_cond;

    nx68_decode #(.ENABLE_BCD(ENABLE_BCD)) u_decode (
        .clk(clk),
        .rst_n(rst_n),
        .word(q_word),
        .word_err(q_err),
        .valid(q_valid),
        .take(q_take),
        .flush(redirect),
        .flush_pc(redirect_pc),
        .e_take(e_take),
        .pk_valid(pk_valid),
        .pk_op(pk_op),
        .pk_pc(pk_pc),
        .pk_npc(pk_npc),
        .pk_target(pk_target),
        .pk_pcx(pk_pcx),
        .pk_ext(pk_ext),
        .pk_cls(pk_cls),
        .pk_alu(pk_alu),
        .pk_size(pk_size),
        .pk_ssz(pk_ssz),
        .pk_sk(pk_sk),
        .pk_sea(pk_sea),
        .pk_dk(pk_dk),
        .pk_dea(pk_dea),
        .pk_fu(pk_fu),
        .pk_rmw(pk_rmw),
        .pk_wb(pk_wb),
        .pk_sext(pk_sext),
        .pk_ccr(pk_ccr),
        .pk_priv(pk_priv),
        .pk_dir(pk_dir),
        .pk_q(pk_q),
        .pk_cond(pk_cond),
        .pk_src_ext(pk_src_ext),
        .pk_dst_ext(pk_dst_ext),
        .pk_ferr(pk_ferr),
        .pk_fa(pk_fa)
    );

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Register file
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    wire [4:0]  rf_ra_a, rf_ra_b, rf_wa;
    wire [31:0] rf_rd_a, rf_rd_b, rf_wd, rf_pc_in, rf_pc_out, rf_ssp, rf_usp;
    wire [3:0]  rf_wbe;
    wire        rf_we, rf_pc_we, rf_sr_we, rf_s_flag;
    wire [15:0] rf_sr_in, rf_sr;

    nx68_regfile #(.RF_FF(RF_FF)) u_regfile (
        .clk(clk),
        .rst_n(rst_n),
        .rd_addr_a(rf_ra_a),
        .rd_data_a(rf_rd_a),
        .rd_addr_b(rf_ra_b),
        .rd_data_b(rf_rd_b),
        .wr_addr(rf_wa),
        .wr_data(rf_wd),
        .wr_byte_en(rf_wbe),
        .wr_en(rf_we),
        .pc_in(rf_pc_in),
        .pc_wr_en(rf_pc_we),
        .pc_out(rf_pc_out),
        .sr_in(rf_sr_in),
        .sr_wr_en(rf_sr_we),
        .sr_out(rf_sr),
        .s_flag(rf_s_flag),
        .ssp_out(rf_ssp),
        .usp_out(rf_usp)
    );

    assign sr = rf_sr;

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Execute stage
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    wire   fetch_s; // S bit for fetch_fc
    assign fetch_fc = {fetch_s, 2'b10}; // 6: supervisor program, 2: user program

    nx68_exec #(.ENABLE_BCD(ENABLE_BCD), .FAST_MUL(FAST_MUL), .IACK(IACK)) u_exec (
        .clk(clk),
        .rst_n(rst_n),
        .pk_valid(pk_valid),
        .pk_op(pk_op),
        .pk_pc(pk_pc),
        .pk_npc(pk_npc),
        .pk_target(pk_target),
        .pk_pcx(pk_pcx),
        .pk_ext(pk_ext),
        .pk_cls(pk_cls),
        .pk_alu(pk_alu),
        .pk_size(pk_size),
        .pk_ssz(pk_ssz),
        .pk_sk(pk_sk),
        .pk_sea(pk_sea),
        .pk_dk(pk_dk),
        .pk_dea(pk_dea),
        .pk_fu(pk_fu),
        .pk_rmw(pk_rmw),
        .pk_wb(pk_wb),
        .pk_sext(pk_sext),
        .pk_ccr(pk_ccr),
        .pk_priv(pk_priv),
        .pk_dir(pk_dir),
        .pk_q(pk_q),
        .pk_cond(pk_cond),
        .pk_src_ext(pk_src_ext),
        .pk_dst_ext(pk_dst_ext),
        .pk_ferr(pk_ferr),
        .pk_fa(pk_fa),
        .e_take(e_take),
        .redirect(redirect),
        .redirect_pc(redirect_pc),
        .ra_a(rf_ra_a),
        .ra_b(rf_ra_b),
        .rd_a(rf_rd_a),
        .rd_b(rf_rd_b),
        .wa(rf_wa),
        .wd(rf_wd),
        .wbe(rf_wbe),
        .we(rf_we),
        .pc_in(rf_pc_in),
        .pc_we(rf_pc_we),
        .sr_in(rf_sr_in),
        .sr_we(rf_sr_we),
        .sr(rf_sr),
        .pc(rf_pc_out),
        .s_flag(rf_s_flag),
        .ssp(rf_ssp),
        .cur_sp(rf_s_flag ? rf_ssp : rf_usp),
        .data_req(data_req),
        .data_start(data_start),
        .data_rw(data_rw),
        .data_addr(data_addr),
        .data_wdata(data_wdata),
        .data_size(data_size),
        .data_ack(data_ack),
        .data_rdata(data_rdata),
        .data_fc(data_fc),
        .data_lock(data_lock),
        .halted(halted),
        .fetch_s(fetch_s),
        .ipl_n(ipl_n),
        .berr_n(berr_n),
        .reset_out(reset_out),
        .dbg_boundary(dbg_boundary),
        .dbg_insn_start(dbg_insn_start),
        .dbg_insn_pc(dbg_insn_pc),
        .dbg_insn_op(dbg_insn_op),
        .dbg_halted(dbg_halted)
    );

    assign dbg_next_pc = rf_pc_out;

endmodule
