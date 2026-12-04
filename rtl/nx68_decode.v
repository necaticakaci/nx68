/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: CERN-OHL-W-2.0 OR GPL-2.0-or-later
 *
 * File: nx68_decode.v
 * Description: Decode stage. Takes one instruction word per cycle from the
 *              fetch queue: the opcode is decoded (nx68_idec), then its
 *              extension words are collected. A complete instruction is held
 *              in the packet register until the execute stage takes it.
 *              Reads no register and changes no architectural state.
 *              A word whose fetch ended in a bus error ends the packet at
 *              once, marked (pk_ferr) with the word's address (pk_fa).
 */

module nx68_decode #(
    parameter ENABLE_BCD = 1
) (
    input             clk,
    input             rst_n,

    // Fetch queue
    input      [15:0] word,
    input             word_err,
    input             valid,
    output            take,

    // Execute stage
    input             flush,       // redirect: drop everything, restart at flush_pc
    input      [31:0] flush_pc,
    input             e_take,      // execute stage takes the packet this cycle
    output reg        pk_valid,

    // Packet
    output reg [15:0] pk_op,
    output reg [31:0] pk_pc,       // address of the opcode
    output reg [31:0] pk_npc,      // address of the next instruction
    output reg [31:0] pk_target,   // branch target (Bcc, BSR, DBcc)
    output reg [31:0] pk_pcx,      // address of the PC-relative EA's extension word
    output reg [63:0] pk_ext,      // extension words, ext0 in [63:48]
    output reg [4:0]  pk_cls,
    output reg [4:0]  pk_alu,
    output reg [1:0]  pk_size,
    output reg [1:0]  pk_ssz,
    output reg [1:0]  pk_sk,
    output reg [5:0]  pk_sea,
    output reg [1:0]  pk_dk,
    output reg [5:0]  pk_dea,
    output reg [1:0]  pk_fu,
    output reg        pk_rmw,
    output reg        pk_wb,
    output reg        pk_sext,
    output reg [2:0]  pk_ccr,
    output reg        pk_priv,
    output reg        pk_dir,
    output reg [7:0]  pk_q,
    output reg [3:0]  pk_cond,
    output reg [1:0]  pk_src_ext,
    output reg [1:0]  pk_dst_ext,
    output reg        pk_ferr,     // a word of the instruction: bus error on its fetch
    output reg [23:0] pk_fa        // at this address
);

    `include "nx68_consts.vh"

    wire [4:0] d_cls, d_alu;
    wire [1:0] d_size, d_ssz, d_sk, d_dk, d_fu, d_src_ext, d_dst_ext;
    wire [5:0] d_sea, d_dea;
    wire       d_rmw, d_wb, d_sext, d_priv, d_dir;
    wire [2:0] d_ccr, d_ext_n;
    wire [7:0] d_q;
    wire [3:0] d_cond;

    nx68_idec #(.ENABLE_BCD(ENABLE_BCD)) u_idec (
        .op(word),
        .cls(d_cls),
        .alu_op(d_alu),
        .size(d_size),
        .ssz(d_ssz),
        .sk(d_sk),
        .sea(d_sea),
        .dk(d_dk),
        .dea(d_dea),
        .fu(d_fu),
        .rmw(d_rmw),
        .wb(d_wb),
        .sext_src(d_sext),
        .ccr_mode(d_ccr),
        .priv(d_priv),
        .dir(d_dir),
        .q(d_q),
        .cond(d_cond),
        .ext_n(d_ext_n),
        .src_ext(d_src_ext),
        .dst_ext(d_dst_ext)
    );

    reg [31:0] addr;    // address of word
    reg [2:0]  left;    // extension words still to collect (0: next word is an opcode)
    reg [1:0]  idx;     // index of the next extension word
    reg [1:0]  pcx_idx; // extension word of the PC-relative operand

    // PC-relative operands are sources, except BTST's destination
    wire d_dst_pc = (d_dk == DK_EA) && (d_dea[5:3] == 3'd7) && (d_dea[2:1] == 2'b01);

    // An opcode may be accepted when the packet register is (or becomes) free
    wire   pk_free  = !pk_valid || e_take;
    wire   want_op  = (left == 3'd0);
    assign take     = !flush && valid && (want_op ? pk_free : 1'b1);

    wire [31:0] addr_n  = addr + 32'd2;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            addr       <= 32'd0;
            left       <= 3'd0;
            idx        <= 2'd0;
            pcx_idx    <= 2'd0;
            pk_valid   <= 1'b0;
            pk_op      <= 16'h4E71;
            pk_pc      <= 32'd0;
            pk_npc     <= 32'd0;
            pk_target  <= 32'd0;
            pk_pcx     <= 32'd0;
            pk_ext     <= 64'd0;
            pk_cls     <= C_NOP;
            pk_alu     <= 5'd0;
            pk_size    <= 2'd0;
            pk_ssz     <= 2'd0;
            pk_sk      <= 2'd0;
            pk_sea     <= 6'd0;
            pk_dk      <= 2'd0;
            pk_dea     <= 6'd0;
            pk_fu      <= 2'd0;
            pk_rmw     <= 1'b0;
            pk_wb      <= 1'b0;
            pk_sext    <= 1'b0;
            pk_ccr     <= 3'd0;
            pk_priv    <= 1'b0;
            pk_dir     <= 1'b0;
            pk_q       <= 8'd0;
            pk_cond    <= 4'd0;
            pk_src_ext <= 2'd0;
            pk_dst_ext <= 2'd0;
            pk_ferr    <= 1'b0;
            pk_fa      <= 24'd0;
        end else if (flush) begin
            addr     <= flush_pc;
            left     <= 3'd0;
            pk_valid <= 1'b0;
        end else begin
            if (e_take) pk_valid <= 1'b0;

            if (take) begin
                addr <= addr_n;
                if (want_op) begin
                    pk_op     <= word;   pk_pc      <= addr;      pk_npc     <= addr_n;
                    pk_cls    <= d_cls;  pk_alu     <= d_alu;     pk_size    <= d_size;    pk_ssz  <= d_ssz;
                    pk_sk     <= d_sk;   pk_sea     <= d_sea;     pk_dk      <= d_dk;      pk_dea  <= d_dea;
                    pk_fu     <= d_fu;   pk_rmw     <= d_rmw;     pk_wb      <= d_wb;      pk_sext <= d_sext;
                    pk_ccr    <= d_ccr;  pk_priv    <= d_priv;    pk_dir     <= d_dir;     pk_q    <= d_q;
                    pk_cond   <= d_cond; pk_src_ext <= d_src_ext; pk_dst_ext <= d_dst_ext;
                    pk_pcx    <= addr_n;
                    pk_target <= addr_n + {{24{word[7]}}, word[7:0]}; // 8-bit displacement
                    left      <= word_err ? 3'd0 : d_ext_n;
                    idx       <= 2'd0;
                    pcx_idx   <= d_dst_pc ? d_dst_ext : d_src_ext;
                    pk_ferr   <= word_err;
                    pk_fa     <= addr[23:0];
                    if (d_ext_n == 3'd0 || word_err) pk_valid <= 1'b1;
                end else begin
                    case (idx)
                        2'd0:    pk_ext[63:48] <= word;
                        2'd1:    pk_ext[47:32] <= word;
                        2'd2:    pk_ext[31:16] <= word;
                        default: pk_ext[15:0]  <= word;
                    endcase
                    if (idx == pcx_idx) pk_pcx <= addr;
                    // 16-bit displacement of Bcc/BSR/DBcc
                    if (idx == 2'd0) pk_target <= addr + {{16{word[15]}}, word};

                    pk_npc <= addr_n;
                    idx    <= idx + 2'd1;
                    left   <= word_err ? 3'd0 : left - 3'd1;
                    if (word_err) begin
                        pk_ferr <= 1'b1;
                        pk_fa   <= addr[23:0];
                    end
                    if (left == 3'd1 || word_err) pk_valid <= 1'b1;
                end
            end
        end
    end

endmodule
