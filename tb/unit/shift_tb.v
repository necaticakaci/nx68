/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * File: shift_tb.v
 * Description: Exhaustive-by-sampling check of nx68_shift against an iterated
 *              1-bit shift (the 1-bit step of an earlier ALU, kept here as
 *              the model): every operation, size, X input and count 0..63,
 *              on random and corner-case operands.
 */

`timescale 1ns/1ps
module shift_tb;

    `include "nx68_consts.vh"

    reg  [4:0]  op;  reg [1:0] size; reg [5:0] cnt; reg [31:0] val; reg x;
    wire [31:0] res; wire [4:0] ccr;
    nx68_shift dut (.op(op), .size(size), .cnt(cnt), .val(val), .x_in(x), .res(res), .ccr(ccr));

    // Reference: one 1-bit step of op on a_b with X = a_ccr_in[4]. Only X, V
    // and C of a step are used; N and Z are taken from the final value.
    reg  [31:0] a_b; reg [4:0] a_ccr_in; reg [31:0] a_res; reg [4:0] a_ccr;
    reg  [31:0] s_raw; reg s_msb, s_in;
    always @(*) begin
        s_msb = (size == 0) ? a_b[7] : (size == 1) ? a_b[15] : a_b[31];
        a_ccr = 5'd0;
        if (op == ALU_OP_ASL || op == ALU_OP_LSL || op == ALU_OP_ROL || op == ALU_OP_ROXL) begin
            s_in  = (op == ALU_OP_ROL) ? s_msb : (op == ALU_OP_ROXL) ? a_ccr_in[4] : 1'b0;
            s_raw = {a_b[30:0], s_in};
            a_ccr[1] = (op == ALU_OP_ASL) &&
                       ((size == 0) ? (a_b[7] != a_b[6]) : (size == 1) ? (a_b[15] != a_b[14]) :
                                                                         (a_b[31] != a_b[30]));
            a_ccr[0] = s_msb;
            a_ccr[4] = (op == ALU_OP_ROL) ? a_ccr_in[4] : s_msb;
        end else begin
            s_in  = (op == ALU_OP_ASR) ? s_msb : (op == ALU_OP_ROR) ? a_b[0] :
                    (op == ALU_OP_ROXR) ? a_ccr_in[4] : 1'b0;
            s_raw = (size == 0) ? {24'd0, s_in, a_b[7:1]} :
                    (size == 1) ? {16'd0, s_in, a_b[15:1]} : {s_in, a_b[31:1]};
            a_ccr[0] = a_b[0];
            a_ccr[4] = (op == ALU_OP_ROR) ? a_ccr_in[4] : a_b[0];
        end
        a_res = (size == 0) ? {a_b[31:8], s_raw[7:0]} :
                (size == 1) ? {a_b[31:16], s_raw[15:0]} : s_raw;
    end

    reg [31:0] mask, ev; reg [4:0] eccr; reg vacc;
    integer i, k, errs, n, trial;
    reg [4:0] ops [0:7];
    initial begin
        ops[0] = ALU_OP_ASL; ops[1] = ALU_OP_ASR; ops[2] = ALU_OP_LSL; ops[3] = ALU_OP_LSR;
        ops[4] = ALU_OP_ROL; ops[5] = ALU_OP_ROR; ops[6] = ALU_OP_ROXL; ops[7] = ALU_OP_ROXR;
        errs = 0; n = 0;
        for (trial = 0; trial < 400; trial = trial + 1) begin
            case (trial % 8)
                0: val = 32'd0;          1: val = 32'hFFFFFFFF;  2: val = 32'h80000000;
                3: val = 32'h00008000;   4: val = 32'h00000080;  default: val = $random;
            endcase
            for (i = 0; i < 8; i = i + 1)
            for (size = 0; size < 3; size = size + 1)
            for (k = 0; k < 64; k = k + 1) begin
                op = ops[i]; cnt = k; x = $random;
                mask = (size == 0) ? 32'hFF : (size == 1) ? 32'hFFFF : 32'hFFFFFFFF;
                // reference: k one-bit steps
                ev = val; eccr = {x, 4'b0000}; vacc = 1'b0;
                a_ccr_in = eccr;
                repeat (k) begin
                    a_b = ev; a_ccr_in = eccr; #1;
                    ev = a_res; eccr = a_ccr; vacc = vacc | a_ccr[1];
                end
                if (k == 0) begin
                    // count 0: C cleared (ROX: C = X), X and V unchanged/zero
                    eccr[0] = (op == ALU_OP_ROXL || op == ALU_OP_ROXR) ? x : 1'b0;
                    eccr[4] = x;
                end
                eccr[1] = (op == ALU_OP_ASL) ? vacc : 1'b0;
                eccr[3] = (size == 0) ? ev[7] : (size == 1) ? ev[15] : ev[31];
                eccr[2] = ((ev & mask) == 0);
                #1;
                n = n + 1;
                if ((res & mask) !== (ev & mask) || ccr !== eccr) begin // bits above the size are undefined
                    errs = errs + 1;
                    if (errs <= 10)
                        $display("MISMATCH op=%0d size=%0d cnt=%0d val=%h x=%b: res=%h ccr=%b, expected %h %b",
                                 op, size, cnt, val, x, res, ccr, ev & mask, eccr);
                end
            end
        end
        $display("shift check: %0d cases, %0d mismatches", n, errs);
        $finish;
    end
endmodule
