/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: CERN-OHL-W-2.0 OR GPL-2.0-or-later
 *
 * File: nx68_mul.v
 * Description: 16x16 multiplier for MULU and MULS, in one of two
 *              forms selected by FAST_MUL parameter.
 *
 * FAST_MUL = 0: shift-and-add, two multiplier bits per cycle (8 cycles), from
 * the least significant bit. acc holds the partial product in its high half
 * and the multiplier bits still to use in its low half; each bit adds the
 * multiplicand when set and shifts the 17-bit sum right into acc. For MULS
 * the partial product is sign-extended and the last bit (the multiplier's
 * sign bit, weight -2^15) subtracts instead of adding. The product is left in
 * acc.
 *
 * FAST_MUL = 1: one 17x17 signed multiplication of the sign- or
 * zero-extended operands, with registered operands and a registered product
 * (2 cycles). Synthesis maps it to one DSP block with its input and pipeline
 * registers; those data registers have no reset, because DSP registers only
 * reset synchronously.
 */

module nx68_mul #(
    parameter FAST_MUL = 1
) (
    input             clk,
    input             rst_n,
    input             start,        // one-cycle pulse: take the operands
    input             muls,         // 1: MULS, 0: MULU
    input      [15:0] multiplier,
    input      [15:0] multiplicand,
    output     [31:0] prod,         // valid from done until the next start
    output            done          // one-cycle pulse: prod is valid
);

generate if (FAST_MUL != 0) begin : g_fast

    reg signed [16:0] a, b;   // operands
    // verilator lint_off UNUSEDSIGNAL
    reg signed [33:0] p;      // product (bits 33:32 are not needed)
    // verilator lint_on UNUSEDSIGNAL
    reg               s1, s2; // start delayed by one and two cycles

    always @(posedge clk) begin
        if (start) begin
            a <= {muls & multiplier[15], multiplier};
            b <= {muls & multiplicand[15], multiplicand};
        end
        p <= a * b;
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s1 <= 1'b0;
            s2 <= 1'b0;
        end else begin
            s1 <= start;
            s2 <= s1;
        end
    end

    assign prod = p[31:0];
    assign done = s2;

end else begin : g_iter

    reg [15:0] mc;   // multiplicand
    reg [31:0] acc;  // [31:16] partial product, [15:0] multiplier bits still to use
    reg [2:0]  cnt;  // step
    reg        busy;
    reg        sgn;  // MULS
    reg        fin;  // done

    wire [16:0] mc_ext = {sgn & mc[15], mc};

    // First bit of the pair
    wire [16:0] sum1 = {sgn & acc[31], acc[31:16]} + (acc[0] ? mc_ext : 17'd0);
    wire [31:0] acc1 = {sum1[16:1], sum1[0], acc[15:1]};

    // Second bit. MULS: the multiplier's sign bit (the last one) weighs
    // -2^15, so its step subtracts.
    wire        last_neg = sgn & (cnt == 3'd7);
    wire [16:0] ext2     = {sgn & acc1[31], acc1[31:16]};
    wire [16:0] add2     = acc1[0] ? mc_ext : 17'd0;
    wire [16:0] sum2     = last_neg ? (ext2 - add2) : (ext2 + add2);
    wire [31:0] acc_next = {sum2[16:1], sum2[0], acc1[15:1]};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mc   <= 16'd0;
            acc  <= 32'd0;
            cnt  <= 3'd0;
            busy <= 1'b0;
            sgn  <= 1'b0;
            fin  <= 1'b0;
        end else begin
            fin <= 1'b0;

            if (start && !busy) begin
                mc   <= multiplicand;
                acc  <= {16'd0, multiplier};
                sgn  <= muls;
                cnt  <= 3'd0;
                busy <= 1'b1;
            end else if (busy) begin
                cnt <= cnt + 3'd1;
                acc <= acc_next;
                if (cnt == 3'd7) begin
                    busy <= 1'b0;
                    fin  <= 1'b1;
                end
            end
        end
    end

    assign prod = acc;
    assign done = fin;

end endgenerate

endmodule
