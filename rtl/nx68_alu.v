/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: CERN-OHL-W-2.0 OR GPL-2.0-or-later
 *
 * File: nx68_alu.v
 * Description: Arithmetic and logic unit with 68000 condition codes. Shifts
 *              and rotates are done by nx68_shift module.
 */

module nx68_alu #(
    parameter ENABLE_BCD = 1
) (
    input  [4:0]  op,         // ALU operation
    input  [1:0]  size,
    input  [31:0] a,          // source operand
    input  [31:0] b,          // destination operand
    input  [4:0]  ccr_in,     // {X, N, Z, V, C}
    output [31:0] res,        // bits above the operand size undefined
    output [4:0]  ccr         // {X, N, Z, V, C}
);

    `include "nx68_consts.vh"

    wire in_x = ccr_in[CCR_X_BIT];
    wire in_n = ccr_in[CCR_N_BIT];
    wire in_z = ccr_in[CCR_Z_BIT];
    wire in_v = ccr_in[CCR_V_BIT];
    wire in_c = ccr_in[CCR_C_BIT];

    wire sz_b = (size == SIZE_BYTE);
    wire sz_w = (size == SIZE_WORD);

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Operation classes
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    wire op_abcd  = (ENABLE_BCD != 0) && (op == ALU_OP_ABCD);
    wire op_sbcd  = (ENABLE_BCD != 0) && (op == ALU_OP_SBCD);
    wire op_nbcd  = (ENABLE_BCD != 0) && (op == ALU_OP_NBCD);
    wire op_bcd   = op_abcd || op_sbcd  || op_nbcd;
    wire op_neg   = (op == ALU_OP_NEG)  || (op == ALU_OP_NEGX);
    wire op_sub   = (op == ALU_OP_SUB)  || (op == ALU_OP_SUBX) || (op == ALU_OP_CMP) || op_neg;
    wire op_arith = (op == ALU_OP_ADD)  || (op == ALU_OP_ADDX) ||
                    (op == ALU_OP_SUB)  || (op == ALU_OP_SUBX) || (op == ALU_OP_CMP) ||
                    (op == ALU_OP_NEG)  || (op == ALU_OP_NEGX);
    wire op_xz    = (op == ALU_OP_ADDX) || (op == ALU_OP_SUBX) || (op == ALU_OP_NEGX);
    wire op_bit   = (op == ALU_OP_BTST) || (op == ALU_OP_BSET) ||
                    (op == ALU_OP_BCLR) || (op == ALU_OP_BCHG);
    wire op_tas   = (op == ALU_OP_TAS);
    wire op_ext   = (op == ALU_OP_EXT);

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Adder: b + a + cin, b + ~a + !borrow, 0 + ~b + !borrow
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    wire [31:0] ax   = op_neg ? 32'd0 : b;
    wire [31:0] ay   = (op_neg ? b : a) ^ {32{op_sub}};
    wire        acin = op_sub ^ (op_xz & in_x);
    wire [32:0] s    = {1'b0, ax} + {1'b0, ay} + {32'd0, acin};

    wire c8   = s[8]  ^ ax[8]  ^ ay[8];
    wire c16  = s[16] ^ ax[16] ^ ay[16];
    wire cout = sz_b ? c8 : sz_w ? c16 : s[32];
    wire mx   = sz_b ? ax[7] : sz_w ? ax[15] : ax[31];
    wire my   = sz_b ? ay[7] : sz_w ? ay[15] : ay[31];
    wire ms   = sz_b ? s[7]  : sz_w ? s[15]  : s[31];
    wire a_v  = (mx == my) && (ms != mx);
    wire a_c  = cout ^ op_sub;

    wire [31:0] zt  = ~(ax ^ ay ^ {ax[30:0] | ay[30:0], acin});
    wire        a_z = sz_b ? &zt[7:0] : sz_w ? &zt[15:0] : &zt;

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // BCD logic
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    wire [8:0] b_sum  = {1'b0, b[7:0]} + {1'b0, a[7:0]} + {8'd0, in_x};
    wire [8:0] b_sub  = op_nbcd ? {1'b0, b[7:0]} : {1'b0, a[7:0]};
    wire [8:0] b_diff = (op_nbcd ? 9'd0 : {1'b0, b[7:0]}) - b_sub - {8'd0, in_x};
    wire       h_c    = ({1'b0, b[3:0]} + {1'b0, a[3:0]} + {4'd0, in_x}) > 5'd15;
    wire       h_b    = (op_nbcd ? 5'd0 : {1'b0, b[3:0]}) < (b_sub[4:0] & 5'h0F) + {4'd0, in_x};
    wire [8:0] bin    = op_abcd ? b_sum : b_diff;
    wire       half   = op_abcd ? h_c : h_b;

    reg  [8:0] b_lo;
    reg  [7:0] b_hi;
    reg        b_c;

    always @(*) begin
        if (op_abcd) begin
            b_lo = (half || bin[3:0] > 4'd9) ? bin + 9'h006 : bin;
            b_c  = bin[8] || b_lo[8] || (b_lo[7:4] > 4'd9);
            b_hi = b_c ? b_lo[7:0] + 8'h60 : b_lo[7:0];
        end else begin
            b_lo = half ? bin - 9'h006 : bin;
            b_hi = bin[8] ? b_lo[7:0] - 8'h60 : b_lo[7:0];
            b_c  = bin[8] || b_lo[8];
        end
    end

    wire [7:0] bcd  = b_hi[7:0];
    wire       b_v  = op_abcd ? (!bin[7] && bcd[7]) : (bin[7] && !bcd[7]);

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Logic unit: one function of a, b and m per bit
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    wire [4:0]  bit_idx = sz_b ? {2'b00, a[2:0]} : a[4:0];
    wire [31:0] bit_one = 32'd1 << bit_idx;
    wire        bit_val = b[bit_idx];

    wire [31:0] m = (op == ALU_OP_CLR) ? 32'hFFFFFFFF :
                    op_tas ? 32'h00000080 :
                    ((op == ALU_OP_BSET) || (op == ALU_OP_BCLR) || (op == ALU_OP_BCHG)) ? bit_one :
                    32'd0;

    localparam [2:0] LF_AND = 3'd0, LF_OR = 3'd1, LF_EOR = 3'd2, LF_NOT = 3'd3,
                     LF_A = 3'd4, LF_SET = 3'd5, LF_CLR = 3'd6, LF_CHG = 3'd7;
    reg [2:0] lf;
    always @(*) begin
        case (op)
            ALU_OP_AND:    lf = LF_AND;
            ALU_OP_OR:     lf = LF_OR;
            ALU_OP_EOR:    lf = LF_EOR;
            ALU_OP_NOT:    lf = LF_NOT;
            ALU_OP_PASS_A: lf = LF_A;
            ALU_OP_BCLR,
            ALU_OP_CLR:    lf = LF_CLR;
            ALU_OP_BCHG:   lf = LF_CHG;
            default:       lf = LF_SET; // BSET, BTST, PASS_B, TAS
        endcase
    end

    reg [31:0] lg;
    always @(*) begin
        case (lf)
            LF_AND:  lg = a & b;
            LF_OR:   lg = a | b;
            LF_EOR:  lg = a ^ b;
            LF_NOT:  lg = ~b;
            LF_A:    lg = a;
            LF_SET:  lg = b | m;
            LF_CLR:  lg = b & ~m;
            default: lg = b ^ m;
        endcase
    end

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Result
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // BCD in the low byte, EXT's sign extension above it
    wire [31:0] spec = {{16{b[15]}},
                        sz_w ? {8{b[7]}} : b[15:8],
                        op_bcd ? bcd : b[7:0]};
    wire [31:0] r_na = (op == ALU_OP_SWAP) ? {b[15:0], b[31:16]} :
                       (op_ext || op_bcd)  ? spec : lg;
    assign res = op_arith ? s[31:0] : r_na;

    wire na_z = sz_b ? (r_na[7:0] == 8'd0) : sz_w ? (r_na[15:0] == 16'd0) : (r_na == 32'd0);
    wire r_n  = sz_b ? res[7] : sz_w ? res[15] : res[31];

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Condition codes
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    reg out_x, out_n, out_z, out_v, out_c;
    always @(*) begin
        out_x = in_x;
        out_n = r_n;
        out_z = na_z;
        out_v = 1'b0;
        out_c = 1'b0;
        if (op_arith) begin
            out_z = op_xz ? (in_z && a_z) : a_z;
            out_v = a_v;
            out_c = a_c;
            if (op != ALU_OP_CMP) begin
                out_x = a_c;
            end
        end else if (op_bcd) begin
            out_n = bcd[7];
            out_z = in_z && (bcd == 8'd0);
            out_v = b_v;
            out_c = b_c;
            out_x = b_c;
        end else if (op_bit) begin
            out_n = in_n;
            out_z = !bit_val;
            out_v = in_v;
            out_c = in_c;
        end else if (op_tas) begin
            out_n = b[7];
            out_z = (b[7:0] == 8'd0);
        end
    end

    assign ccr = {out_x, out_n, out_z, out_v, out_c};

endmodule
