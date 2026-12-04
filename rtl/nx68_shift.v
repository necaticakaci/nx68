/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: CERN-OHL-W-2.0 OR GPL-2.0-or-later
 *
 * File: nx68_shift.v
 * Description: Single-cycle barrel shifter for ASx/LSx/ROx/ROXx with 68000
 *              condition codes, for any count 0..63 (register count modulo 64).
 *              Verified against an iterated 1-bit shift.
 */

module nx68_shift (
    input      [4:0]  op,    // ALU_OP_ASL .. ALU_OP_ROXR
    input      [1:0]  size,
    input      [5:0]  cnt,
    input      [31:0] val,
    input             x_in,
    output     [31:0] res,   // bits above the operand size undefined
    output reg [4:0]  ccr    // {X, N, Z, V, C}
);

    `include "nx68_consts.vh"

    wire left  = (op == ALU_OP_ASL)  || (op == ALU_OP_LSL) || (op == ALU_OP_ROL) || (op == ALU_OP_ROXL);
    wire arith = (op == ALU_OP_ASL)  || (op == ALU_OP_ASR);
    wire rot   = (op == ALU_OP_ROL)  || (op == ALU_OP_ROR);
    wire rotx  = (op == ALU_OP_ROXL) || (op == ALU_OP_ROXR);

    wire        sb   = (size == SIZE_BYTE), sw = (size == SIZE_WORD);
    wire [6:0]  n    = sb ? 7'd8 : sw ? 7'd16 : 7'd32;
    wire [4:0]  nm1  = sb ? 5'd7 : sw ? 5'd15 : 5'd31;
    wire [31:0] mask = sb ? 32'h000000FF : sw ? 32'h0000FFFF : 32'hFFFFFFFF;
    wire [31:0] v    = val & mask;
    wire [31:0] rep  = sb ? {4{val[7:0]}} : sw ? {2{val[15:0]}} : val;
    wire        sgn  = sb ? val[7] : sw ? val[15] : val[31];

    // Count modulo n+1 for rotations through X. With n = 8, 16, 32 the high
    // part of the count is worth -1 per unit (8 = -1 mod 9, 16 = -1 mod 17,
    // 32 = -1 mod 33), so the remainder is low part minus high part, plus
    // n+1 when negative.
    wire [6:0] kd = sb ? {4'b0, cnt[2:0]} - {4'b0, cnt[5:3]} :
                    sw ? {3'b0, cnt[3:0]} - {5'b0, cnt[5:4]} :
                         {2'b0, cnt[4:0]} - {6'b0, cnt[5]};
    // verilator lint_off UNUSEDSIGNAL
    wire [6:0] kxw = kd[6] ? kd + n + 7'd1 : kd; // kxw[6] is not needed
    // verilator lint_on UNUSEDSIGNAL
    wire [5:0] kx  = kxw[5:0];

    // Left rotation amount kl (the thermometer needs it unreduced, 0..n);
    // ROXR by k is ROXL by n+1-k.
    wire [4:0] cm = cnt[4:0] & nm1; // count modulo n
    wire [6:0] kl = rotx ? (left || kx == 6'd0 ? {1'b0, kx} : n + 7'd1 - {1'b0, kx}) :
                    left ? {2'b00, cm} : {2'b00, (5'd0 - cm) & nm1};
    wire [4:0] ra = kl[4:0] & nm1;

    // 32-bit left rotator
    wire [31:0] r1   = ra[0] ? {rep[30:0], rep[31]}   : rep;
    wire [31:0] r2   = ra[1] ? {r1[29:0],  r1[31:30]} : r1;
    wire [31:0] r4   = ra[2] ? {r2[27:0],  r2[31:28]} : r2;
    wire [31:0] r8   = ra[3] ? {r4[23:0],  r4[31:24]} : r4;
    wire [31:0] rol  = ra[4] ? {r8[15:0],  r8[31:16]} : r8;
    wire [31:0] rolh = {rol[0], rol[31:1]}; // rol[i+1]

    // One thermometer th[i] = (i >= amount): the bits a left shift keeps, or
    // those a right shift clears (amount n - count), or for ROXL/ROXR the bits
    // above the inserted X (amount kl). Rotations keep every bit.
    wire       shr    = !left && !rot && !rotx;   // LSR, ASR
    wire [7:0] nmc    = {1'b0, n} - {2'b00, cnt}; // n - cnt, may be negative
    wire [6:0] ta     = rot ? 7'd0 : rotx ? kl : shr ? (nmc[7] ? 7'd0 : nmc[6:0]) : {1'b0, cnt};
    wire [31:0] th    = (ta[6:5] != 2'b00) ? 32'd0 : (32'hFFFFFFFF << ta[4:0]);
    wire [31:0] th1   = {1'b1, th[31:1]}; // i >= amount - 1
    wire        fillb = arith && sgn;

    wire [31:0] r = ((shr ? ~th : th) & rol) |
                    ({32{rotx}} & ~th & th1 & {32{x_in}}) |
                    ({32{rotx}} & ~th1 & rolh) |
                    ({32{shr && fillb}} & th);
    assign res = r;

    // N and Z of the sized result
    wire        z8    = (r[7:0] == 8'd0);
    wire        z16   = z8 && (r[15:8] == 8'd0);
    wire        z32   = z16 && (r[31:16] == 16'd0);

    wire        cz    = (cnt == 6'd0);
    wire        cle   = ({1'b0, cnt} <= n); // count within the size
    wire        rmsb  = sb ? rol[7] : sw ? rol[15] : rol[31];

    reg c, vf, xo;
    always @(*) begin
        vf = 1'b0;
        if (rotx)       c = (kx == 6'd0) ? x_in : rol[0];
        else if (rot)   c = !cz && (left ? rol[0] : rmsb);
        else if (left)  c = !cz && cle && rol[0];
        else            c = !cz && (cle ? rmsb : fillb);
        xo = (rot || (!rotx && cz)) ? x_in : c;
        // ASL: V when the top cnt+1 operand bits are not all equal. Below n
        // they are the bits rotated round to the bottom plus the new MSB.
        if (arith && left)
            vf = cle && (cnt != n[5:0]) ? |((rol ^ {32{rmsb}}) & ~th & mask) : (v != 32'd0);
        ccr = {xo, sb ? r[7] : sw ? r[15] : r[31], sb ? z8 : sw ? z16 : z32, vf, c};
    end

endmodule
