/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: CERN-OHL-W-2.0 OR GPL-2.0-or-later
 *
 * File: nx68_div.v
 * Description: 32 / 16-bit divider for DIVU and DIVS: 16-bit quotient and
 *              remainder, with the 68000's divide-by-zero and overflow rules.
 *              Restoring division on the magnitudes, two quotient bits per
 *              cycle: done 9 cycles after start, or 1 cycle for a zero
 *              divisor or an overflow found before the loop. DIVS applies the
 *              signs at the end.
 */

module nx68_div (
    input             clk,
    input             rst_n,
    input             start,     // one-cycle pulse: take the operands (ignored while busy)
    input             divs,      // 1: DIVS, 0: DIVU
    input      [15:0] divisor,
    input      [31:0] dividend,
    output     [15:0] quot,      // valid from done until the next start,
    output     [15:0] rem,       // unless dz or ovf is set
    output reg        dz,        // divide by zero
    output reg        ovf,       // the quotient does not fit in 16 bits
    output reg        done       // one-cycle pulse: quot, rem, dz and ovf are valid
);

    reg [15:0] r;     // partial remainder, then the remainder
    reg [15:0] q;     // low dividend bits, replaced by quotient bits from the right
    reg [15:0] d;     // divisor magnitude
    reg [2:0]  cnt;   // iteration
    reg        busy;
    reg        sgn;   // DIVS
    reg        neg_q; // negate the quotient: DIVS, operand signs differ
    reg        neg_r; // negate the remainder: DIVS, negative dividend

    assign quot = q;
    assign rem  = r;

    wire [31:0] abs_n  = (divs && dividend[31]) ? -dividend : dividend;
    wire [15:0] abs_d  = (divs && divisor[15])  ? -divisor  : divisor;

    wire [16:0] diff1  = {r, q[15]} - {1'b0, d};
    wire        fit1   = !diff1[16];
    wire [15:0] r1     = fit1 ? diff1[15:0] : {r[14:0], q[15]};
    wire [16:0] diff2  = {r1, q[14]} - {1'b0, d};
    wire        fit2   = !diff2[16];
    wire [15:0] r_next = fit2 ? diff2[15:0] : {r1[14:0], q[14]};
    wire [15:0] q_next = {q[13:0], fit1, fit2};

    // a positive quotient must be <= 0x7FFF, a negative one <= 0x8000
    wire s_ovf = neg_q ? (q_next[15] && (q_next[14:0] != 15'd0)) : q_next[15];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            r     <= 16'd0;
            q     <= 16'd0;
            d     <= 16'd0;
            cnt   <= 3'd0;
            busy  <= 1'b0;
            sgn   <= 1'b0;
            neg_q <= 1'b0;
            neg_r <= 1'b0;
            dz    <= 1'b0;
            ovf   <= 1'b0;
            done  <= 1'b0;
        end else begin
            done <= 1'b0;

            if (start && !busy) begin
                dz  <= 1'b0;
                ovf <= 1'b0;
                if (divisor == 16'd0) begin
                    dz   <= 1'b1;
                    done <= 1'b1;
                end else if (abs_n[31:16] >= abs_d) begin
                    // quotient >= 2^16: overflow before the loop
                    ovf  <= 1'b1;
                    done <= 1'b1;
                end else begin
                    q     <= abs_n[15:0];
                    r     <= abs_n[31:16];
                    d     <= abs_d;
                    cnt   <= 3'd0;
                    busy  <= 1'b1;
                    sgn   <= divs;
                    neg_q <= divs && (dividend[31] ^ divisor[15]);
                    neg_r <= divs && dividend[31];
                end
            end else if (busy) begin
                cnt <= cnt + 3'd1;
                if (cnt != 3'd7) begin
                    r <= r_next;
                    q <= q_next;
                end else begin
                    busy <= 1'b0;
                    done <= 1'b1;
                    ovf  <= sgn && s_ovf;
                    q    <= neg_q ? -q_next : q_next;
                    r    <= neg_r ? -r_next : r_next;
                end
            end
        end
    end

endmodule
