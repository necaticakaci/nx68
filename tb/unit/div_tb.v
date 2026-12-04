/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * File: div_tb.v
 * Description: Divider (nx68_div) against Verilog's own division (64-bit, so
 *              that no case overflows the reference), DIVU and DIVS with the
 *              68000's rules: divide by zero, overflow when the quotient does
 *              not fit in 16 bits, a quotient rounded towards zero and a
 *              remainder with the sign of the dividend.
 *
 * Cases: corner dividends crossed with corner divisors, and random cases of
 * three kinds: fully random (the quotient is almost always too large),
 * built from a quotient in range, a divisor and a remainder (every quotient
 * and remainder path), and built around the quotient limits (DIVU 65535 and
 * 65536, DIVS 32767, 32768, -32768, -32769).
 *
 * Latency, from the clock edge that takes start to the one that raises done:
 * 1 cycle for a zero divisor or a quotient of 65536 or more in magnitude
 * (settled at the start), otherwise 9.
 */

`timescale 1ns/1ps
module div_tb;
    parameter N_RANDOM = 200000; // per DIVU and DIVS

    reg         clk = 1'b0, rst_n = 1'b0, start = 1'b0, divs = 1'b0;
    reg  [15:0] d;
    reg  [31:0] nd;
    wire [15:0] quot, rem;
    wire        dz, ovf, done;

    always #5 clk = ~clk;

    nx68_div dut (.clk(clk), .rst_n(rst_n), .start(start), .divs(divs), .divisor(d), .dividend(nd),
        .quot(quot), .rem(rem), .dz(dz), .ovf(ovf), .done(done));

    integer           n, errs, cyc, lat, i, j, s, k, seed;
    integer           n_dz, n_ovf_start, n_ovf_end, n_ok;  // cases per outcome
    reg signed [63:0] N, D, Q, R, P, qv, rm;
    reg               exp_dz, exp_ovf;
    reg        [31:0] cn [0:9];
    reg        [15:0] cd [0:8];

    // One division of nd by d; called and returning on a falling edge
    task run;
        begin
            start = 1'b1;
            @(negedge clk); // the rising edge between took start
            start = 1'b0;
            cyc = 1;
            while (!done && cyc < 32) begin @(negedge clk); cyc = cyc + 1; end
            if (divs) begin N = {{32{nd[31]}}, nd}; D = {{48{d[15]}}, d};  end
            else      begin N = {32'd0, nd};        D = {48'd0, d};        end
            exp_dz = (D == 0);
            exp_ovf = 1'b0;
            lat = 1;
            if (!exp_dz) begin
                Q = N / D;
                R = N % D;
                exp_ovf = divs ? (Q > 32767 || Q < -32768) : (Q > 65535);
                if (((N < 0 ? -N : N) >> 16) < (D < 0 ? -D : D)) lat = 9;
            end
            n = n + 1;
            if (exp_dz)                    n_dz = n_dz + 1;
            else if (exp_ovf && lat == 1)  n_ovf_start = n_ovf_start + 1;
            else if (exp_ovf)              n_ovf_end = n_ovf_end + 1;
            else                           n_ok = n_ok + 1;
            if (dz !== exp_dz || ovf !== exp_ovf || cyc != lat ||
                (!exp_dz && !exp_ovf && (quot !== Q[15:0] || rem !== R[15:0]))) begin
                errs = errs + 1;
                if (errs <= 10)
                    $display("MISMATCH %s %h / %h: q %h r %h dz %b ovf %b after %0d cycles; expected q %h r %h dz %b ovf %b after %0d",
                             divs ? "DIVS" : "DIVU", nd, d, quot, rem, dz, ovf, cyc,
                             Q[15:0], R[15:0], exp_dz, exp_ovf, lat);
            end
            @(negedge clk);
        end
    endtask

    // A random case built from quotient qv, divisor d and a remainder smaller
    // than the divisor, with the sign of the dividend
    task build;
        begin
            if (d == 16'd0) d = 16'd1;
            D  = divs ? {{48{d[15]}}, d} : {48'd0, d};
            P  = qv * D;
            rm = {32'd0, $random(seed)} % (D < 0 ? -D : D);
            if (P < 0 || (P == 0 && $random(seed) % 2)) rm = -rm;
            nd = P + rm;
        end
    endtask

    initial begin
        cn[0] = 32'h00000000; cn[1] = 32'h00000001; cn[2] = 32'h0000FFFF; cn[3] = 32'h00010000;
        cn[4] = 32'h7FFF8000; cn[5] = 32'h7FFFFFFF; cn[6] = 32'h80000000; cn[7] = 32'h80008000;
        cn[8] = 32'hFFFF8000; cn[9] = 32'hFFFFFFFF;
        cd[0] = 16'h0000; cd[1] = 16'h0001; cd[2] = 16'h0002; cd[3] = 16'h0003; cd[4] = 16'h00FF;
        cd[5] = 16'h7FFF; cd[6] = 16'h8000; cd[7] = 16'hFFFE; cd[8] = 16'hFFFF;
        n = 0; errs = 0; seed = 1;
        n_dz = 0; n_ovf_start = 0; n_ovf_end = 0; n_ok = 0;
        repeat (3) @(negedge clk);
        rst_n = 1'b1;
        @(negedge clk);
        for (s = 0; s < 2; s = s + 1) begin
            divs = s;
            for (i = 0; i < 10; i = i + 1)
                for (j = 0; j < 9; j = j + 1) begin nd = cn[i]; d = cd[j]; run; end
            for (i = 0; i < N_RANDOM; i = i + 1) begin
                k = i % 4;
                if (k == 0) begin
                    nd = $random(seed); d = $random(seed); // fully random
                end else if (k == 3) begin
                    // around the quotient limits, with a small divisor so the dividend fits
                    d = {$random(seed)} % 256;
                    if (divs && ($random(seed) & 1)) d = -d;
                    j = $random(seed) & 3;
                    if (divs) qv = (j == 0) ? 32767 : (j == 1) ? 32768 : (j == 2) ? -32768 : -32769;
                    else      qv = (j < 2) ? 65535 : 65536;
                    build;
                end else begin
                    // quotient in range
                    d = $random(seed);
                    j = {$random(seed)} % 65536; // 0 .. 65535
                    qv = divs ? j - 32768 : j;
                    build;
                end
                run;
            end
        end
        $display("div cases: %0d in range, %0d overflow at the start, %0d overflow at the end, %0d by zero",
                 n_ok, n_ovf_start, n_ovf_end, n_dz);
        $display("div check: %0d cases, %0d mismatches", n, errs);
        $finish;
    end
endmodule
