/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * File: mul_tb.v
 * Description: Multiplier (nx68_mul) against Verilog's own multiplication, for
 *              the FAST_MUL setting given as the parameter FAST: MULU and MULS
 *              on corner operands crossed with each other and on random
 *              operands. Every product must also arrive with the fixed
 *              latency, counted from the clock edge that takes start to the
 *              one that raises done: 2 cycles for FAST_MUL = 1, 9 for
 *              FAST_MUL = 0.
 */

`timescale 1ns/1ps
module mul_tb;
    parameter FAST     = 1;
    parameter N_RANDOM = 200000; // per MULU and MULS

    localparam LAT = FAST ? 2 : 9;

    reg         clk = 1'b0, rst_n = 1'b0, start = 1'b0, muls = 1'b0;
    reg  [15:0] a, b;
    wire [31:0] prod;
    wire        done;

    always #5 clk = ~clk;

    nx68_mul #(.FAST_MUL(FAST)) dut (.clk(clk), .rst_n(rst_n), .start(start), .muls(muls),
        .multiplier(a), .multiplicand(b), .prod(prod), .done(done));

    integer        n, errs, cyc, i, j, s, seed;
    reg signed [31:0] sprod;
    reg        [31:0] expv;
    reg        [15:0] corner [0:12];

    // One multiplication of a and b; called and returning on a falling edge
    task run;
        begin
            start = 1'b1;
            @(negedge clk); // the rising edge between took start
            start = 1'b0;
            cyc = 1;
            while (!done && cyc < 32) begin @(negedge clk); cyc = cyc + 1; end
            if (muls) begin sprod = $signed(a) * $signed(b); expv = sprod; end
            else             expv = {16'd0, a} * {16'd0, b};
            n = n + 1;
            if (prod !== expv || cyc != LAT) begin
                errs = errs + 1;
                if (errs <= 10)
                    $display("MISMATCH %s %h * %h: prod %h after %0d cycles, expected %h after %0d",
                             muls ? "MULS" : "MULU", a, b, prod, cyc, expv, LAT);
            end
            @(negedge clk);
        end
    endtask

    initial begin
        corner[0]   = 16'h0000; corner[1]  = 16'h0001; corner[2]  = 16'h0002; corner[3]  = 16'h00FF;
        corner[4]   = 16'h0100; corner[5]  = 16'h5555; corner[6]  = 16'h7FFE; corner[7]  = 16'h7FFF;
        corner[8]   = 16'h8000; corner[9]  = 16'h8001; corner[10] = 16'hAAAA; corner[11] = 16'hFFFE;
        corner[12]  = 16'hFFFF;
        n = 0; errs = 0; seed = 1;
        repeat (3) @(negedge clk);
        rst_n = 1'b1;
        @(negedge clk);
        for (s = 0; s < 2; s = s + 1) begin
            muls = s;
            for (i = 0; i < 13; i = i + 1)
                for (j = 0; j < 13; j = j + 1) begin a = corner[i]; b = corner[j]; run; end
            for (i = 0; i < N_RANDOM; i = i + 1) begin a = $random(seed); b = $random(seed); run; end
        end
        $display("mul check (FAST_MUL=%0d): %0d cases, %0d mismatches", FAST, n, errs);
        $finish;
    end
endmodule
