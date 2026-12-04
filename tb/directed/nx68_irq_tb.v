/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * File: nx68_irq_tb.v
 * Description: Interrupt test: drives IPL while irq_test.S runs and checks
 *              which interrupts the core under test takes. The program
 *              writes the test number to the control cell when a test
 *              begins and 0x80 + the number when it ends; the testbench
 *              drives IPL in between, counts the interrupts by the vector
 *              table reads, and checks their number, their vector and the
 *              mask the handler ran with (the word the handler stores).
 *
 *              1  level 7 for 3 cycles, starting with a DIVU: withdrawn
 *                 before the instruction ends, taken once as level 7
 *              2  level 7 held through many instructions at mask 7: taken
 *                 once (level 7 is edge-triggered)
 *              3  two such pulses: taken twice
 *              4  at mask 3, level 3 held, then 4 with its bits changing
 *                 one per cycle, the high bit first (7 and 5 on the lines
 *                 for a cycle each): taken once as level 4
 *
 *              The vector is 24 + level, except on nx68_legacy, whose bus
 *              slave answers the acknowledge at random: then also
 *              64 + 8 x level or 24 (a spurious interrupt, BERR). The mask
 *              is the level in every case.
 *
 * Plusargs: +IMAGE=<hex, one byte per line, 64 KB>
 */

`timescale 1ns/1ps
`include "nx68_dut.vh" // NX68_SLOW: cycle limits for a slower core under test

module nx68_irq_tb;

    localparam [15:0] CTL    = 16'hFF20;
    localparam [15:0] SRCELL = 16'hFF22;
    localparam [15:0] DIVU   = 16'h82C2; // divu.w d2,d1, the workload's long instruction
    localparam        STORM  = 16;       // more interrupts than this in one test: an endless sequence

    reg clk = 1'b0;
    reg rst_n = 1'b0;
    always #10 clk = ~clk;

    wire        fetch_req, fetch_ack, data_req, data_start, data_rw, data_ack;
    wire [23:0] fetch_addr, data_addr;
    wire [15:0] fetch_data, data_wdata, data_rdata, sr;
    wire [1:0]  data_size;
    wire        reset_out;
    wire        dbg_boundary, dbg_insn_start, dbg_halted;
    wire [31:0] dbg_next_pc, dbg_insn_pc;
    wire [15:0] dbg_insn_op;

    reg  [2:0]  ipl = 3'd0; // the level driven, IPL active high here

    nx68_dut #(.ENABLE_BCD(1)
`ifdef NX68_FAST_MUL
        , .FAST_MUL(`NX68_FAST_MUL)
`endif
`ifdef NX68_RF_FF
        , .RF_FF(`NX68_RF_FF)
`endif
    ) dut (
        .clk(clk), .rst_n(rst_n),
        .fetch_req(fetch_req), .fetch_addr(fetch_addr),
        .fetch_data(fetch_data), .fetch_ack(fetch_ack), .fetch_err(1'b0), .fetch_fc(),
        .data_req(data_req), .data_start(data_start), .data_rw(data_rw), .data_addr(data_addr),
        .data_wdata(data_wdata), .data_size(data_size),
        .data_ack(data_ack), .data_rdata(data_rdata), .data_fc(), .data_lock(),
        .sr(sr), .ipl_n(~ipl), .berr_n(1'b1),
        .reset_out(reset_out),
        .dbg_boundary(dbg_boundary), .dbg_next_pc(dbg_next_pc),
        .dbg_insn_start(dbg_insn_start), .dbg_insn_pc(dbg_insn_pc),
        .dbg_insn_op(dbg_insn_op), .dbg_halted(dbg_halted)
    );

    wire        wr_valid, vec_read;
    wire [23:0] wr_addr, vec_addr;
    wire [15:0] wr_data;
    wire [1:0]  wr_be;

    nx68_mem_model #(.SPARSE(0), .FLAT_AW(16)) mem (
        .clk(clk), .rst_n(rst_n),
        .fetch_req(fetch_req), .fetch_addr(fetch_addr),
        .fetch_data(fetch_data), .fetch_ack(fetch_ack),
        .data_req(data_req), .data_start(data_start), .data_rw(data_rw), .data_addr(data_addr),
        .data_wdata(data_wdata), .data_size(data_size),
        .data_ack(data_ack), .data_rdata(data_rdata),
        .wr_valid(wr_valid), .wr_addr(wr_addr), .wr_data(wr_data), .wr_be(wr_be),
        .vec_read(vec_read), .vec_addr(vec_addr)
    );

    // a store is held for more than one cycle: act on its first cycle
    reg        wr_prev;
    reg [23:0] wr_addr_prev;
    wire       wr_new = wr_valid && !(wr_prev && wr_addr_prev == wr_addr);

    always @(posedge clk) begin
        wr_prev      <= wr_valid;
        wr_addr_prev <= wr_addr;
    end

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // interrupts taken: the first word of a vector read, during a test
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    reg         counting;
    integer     n_int, n_other, cycles, failures;
    reg  [7:0]  last_vec;
    wire [7:0]  vec = vec_addr[9:2];

    function is_irq_vec;
        input [7:0] v;
        begin
            is_irq_vec = (v >= 8'd24 && v <= 8'd31) || (v >= 8'd64);
        end
    endfunction

    always @(negedge clk) begin
        cycles = cycles + 1;
        if (counting && vec_read && vec_addr[1:0] == 2'b00) begin
            if (is_irq_vec(vec)) begin
                n_int    = n_int + 1;
                last_vec = vec;
            end else begin
                n_other = n_other + 1;
            end
        end
        if (counting && n_int > STORM) begin
            $display("[FAIL] more than %0d interrupts in one test: an endless sequence (last vector %0d)",
                     STORM, last_vec);
            $finish;
        end
        if (cycles > 200000 * `NX68_SLOW) begin
            $display("[FAIL] timeout");
            $finish;
        end
    end

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // stimulus steps, each run from the negative clock edge
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx

    // until the program writes v to the control cell
    task wait_ctl;
        input [15:0] v;
        begin
            @(negedge clk);
            while (!(wr_new && wr_addr[15:0] == CTL && wr_data == v)) begin
                @(negedge clk);
            end
        end
    endtask

    // until the next DIVU of the workload begins
    task wait_divu;
        begin
            @(negedge clk);
            while (!(dbg_insn_start && dbg_insn_op == DIVU)) begin
                @(negedge clk);
            end
        end
    endtask

    // until n interrupts have been taken in this test
    task wait_int;
        input integer n;
        begin
            while (n_int < n) begin
                @(negedge clk);
            end
        end
    endtask

    task pulse;
        input [2:0]   level;
        input integer len;
        begin
            ipl = level;
            repeat (len) @(negedge clk);
            ipl = 3'd0;
        end
    endtask

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // checks at the end of a test
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    function vec_ok;
        input [7:0] v;
        input [2:0] level;
        begin
`ifdef NX68_LEGACY
            vec_ok = (v == 8'd24 + level) || (v == 8'd64 + {level, 3'b000}) || (v == 8'd24);
`else
            vec_ok = (v == 8'd24 + level);
`endif
        end
    endfunction

    task check;
        input integer test;
        input integer want_n;
        input [2:0]   level;
        reg   [2:0]   mask;
        reg           ok;
        begin
            mask = mem.read_word({8'h00, SRCELL}) >> 8;
            ok   = (n_int == want_n) && (n_other == 0) && vec_ok(last_vec, level) && (mask == level);
            $display("TEST %0d: %0d interrupts (expected %0d), vector %0d, mask %0d (expected %0d), other exceptions %0d: %s",
                     test, n_int, want_n, last_vec, mask, level, n_other, ok ? "PASS" : "FAIL");
            if (!ok) failures = failures + 1;
        end
    endtask

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // the tests
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    reg [8*4096-1:0] image_path;   // a path of up to 4096 characters
    integer      t;

    initial begin
        counting = 1'b0;
        n_int    = 0;
        n_other  = 0;
        cycles   = 0;
        failures = 0;
        last_vec = 8'd0;
        wr_prev  = 1'b0;
        if (!$value$plusargs("IMAGE=%s", image_path)) begin
            $display("[ERROR] +IMAGE=<hex> required");
            $finish;
        end
        #1;
        $readmemh(image_path, mem.flat);
        repeat (4) @(posedge clk);
        #1 rst_n = 1'b1;

        for (t = 1; t <= 4; t = t + 1) begin
            wait_ctl(t);
            n_int    = 0;
            n_other  = 0;
            last_vec = 8'd0;
            counting = 1'b1;
            case (t)
                1: begin
                    wait_divu;
                    pulse(3'd7, 3);
                end
                2: begin
                    ipl = 3'd7;
                    wait_int(1);
                    repeat (200) @(negedge clk);
                    ipl = 3'd0;
                end
                3: begin
                    wait_divu;
                    pulse(3'd7, 3);
                    wait_int(1);
                    repeat (100) @(negedge clk);
                    wait_divu;
                    pulse(3'd7, 3);
                end
                default: begin
                    ipl = 3'd3;
                    repeat (30) @(negedge clk);
                    ipl = 3'd7; // the high bit first
                    @(negedge clk);
                    ipl = 3'd5;
                    @(negedge clk);
                    ipl = 3'd4;
                    wait_int(1);
                    ipl = 3'd0;
                end
            endcase
            wait_ctl(16'h0080 + t);
            counting = 1'b0;
            case (t)
                1:       check(t, 1, 3'd7);
                2:       check(t, 1, 3'd7);
                3:       check(t, 2, 3'd7);
                default: check(t, 1, 3'd4);
            endcase
        end

        wait_ctl(16'h600D);
        if (failures == 0) begin
            $display("ALL DIRECTED TESTS PASSED");
        end else begin
            $display("[FAIL] %0d of 4 interrupt tests failed", failures);
        end
        $finish;
    end

endmodule
