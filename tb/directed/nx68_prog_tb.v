/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * File: nx68_prog_tb.v
 * Description: Runs a self-checking program on the core under test and
 *              reports what it writes to the control cell. The program
 *              checks the results itself; the testbench checks only what a
 *              program cannot: that the core halts (a double bus fault)
 *              where the program says it must, and nowhere else.
 *
 * Codes the program writes to CTL (0xFF20, a word):
 *   0x0001-0x007F  test n begins
 *   0x0080-0x00FF  test n - 0x80 passed
 *   0xBA00-0xBAFF  a test failed (the low byte says which and what)
 *   0xDF00-0xDFFF  test n - 0xDF00 must end in a double bus fault: halted
 *                  must rise, and no exception vector may be read first
 *   0x600D         all tests passed
 * Prints ALL DIRECTED TESTS PASSED when the program finishes or halts where
 * it must.
 *
 * Plusargs: +IMAGE=<hex, one byte per line, 64 KB>
 */

`timescale 1ns/1ps
`include "nx68_dut.vh" // NX68_SLOW: cycle limits for a slower core under test

module nx68_prog_tb;

    localparam [15:0] CTL = 16'hFF20;

    reg clk = 1'b0;
    reg rst_n = 1'b0;
    always #10 clk = ~clk;

    wire        fetch_req, fetch_ack, data_req, data_start, data_rw, data_ack;
    wire [23:0] fetch_addr, data_addr;
    wire [15:0] fetch_data, data_wdata, data_rdata, sr;
    wire [1:0]  data_size;
    wire        reset_out, halted;
    wire        dbg_boundary, dbg_insn_start, dbg_halted;
    wire [31:0] dbg_next_pc, dbg_insn_pc;
    wire [15:0] dbg_insn_op;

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
        .sr(sr), .ipl_n(3'b111), .berr_n(1'b1),
        .reset_out(reset_out),
        .dbg_boundary(dbg_boundary), .dbg_next_pc(dbg_next_pc),
        .dbg_insn_start(dbg_insn_start), .dbg_insn_pc(dbg_insn_pc),
        .dbg_insn_op(dbg_insn_op), .dbg_halted(dbg_halted), .halted(halted)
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

    integer   cycles, n_pass;
    reg [7:0] cur;           // the test running
    reg       halt_due;      // the test running must end in a double bus fault

    task finish_fail;
        input [8*64-1:0] msg;
        begin
            $display("[FAIL] test %0d: %0s", cur, msg);
            $finish;
        end
    endtask

    task finish_pass;
        begin
            $display("%0d tests passed", n_pass);
            $display("ALL DIRECTED TESTS PASSED");
            $finish;
        end
    endtask

    always @(negedge clk) begin
        if (rst_n) begin
            cycles = cycles + 1;
            if (wr_new && wr_addr[15:0] == CTL && wr_be == 2'b11) begin
                if (halt_due) begin
                    finish_fail("the program ran on where a double bus fault was due");
                end else if (wr_data == 16'h600D) begin
                    finish_pass;
                end else if (wr_data[15:8] == 8'hBA) begin
                    $display("[FAIL] program code %h (test %0d)", wr_data, wr_data[3:0]);
                    $finish;
                end else if (wr_data[15:8] == 8'hDF) begin
                    halt_due = 1'b1;
                end else if (wr_data[15:7] == 9'd1) begin
                    $display("[PASS] test %0d", wr_data[6:0]);
                    n_pass = n_pass + 1;
                end else if (wr_data[15:7] == 9'd0) begin
                    cur = wr_data[7:0];
                end
            end
            if (halt_due && vec_read && vec_addr[1:0] == 2'b00)
                finish_fail("an exception was taken where a double bus fault was due");
            if (halted === 1'b1) begin
                if (!halt_due)
                    finish_fail("an unexpected double bus fault");
                $display("[PASS] test %0d: a double bus fault", cur);
                n_pass = n_pass + 1;
                finish_pass;
            end
            if (cycles > 100000 * `NX68_SLOW)
                finish_fail("timeout");
        end
    end

    reg [8*4096-1:0] image;   // a path of up to 4096 characters

    initial begin
        cycles   = 0;
        n_pass   = 0;
        cur      = 8'd0;
        halt_due = 1'b0;
        if (!$value$plusargs("IMAGE=%s", image)) begin
            $display("[ERROR] +IMAGE=<hex> required");
            $finish;
        end
        #1; // after the memory model cleared itself
        $readmemh(image, mem.flat);
        repeat (4) @(posedge clk);
        #1 rst_n = 1'b1;
    end

endmodule
