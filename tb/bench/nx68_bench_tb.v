/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * File: nx68_bench_tb.v
 * Description: Benchmark testbench (core level).
 *
 * Runs a program image and measures the regions it brackets with writes to the
 * marker cells (tb/bench/bench.h):
 *   0xFF00 MARK_START(id)   0xFF04 MARK_STOP(id)   0xFF08 RESULT(checksum)
 *   0xFF0C DONE(code)
 * Markers are 32-bit stores; the 68000 writes the high word first, so each
 * marker takes effect on the write to its low word (0xFF02 / 0xFF06 / 0xFF0A).
 *
 * For every benchmark it prints
 *   BENCH id=<id> cycles=<n> insns=<n> result=<hex>
 * where insns counts dbg_insn_start pulses inside the region, then
 *   FETCH id=<id> fetches=<n> used=<n> redirects=<n> data=<n>
 *     fetch requests, words the decode stage took, redirects and data
 *     transactions inside the region: fetches - used words were fetched and
 *     thrown away
 *   BENCH_DONE code=<hex>      (main's return value, DEADDEAD after a crash)
 *   BENCH_END reason=halt|max_cycles ...
 *
 * The memory is the same model the other core-level testbenches use; with
 * MEM_LATENCY=0 its timing is that of a block RAM (one cycle).
 *
 * Plusargs: +IMAGE=<hex, one byte per line> +MAX_CYCLES=<n> (clk cycles of
 * the native ports; NX68_SLOW stretches it, in 64 bits)
 */

`timescale 1ns/1ps
`include "nx68_dut.vh"  // NX68_SLOW: cycle limits for a slower core under test
`include "nx68_arch.vh" // NX68_CORE: the fetch statistics look inside

`ifndef MEM_LATENCY
`define MEM_LATENCY 0
`endif

module nx68_bench_tb;

    reg clk = 1'b0;
    reg rst_n = 1'b0;
    always #10 clk = ~clk;

    wire        fetch_req, fetch_ack, data_req, data_rw, data_ack;
    wire        data_start;
    wire [23:0] fetch_addr, data_addr;
    wire [15:0] fetch_data, data_wdata, data_rdata, sr;
    wire [1:0]  data_size;
    wire        reset_out;
    wire        dbg_boundary, dbg_insn_start, dbg_halted;
    wire [31:0] dbg_next_pc, dbg_insn_pc;
    wire [15:0] dbg_insn_op;

    wire        c_fetch_ack, c_data_ack;
    wire [15:0] c_fetch_data, c_data_rdata;

    // the core under test: nx68_core, or nx68_wb with NX68_WB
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
        .fetch_data(c_fetch_data), .fetch_ack(c_fetch_ack), .fetch_err(1'b0),
        .data_req(data_req), .data_start(data_start), .data_rw(data_rw), .data_addr(data_addr),
        .data_wdata(data_wdata), .data_size(data_size),
        .data_ack(c_data_ack), .data_rdata(c_data_rdata),
        .sr(sr), .ipl_n(3'b111), .berr_n(1'b1),
        .reset_out(reset_out),
        .dbg_boundary(dbg_boundary), .dbg_next_pc(dbg_next_pc),
        .dbg_insn_start(dbg_insn_start), .dbg_insn_pc(dbg_insn_pc),
        .dbg_insn_op(dbg_insn_op), .dbg_halted(dbg_halted)
    );

    wire        wr_valid, vec_read;
    wire [23:0] wr_addr, vec_addr;
    wire [15:0] wr_data;
    wire [1:0]  wr_be;

`ifndef SHARED_WAIT
    // Separate fetch and data ports (a dual-port block RAM)
    nx68_mem_model #(.SPARSE(0), .FLAT_AW(16), .EXTRA_LATENCY(`MEM_LATENCY)) mem (
        .clk(clk), .rst_n(rst_n),
        .fetch_req(fetch_req), .fetch_addr(fetch_addr),
        .fetch_data(fetch_data), .fetch_ack(fetch_ack),
        .data_req(data_req), .data_start(data_start), .data_rw(data_rw), .data_addr(data_addr),
        .data_wdata(data_wdata), .data_size(data_size),
        .data_ack(data_ack), .data_rdata(data_rdata),
        .wr_valid(wr_valid), .wr_addr(wr_addr), .wr_data(wr_data), .wr_be(wr_be),
        .vec_read(vec_read), .vec_addr(vec_addr)
    );
    assign c_fetch_ack = fetch_ack;  assign c_fetch_data = fetch_data;
    assign c_data_ack  = data_ack;   assign c_data_rdata = data_rdata;
`else
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // One memory port shared by fetch and data, as behind a chipset bus:
    // one 16-bit access at a time, each occupying the bus for
    // SHARED_WAIT + 1 cycles; a waiting data access goes before fetches.
    // The model's storage (mem.flat) is used, its ports stay idle.
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    nx68_mem_model #(.SPARSE(0), .FLAT_AW(16), .EXTRA_LATENCY(0)) mem (
        .clk(clk), .rst_n(rst_n),
        .fetch_req(1'b0), .fetch_addr(24'd0), .fetch_data(fetch_data), .fetch_ack(fetch_ack),
        .data_req(1'b0), .data_rw(1'b1), .data_addr(24'd0), .data_wdata(16'd0), .data_size(2'd1),
        .data_ack(data_ack), .data_rdata(data_rdata),
        .wr_valid(), .wr_addr(), .wr_data(), .wr_be(), .vec_read(vec_read), .vec_addr(vec_addr)
    );

    reg        s_fack, s_dack, s_busy, s_data, d_pend;
    reg [15:0] s_fdata, s_rdata;
    reg [23:0] s_addr;
    integer    s_cnt, fq_n, k;
    reg [23:0] fq [0:7];
    reg        l_req, l_rw;
    reg [23:0] l_addr;
    reg [1:0]  l_size;
    reg        s_wr;
    reg [23:0] s_wr_addr;
    reg [15:0] s_wr_data;
    reg [1:0]  s_wr_be;

    wire new_d = data_req && (!l_req || data_addr != l_addr || data_rw != l_rw || data_size != l_size);

    function [15:0] rd16; input [23:0] a;
        rd16 = {mem.flat[{a[15:1], 1'b0}], mem.flat[{a[15:1], 1'b1}]};
    endfunction

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s_fack <= 1'b0; s_dack <= 1'b0; s_wr <= 1'b0;
            l_req <= 1'b0; l_rw <= 1'b1; l_addr <= 24'd0; l_size <= 2'd0;
            s_busy = 1'b0; d_pend = 1'b0; fq_n = 0; s_cnt = 0;
        end else begin
            s_fack <= 1'b0; s_dack <= 1'b0; s_wr <= 1'b0;
            l_req <= data_req; l_rw <= data_rw; l_addr <= data_addr; l_size <= data_size;
            if (fetch_req) begin
                if (fq_n == 8) $display("[SHARED BUS] fetch queue overflow");
                fq[fq_n] = fetch_addr; fq_n = fq_n + 1;
            end
            if (new_d) d_pend = 1'b1;
            // start the next access (data first)
            if (!s_busy && (d_pend || fq_n > 0)) begin
                s_busy = 1'b1; s_cnt = `SHARED_WAIT;
                if (d_pend) begin
                    s_data = 1'b1; s_addr = data_addr; d_pend = 1'b0;
                    if (!data_rw) begin
                        s_wr <= 1'b1; s_wr_addr <= {data_addr[23:1], 1'b0}; s_wr_data <= data_wdata;
                        s_wr_be <= (data_size == 2'b00) ? (data_addr[0] ? 2'b01 : 2'b10) : 2'b11;
                        if (data_size != 2'b00 || !data_addr[0]) mem.flat[{data_addr[15:1], 1'b0}] = data_wdata[15:8];
                        if (data_size != 2'b00 ||  data_addr[0]) mem.flat[{data_addr[15:1], 1'b1}] = data_wdata[7:0];
                    end
                end else begin
                    s_data = 1'b0; s_addr = fq[0];
                    for (k = 0; k < 7; k = k + 1) fq[k] = fq[k + 1];
                    fq_n = fq_n - 1;
                end
            end
            // complete it after SHARED_WAIT more cycles
            if (s_busy) begin
                if (s_cnt == 0) begin
                    s_busy = 1'b0;
                    if (s_data) begin s_dack <= 1'b1; s_rdata  <= rd16(s_addr); end
                    else        begin s_fack <= 1'b1; s_fdata <= rd16(s_addr); end
                end else begin
                    s_cnt = s_cnt - 1;
                end
            end
        end
    end

    assign c_fetch_ack = s_fack;  assign c_fetch_data = s_fdata;
    assign c_data_ack  = s_dack;  assign c_data_rdata = s_rdata;
    assign wr_valid = s_wr; assign wr_addr = s_wr_addr; assign wr_data = s_wr_data; assign wr_be = s_wr_be;
`endif

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Markers
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    reg [63:0] cycles, max_cycles, t0;    // 64 bits: max_cycles * NX68_SLOW
    integer    insns, i0, cur_id;
    integer    n_f, n_u, n_r, n_d;        // fetches, words used, redirects, data transactions
    integer    f0, u0, r0, d0;
    integer    s_f, s_u, s_r, s_d, s_id;  // the last region's, printed after its result
    reg        s_ok;
    reg [15:0] result_hi, done_hi;
    reg        running, done;
    reg [8*4096-1:0] image_path;   // a path of up to 4096 characters

    // Stores are held for more than one cycle; act on the first cycle only.
    reg        wr_prev;
    reg [23:0] wr_addr_prev;
    wire       wr_new = wr_valid && !(wr_prev && wr_addr_prev == wr_addr);

    always @(posedge clk) begin
        wr_prev      <= wr_valid;
        wr_addr_prev <= wr_addr;
    end

    always @(negedge clk) begin
        if (rst_n && !done) begin
            cycles = cycles + 1;
            if (dbg_insn_start) insns = insns + 1;
            if (fetch_req) n_f = n_f + 1;
            if (`NX68_CORE.q_take && `NX68_CORE.q_valid) n_u = n_u + 1;
            if (`NX68_CORE.redirect) n_r = n_r + 1;
            if (data_start) n_d = n_d + 1;

            if (wr_new) begin
                case (wr_addr[15:0])
                    16'hFF02: begin
                        cur_id  = wr_data;
                        t0      = cycles;
                        i0      = insns;
                        f0 = n_f; u0 = n_u; r0 = n_r; d0 = n_d;
                        running = 1'b1;
                    end
                    16'hFF06: begin
                        if (running) begin
                            $write("BENCH id=%0d cycles=%0d insns=%0d", wr_data, cycles - t0, insns - i0);
                            s_id = wr_data; s_f = n_f - f0; s_u = n_u - u0; s_r = n_r - r0; s_d = n_d - d0;
                            s_ok = 1'b1;
                        end
                        running = 1'b0;
                    end
                    16'hFF08: result_hi = wr_data;
                    16'hFF0A: begin
                        $display(" result=%04h%04h", result_hi, wr_data);
                        if (s_ok)
                            $display("FETCH id=%0d fetches=%0d used=%0d redirects=%0d data=%0d",
                                     s_id, s_f, s_u, s_r, s_d);
                        s_ok = 1'b0;
                    end
                    16'hFF0C: done_hi = wr_data;
                    16'hFF0E: $display("BENCH_DONE code=%04h%04h", done_hi, wr_data);
                    default: ;
                endcase
            end

            if (dbg_halted) begin
                done = 1'b1;
                $display("BENCH_END reason=halt cycles=%0d insns=%0d", cycles, insns);
            end else if (cycles >= max_cycles) begin
                done = 1'b1;
                $display("BENCH_END reason=max_cycles cycles=%0d insns=%0d", cycles, insns);
            end
        end
    end

    initial begin
        if (!$value$plusargs("IMAGE=%s", image_path)) begin
            $display("[ERROR] +IMAGE=<hex> required");
            $finish;
        end
        if (!$value$plusargs("MAX_CYCLES=%d", max_cycles)) max_cycles = 20000000;
        max_cycles = max_cycles * `NX68_SLOW;
        cycles = 0; insns = 0; t0 = 0; i0 = 0; cur_id = 0;
        n_f = 0; n_u = 0; n_r = 0; n_d = 0; f0 = 0; u0 = 0; r0 = 0; d0 = 0; s_ok = 1'b0;
        running = 1'b0; done = 1'b0; wr_prev = 1'b0;

        #1;
        $readmemh(image_path, mem.flat);   // run_bench.py pads images to 64 KB
        rst_n = 1'b0;
        repeat (4) @(posedge clk);
        #1 rst_n = 1'b1;
        wait (done);
        $finish;
    end

endmodule
