/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * File: nx68_cosim_tb.v
 * Description: Co-simulation trace testbench (core level).
 *
 * Runs a whole program image and writes one trace record per instruction
 * boundary (dbg_boundary). run_cosim.py compares the trace with the
 * reference's (musashi_tb.c), which runs the program in the same
 * environment; records never contain timing, so any difference is
 * architectural.
 *
 * Record, one line per boundary:
 *   B <n> <k> <ipc> <op> <npc> D <d0..d7> A <a0..a6> U <usp> S <ssp> SR <sr> W <writes>
 *     k      instructions started since the previous boundary (0 or 1; 0 for an
 *            exception/interrupt sequence that is not part of an instruction)
 *     ipc op address and opcode of the last instruction started
 *     npc    dbg_next_pc
 *     writes byte writes since the previous boundary as aaaa=vv, last value
 *            per address (addresses are 16-bit: the memory is 64 KB)
 *   followed by " E <n>" if the testbench signalled n bus errors since the
 *   previous boundary (the core must have taken a bus error exception),
 *   followed by " X <v> ..." if exception vectors were read since the previous
 *   boundary (vector numbers, in order; the reset vectors appear as 0 1; an
 *   interrupt's vector as its autovector, see below),
 *   followed by " V <n>" if the core broke the memory protocol n times since the
 *   previous boundary (a request changed before it was acknowledged). A core
 *   that does this is wrong even if the architectural result happens to match.
 *
 * Stimulus the program controls (so that it is independent of core timing):
 *   interrupts  a word write of 0xA50L (L = 1..6) to IRQ_CELL (0x7F10) drives
 *               IPL to level L; any other write to the cell releases it. The
 *               generator raises IPL only while the mask is 7 and lowers the
 *               mask a few instructions later, so the interrupt must be taken
 *               right after the instruction that lowers it. Level 7 is not
 *               used (the 68000 treats it as edge-triggered).
 *   bus errors  a data access whose address bits [23:20] are 0xB is answered
 *               with BERR instead of an acknowledge (MEM_LATENCY + 1 cycles
 *               after the request) and never reaches the memory, until the
 *               program writes 0xBE00 to BERR_CELL (0x7F20): from then on such
 *               accesses reach the memory like any other (reference-compatible
 *               programs, whose random pointers must not cause bus errors).
 *               A fetch there (until then) is answered with fetch_err, for a
 *               core with FETCH_BERR = 1 (programs jump there with
 *               gen_prog.py --fetch-berr), except in the first 4 bytes of
 *               each 16-byte block: the memory ignores the upper address
 *               bits, so a program can run its own code there and fault
 *               on its third word.
 * The cells (0x7F00-0x7FFF) and the stacks (0xC000-0xFFFF) are written only at
 * their exact 24-bit address; a write that reaches them through the ignored
 * upper address bits is dropped (it is still recorded in the trace).
 * The simulation ends when the core halts with IPL released (STOP), or when
 * it halts on a double bus fault; the END record gives the reason and the bus
 * errors signalled since the last boundary.
 *
 * Plusargs: +IMAGE=<hex, one byte per line> +TRACE=<file>
 *           +MAX_CYCLES=<n> +STUCK_CYCLES=<n> +MEM_SEED=<n>
 * Defines:  MEM_LATENCY=<n>  extra random wait states (default 0)
 *           NX68_WB, NX68_WB_STALL=<p>  the core under test is nx68_wb
 *                            (tb/common/nx68_dut.v)
 */

`timescale 1ns/1ps
`include "nx68_arch.vh"
`include "nx68_dut.vh"  // NX68_SLOW: cycle limits for a slower core under test

`ifndef MEM_LATENCY
`define MEM_LATENCY 0
`endif

module nx68_cosim_tb;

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
    wire        halted;   // double bus fault
    wire [31:0] dbg_next_pc, dbg_insn_pc;
    wire [15:0] dbg_insn_op;

    wire        wr_valid, vec_read;
    wire [23:0] wr_addr, vec_addr;
    wire [15:0] wr_data;
    wire [1:0]  wr_be;

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Interrupt and bus-error stimulus
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    localparam [23:0] IRQ_CELL  = 24'h007F10;
    localparam [23:0] BERR_CELL = 24'h007F20;
    reg  [2:0] irq_level;
    reg        berr_off;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            irq_level <= 3'd0;
            berr_off  <= 1'b0;
        end else begin
            if (wr_valid && wr_addr == IRQ_CELL)
                irq_level <= (wr_be == 2'b11 && wr_data[15:3] == 13'h14A0 && wr_data[2:0] != 3'd7)
                             ? wr_data[2:0] : 3'd0;
            if (wr_valid && wr_addr == BERR_CELL && wr_be == 2'b11 && wr_data == 16'hBE00)
                berr_off <= 1'b1;
        end
    end

    wire      berr_hit = data_req && !berr_off && (data_addr[23:20] == 4'hB);
    reg [3:0] berr_cnt;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)                berr_cnt <= 4'd0;
        else if (!berr_hit)        berr_cnt <= 4'd0;
        else if (berr_cnt != 4'hF) berr_cnt <= berr_cnt + 4'd1;
    end
    wire      berr_n = !(berr_hit && berr_cnt > `MEM_LATENCY);

    // Fetches in the region end with fetch_err: a flag per request, in the
    // order the memory model answers them (bit 0 the oldest)
    reg  [7:0] ferr_q;
    reg  [3:0] ferr_n;
    wire [7:0] ferr_left = fetch_ack ? ferr_q >> 1 : ferr_q;
    wire [3:0] ferr_nl   = ferr_n - {3'd0, fetch_ack};
    wire       ferr_hit  = !berr_off && (fetch_addr[23:20] == 4'hB) && (fetch_addr[3:2] != 2'b00);
    wire       fetch_err = ferr_q[0];
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ferr_q <= 8'd0;
            ferr_n <= 4'd0;
        end else begin
            ferr_q <= ferr_left | ((fetch_req && ferr_hit) ? (8'd1 << ferr_nl) : 8'd0);
            ferr_n <= ferr_nl + {3'd0, fetch_req};
        end
    end

    // the core under test: nx68_core, or nx68_wb with NX68_WB (tb/common/nx68_dut.v)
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
        .fetch_data(fetch_data), .fetch_ack(fetch_ack), .fetch_err(fetch_err),
        .data_req(data_req), .data_start(data_start), .data_rw(data_rw), .data_addr(data_addr),
        .data_wdata(data_wdata), .data_size(data_size),
        .data_ack(data_ack), .data_rdata(data_rdata),
        .sr(sr), .ipl_n(~irq_level), .berr_n(berr_n),
        .reset_out(reset_out),
        .dbg_boundary(dbg_boundary), .dbg_next_pc(dbg_next_pc),
        .dbg_insn_start(dbg_insn_start), .dbg_insn_pc(dbg_insn_pc),
        .dbg_insn_op(dbg_insn_op), .dbg_halted(dbg_halted), .halted(halted)
    );

    // 64 KB flat memory; vectors, runtime and code (below 0x6000) are read-only
    nx68_mem_model #(.SPARSE(0), .FLAT_AW(16), .EXTRA_LATENCY(`MEM_LATENCY),
                     .RO_LO(24'h000000), .RO_HI(24'h006000),
                     .CTL_LO(24'h007F00), .CTL_HI(24'h008000),
                     .STK_LO(24'h00C000), .STK_HI(24'h010000)) mem (
        .clk(clk), .rst_n(rst_n),
        .fetch_req(fetch_req), .fetch_addr(fetch_addr),
        .fetch_data(fetch_data), .fetch_ack(fetch_ack),
        .data_req(data_req && !berr_hit), .data_start(data_start && !berr_hit),
        .data_rw(data_rw), .data_addr(data_addr),
        .data_wdata(data_wdata), .data_size(data_size),
        .data_ack(data_ack), .data_rdata(data_rdata),
        .wr_valid(wr_valid), .wr_addr(wr_addr), .wr_data(wr_data), .wr_be(wr_be),
        .vec_read(vec_read), .vec_addr(vec_addr)
    );

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Byte writes since the last boundary
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    reg [7:0]  vlist   [0:15];  // exception vectors read since the boundary
    reg [7:0]  vnum;
    integer    vcount;
    integer    ecount;          // bus errors signalled since the boundary
    reg        berr_n_prev;
    reg [7:0]  wval    [0:65535];
    reg        wtouch  [0:65535];
    reg [15:0] wlist   [0:4095];
    integer    wcount;
    integer    k;

    task note_byte;
        input [15:0] a;
        input [7:0]  v;
        begin
            if (!wtouch[a]) begin
                wtouch[a] = 1'b1;
                if (wcount < 4096) wlist[wcount] = a;
                wcount = wcount + 1;
            end
            wval[a] = v;
        end
    endtask

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Trace
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    integer    tf, cycles, boundaries, since_boundary, max_cycles, stuck_cycles;
    integer    started_since;
    integer    proto_seen;
    reg [31:0] last_ipc;
    reg [15:0] last_op;
    reg [8*4096-1:0] image_path, trace_path;   // paths of up to 4096 characters
    reg        done;
    reg [8*16-1:0] reason;

    task emit_record;
        integer i;
        begin
            $fwrite(tf, "B %0d %0d %06h %04h %06h D", boundaries, started_since,
                    last_ipc[23:0], last_op, dbg_next_pc[23:0]);
            for (i = 0; i < 8; i = i + 1) $fwrite(tf, " %08h", `ARCH_D(i));
            $fwrite(tf, " A");
            for (i = 0; i < 7; i = i + 1) $fwrite(tf, " %08h", `ARCH_A(i));
            $fwrite(tf, " U %08h S %08h SR %04h W", `ARCH_USP, `ARCH_SSP, `ARCH_SR);
            if (wcount > 4096) $fwrite(tf, " OVERFLOW");
            for (i = 0; i < wcount && i < 4096; i = i + 1) begin
                $fwrite(tf, " %04h=%02h", wlist[i], wval[wlist[i]]);
                wtouch[wlist[i]] = 1'b0;
            end
            if (ecount > 0)
                $fwrite(tf, " E %0d", ecount);
            ecount = 0;
            if (vcount > 0) begin
                $fwrite(tf, " X");
                for (i = 0; i < vcount && i < 16; i = i + 1) $fwrite(tf, " %0d", vlist[i]);
            end
            vcount = 0;
            if (mem.proto_violations != proto_seen)
                $fwrite(tf, " V %0d", mem.proto_violations - proto_seen);
            proto_seen = mem.proto_violations;
            $fwrite(tf, "\n");
            wcount = 0;
        end
    endtask

    // Sample in the middle of the cycle, after the posedge has settled
    always @(negedge clk) begin
        if (rst_n && !done) begin
            cycles = cycles + 1;
            since_boundary = since_boundary + 1;

            if (wr_valid) begin
                if (wr_be[1]) note_byte(wr_addr[15:0],          wr_data[15:8]);
                if (wr_be[0]) note_byte(wr_addr[15:0] | 16'd1,  wr_data[7:0]);
            end

            if (vec_read && vec_addr[1:0] == 2'b00) begin
                // An interrupt acknowledge answered with vector 64 + 8L, or
                // with BERR (spurious interrupt, vector 24), by the 68000 bus
                // slave of nx68_dut.v: recorded as the autovector 24 + L that
                // a core without acknowledge takes (the programs point these
                // vectors at the same handler; no program raises them itself)
                vnum = vec_addr[9:2];
                if (vnum >= 8'd72 && vnum <= 8'd112 && vnum[2:0] == 3'd0)
                    vnum = 8'd24 + {5'd0, vnum[5:3]};
                else if (vnum == 8'd24)
                    vnum = 8'd24 + {5'd0, irq_level};
                if (vcount < 16) vlist[vcount] = vnum;
                vcount = vcount + 1;
            end
            if (!berr_n && berr_n_prev)  // a bus error is signalled
                ecount = ecount + 1;
            berr_n_prev = berr_n;

            // A boundary and the next instruction's start may share a cycle: the
            // boundary closes the previous unit, so it is recorded first.
            if (dbg_boundary) begin
                boundaries = boundaries + 1;
                emit_record;
                started_since  = 0;
                since_boundary = 0;
                if (dbg_halted && irq_level == 3'd0) begin
                    done = 1'b1;
                    reason = "halt";
                end
            end

            if (dbg_insn_start) begin
                started_since = started_since + 1;
                last_ipc      = dbg_insn_pc;
                last_op       = dbg_insn_op;
            end

            if (!done && halted === 1'b1) begin
                done = 1'b1;
                reason = "double_fault";
            end
            if (!done && cycles >= max_cycles) begin
                done = 1'b1;
                reason = "max_cycles";
            end
            if (!done && since_boundary >= stuck_cycles) begin
                done = 1'b1;
                reason = "stuck";
            end
        end
    end

    initial begin
        if (!$value$plusargs("IMAGE=%s", image_path)) begin
            $display("[ERROR] +IMAGE=<hex> required");
            $finish;
        end
        if (!$value$plusargs("TRACE=%s", trace_path)) trace_path = "trace.txt";
        if (!$value$plusargs("MAX_CYCLES=%d", max_cycles)) max_cycles = 3000000;
        if (!$value$plusargs("STUCK_CYCLES=%d", stuck_cycles)) stuck_cycles = 20000;
        max_cycles   = max_cycles * `NX68_SLOW;
        stuck_cycles = stuck_cycles * `NX68_SLOW;

        for (k = 0; k < 65536; k = k + 1) wtouch[k] = 1'b0;
        wcount = 0;
        vcount = 0;
        ecount = 0;
        berr_n_prev = 1'b1;
        cycles = 0;
        boundaries = 0;
        since_boundary = 0;
        started_since = 0;
        proto_seen = 0;
        last_ipc = 32'd0;
        last_op = 16'd0;
        done = 1'b0;

        #1; // after the memory model cleared itself
        $readmemh(image_path, mem.flat);
        tf = $fopen(trace_path, "w");
        if (tf == 0) begin
            $display("[ERROR] cannot open trace file");
            $finish;
        end

        rst_n = 1'b0;
        repeat (4) @(posedge clk);
        #1 rst_n = 1'b1;

        wait (done);
        $fwrite(tf, "END %0s cycles=%0d boundaries=%0d proto_violations=%0d berrs=%0d\n",
                reason, cycles, boundaries, mem.proto_violations, ecount);
        $fclose(tf);
        $display("COSIM END reason=%0s cycles=%0d boundaries=%0d proto_violations=%0d", reason, cycles, boundaries, mem.proto_violations);
        $finish;
    end

endmodule
