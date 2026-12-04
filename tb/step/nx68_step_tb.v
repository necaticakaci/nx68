/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * File: nx68_step_tb.v
 * Description: Single-step testbench (core level).
 *
 * Runs one instruction per test case from the state recorded in the
 * SingleStepTests 68000 vectors (tb/step/SingleStepTests, JSON format as Tom Harte
 * started it) and compares the architectural result. It relies only on the
 * nx68_core ports, the debug interface and nx68_arch.vh -- never on controller
 * or prefetch internals -- so it runs unchanged on any core variant.
 *
 * Per test case:
 *   * memory is loaded with the recorded RAM; the reset vectors point SSP at the
 *     recorded SSP and PC at the opcode (recorded PC - 4). The recorded prefetch
 *     words are always present in RAM at PC-4 / PC-2, so the core fetches them
 *     normally; nothing is back-door loaded into the prefetch queue.
 *   * after reset D0-D7, A0-A6, USP and SR are loaded through nx68_arch.vh.
 *   * the first dbg_insn_start must be the test instruction. The case ends at
 *     the next dbg_boundary, i.e. after the instruction and any exception it
 *     raised, but before a pending trace exception -- which is where the
 *     vectors record the final state.
 *
 * Function codes: every instruction fetch (from the SR's setup on) and data
 * access of the case is looked up among the 68000's bus cycles in the vector
 * at the same word address (fetches among its program-space reads, data
 * accesses among its reads or writes); if there are any, one must have the
 * core's function code ([FAIL][FC]). Accesses the 68000 does not make are not
 * checked. One difference is known and only counted: a word of the
 * instruction's own stream (the 32 bytes from its opcode) that the core
 * fetched ahead in the mode the instruction began in, and the 68000 reads
 * only after the instruction changed the mode (after an SR write that leaves
 * supervisor mode it fetches again as user program; TRAPV reads the next word
 * after entering supervisor mode). Fetches elsewhere, such as an exception
 * handler's, must match.
 * TAS: when the case is a TAS to memory, its read and write of the operand
 * (an address the 68000 reads and writes; the vectors list the read-modify-
 * write cycle as a read and a write) must be marked data_lock, and every
 * other data access of every case must not ([FAIL][LOCK]).
 *
 * Clock counts (NX68_PACE, nx68_legacy with PACE = 1): nx68_pace's count
 * for the case's unit must be that of tb/timing/m68k_cycles.py approx() for
 * the vector ([FAIL][TIME]; cases with an address error are not checked);
 * the cases where it is the 68000's own count are counted.
 *
 * RESET: a RESET instruction run in supervisor mode must hold reset_out high
 * for 124 cycles ([FAIL][RESET]). Not on nx68_legacy, whose oRESETn is
 * counted in 68000 clocks and checked by the 68000 bus checker.
 *
 * Comparison modes:
 *   default   strict: everything is compared, except the upper 11 bits of the
 *             group-0 special status word, which the 68000 manual leaves
 *             undefined.
 *   +LENIENT  when an exception was taken, the words at SSP+2/4/6/10/12
 *             (stacked PC, fault address, IR, whose 68000 values depend on
 *             its microcode's timing) are not compared.
 *
 * Failures are tagged by category ([FAIL][REG], [FAIL][FRAME_PC_G12], ...) and
 * counted per category at the end.
 */

`timescale 1ns/1ps
`include "nx68_arch.vh"
`include "nx68_dut.vh"  // NX68_SLOW: cycle limits for a slower core under test

module nx68_step_tb;

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Clock, DUT, memory
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    reg clk = 1'b0;
    reg rst_n = 1'b0;
    always #10 clk = ~clk;

    wire        fetch_req, fetch_ack, data_req, data_start, data_rw, data_ack;
    wire [23:0] fetch_addr, data_addr;
    wire [2:0]  fetch_fc, data_fc;
    wire        data_lock;
    wire [15:0] fetch_data, data_wdata, data_rdata, sr;
    wire [1:0]  data_size;
    wire        reset_out;
    wire        dbg_boundary, dbg_insn_start, dbg_halted;
    wire [31:0] dbg_next_pc, dbg_insn_pc;
    wire [15:0] dbg_insn_op;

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
        .fetch_data(fetch_data), .fetch_ack(fetch_ack), .fetch_err(1'b0), .fetch_fc(fetch_fc),
        .data_req(data_req), .data_start(data_start), .data_rw(data_rw), .data_addr(data_addr),
        .data_wdata(data_wdata), .data_size(data_size),
        .data_ack(data_ack), .data_rdata(data_rdata), .data_fc(data_fc), .data_lock(data_lock),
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

    nx68_mem_model #(.SPARSE(1), .NUM_SLOTS(256)) mem (
        .clk(clk), .rst_n(rst_n),
        .fetch_req(fetch_req), .fetch_addr(fetch_addr),
        .fetch_data(fetch_data), .fetch_ack(fetch_ack),
        .data_req(data_req), .data_start(data_start), .data_rw(data_rw), .data_addr(data_addr),
        .data_wdata(data_wdata), .data_size(data_size),
        .data_ack(data_ack), .data_rdata(data_rdata),
        .wr_valid(wr_valid), .wr_addr(wr_addr), .wr_data(wr_data), .wr_be(wr_be),
        .vec_read(vec_read), .vec_addr(vec_addr)
    );

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Exception observation
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    reg in_test;    // between the first instruction start and the end
    reg exc_seen;   // an exception vector was fetched
    reg exc_group0; // ... and it was bus error (2) or address error (3)

    always @(posedge clk) begin
        if (in_test && vec_read) begin
            exc_seen <= 1'b1;
            if (vec_addr == 24'h000008 || vec_addr == 24'h00000C) exc_group0 <= 1'b1;
        end
    end

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Failure trace (design-independent signals only)
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    localparam TRACE_DEPTH = 64;
    reg [31:0] tr_pc   [0:TRACE_DEPTH-1];
    reg [95:0] tr_bus  [0:TRACE_DEPTH-1];
    reg [3:0]  tr_flag [0:TRACE_DEPTH-1];
    integer    tr_ptr, tr_count, cycle;

    always @(posedge clk) begin
        if (!rst_n) begin
            tr_ptr <= 0; tr_count <= 0; cycle <= 0;
        end else begin
            cycle <= cycle + 1;
            tr_pc[tr_ptr]   <= dbg_insn_start ? dbg_insn_pc : dbg_next_pc;
            tr_flag[tr_ptr] <= {dbg_insn_start | dbg_boundary, dbg_halted, fetch_ack, data_ack};
            tr_bus[tr_ptr]  <= {fetch_req, fetch_addr, data_req, data_rw, data_size,
                                data_addr, data_wdata, 27'd0};    // 69 + 27 = 96 bits
            tr_ptr <= (tr_ptr + 1) % TRACE_DEPTH;
            if (tr_count < TRACE_DEPTH) tr_count <= tr_count + 1;
        end
    end

    task dump_trace;
        integer i, idx;
        begin
            $display("--- Post-Mortem Cycle Trace (last %0d cycles) ---", tr_count);
            for (i = 0; i < tr_count; i = i + 1) begin
                idx = (tr_count < TRACE_DEPTH) ? i : (tr_ptr + i) % TRACE_DEPTH;
                $display("[CYCLE] start|bnd=%b halt=%b pc=%h | freq=%b faddr=%h fack=%b | dreq=%b rw=%b sz=%0d daddr=%h wdata=%h dack=%b",
                         tr_flag[idx][3], tr_flag[idx][2], tr_pc[idx],
                         tr_bus[idx][95], tr_bus[idx][94:71], tr_flag[idx][1],
                         tr_bus[idx][70], tr_bus[idx][69], tr_bus[idx][68:67],
                         tr_bus[idx][66:43], tr_bus[idx][42:27], tr_flag[idx][0]);
            end
            $display("--------------------------------------------------");
        end
    endtask

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Test state
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    reg [31:0] init_r [0:16]; // D0-D7, A0-A6, USP, SSP
    reg [31:0] fin_r  [0:16];
    reg [15:0] init_sr, fin_sr, init_pf0, init_pf1;
    reg [31:0] init_pc, fin_pc;
    reg [31:0] chk_addr [0:255];
    reg [15:0] chk_val  [0:255];
    integer    init_ram_count, fin_ram_count;

    integer file, scan, batch_size, test_idx, passed, failed, i;
    integer proto0;   // the memory model's protocol violations before the case
    reg [255:0]  str, test_name;
    reg [8*4096-1:0] batch_path;   // a path of up to 4096 characters
    reg [31:0]   raddr;
    reg [15:0]   rval;

    reg lenient;
    reg mismatch;

    // Category counters (number of failing cases in which the category occurs)
    // FRAME_PC_G0 is the PC in a bus/address-error frame; FRAME_PC_G12 the PC
    // in a group 1/2 frame (TRAP, CHK, divide by zero, ...), which RTE uses.
    localparam NCAT = 17;
    localparam C_SETUP = 0, C_TIMEOUT = 1, C_REG = 2, C_SR = 3, C_PC = 4,
               C_RAM = 5, C_FRAME_PC_G0 = 6, C_FRAME_ADDR = 7, C_FRAME_IR = 8,
               C_FRAME_SR = 9, C_FRAME_SSW = 10, C_FRAME_PC_G12 = 11,
               C_PROTO = 12,      // the memory model saw a data port protocol violation
               C_FC = 13,         // a function code the 68000 does not use there
               C_LOCK = 14,       // data_lock other than on TAS's operand
               C_TIME = 15,       // nx68_pace's clock count not approx()'s
               C_RESET = 16;      // RESET's pulse on reset_out not 124 cycles
    integer cat_count [0:NCAT-1];
    reg     cat_hit   [0:NCAT-1];

    function [8*12-1:0] cat_name;
        input integer c;
        begin
            case (c)
                C_SETUP:        cat_name = "SETUP";
                C_TIMEOUT:      cat_name = "TIMEOUT";
                C_REG:          cat_name = "REG";
                C_SR:           cat_name = "SR";
                C_PC:           cat_name = "PC";
                C_RAM:          cat_name = "RAM";
                C_FRAME_PC_G0:  cat_name = "FRAME_PC_G0";
                C_FRAME_PC_G12: cat_name = "FRAME_PC_G12";
                C_FRAME_ADDR:   cat_name = "FRAME_ADDR";
                C_FRAME_IR:     cat_name = "FRAME_IR";
                C_FRAME_SR:     cat_name = "FRAME_SR";
                C_FRAME_SSW:    cat_name = "FRAME_SSW";
                C_PROTO:        cat_name = "PROTO";
                C_FC:           cat_name = "FC";
                C_LOCK:         cat_name = "LOCK";
                C_TIME:         cat_name = "TIME";
                C_RESET:        cat_name = "RESET";
                default:        cat_name = "?";
            endcase
        end
    endfunction

    task flag;
        input integer c;
        begin
            mismatch  = 1'b1;
            cat_hit[c] = 1'b1;
        end
    endtask

    task check_reg32;
        input [8*4-1:0] name;
        input [31:0] act, exp;
        begin
            if (act !== exp) begin
                $display("[FAIL][REG] %0s = 0x%h (Expected: 0x%h)", name, act, exp);
                flag(C_REG);
            end
        end
    endtask

    // Category of an expected-RAM word, given where the exception frame sits
    function integer frame_cat;
        input [31:0] addr;
        reg   [31:0] off;
        begin
            off = (addr - fin_r[16]) & 32'h00FFFFFF;
            frame_cat = C_RAM;
            if (exc_seen) begin
                if (exc_group0) begin
                    case (off)
                        0:       frame_cat = C_FRAME_SSW;
                        2, 4:    frame_cat = C_FRAME_ADDR;
                        6:       frame_cat = C_FRAME_IR;
                        8:       frame_cat = C_FRAME_SR;
                        10, 12:  frame_cat = C_FRAME_PC_G0;
                        default: frame_cat = C_RAM;
                    endcase
                end else begin
                    case (off)
                        0:       frame_cat = C_FRAME_SR;
                        2, 4:    frame_cat = C_FRAME_PC_G12;
                        default: frame_cat = C_RAM;
                    endcase
                end
            end
        end
    endfunction

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Function codes against the 68000's bus cycles
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    localparam BUS_MAX = 128;
    reg [23:0] bus_a  [0:BUS_MAX-1];
    reg [1:0]  bus_k  [0:BUS_MAX-1];  // 1 read, 2 write, 3 TAS
    reg [2:0]  bus_fc [0:BUS_MAX-1];
    integer    bus_n, fc_checked, fc_known;
    integer    cyc_68k, cyc_approx;   // the case's clocks: 68000, approx() (-1: none)
    integer    time_checked, time_exact;
    reg [7:0]  pace_cost;

    // 0: the 68000 makes no such access there; 1: one with this function
    // code; 2: only with others
    function [1:0] fc_match;
        input [23:0] a;
        input        fetch, rd;
        input [2:0]  fc;
        integer      k;
        reg          any, same;
        begin
            any  = 1'b0;
            same = 1'b0;
            for (k = 0; k < bus_n; k = k + 1)
                if (bus_a[k][23:1] == a[23:1] &&
                    (fetch ? (bus_k[k] == 2'd1 && bus_fc[k][1]) :
                             (rd ? bus_k[k] != 2'd2 : bus_k[k] != 2'd1))) begin
                    any = 1'b1;
                    if (bus_fc[k] == fc) same = 1'b1;
                end
            fc_match = !any ? 2'd0 : same ? 2'd1 : 2'd2;
        end
    endfunction

    // the case is a TAS to memory (not ILLEGAL, 0x4AFC) and the 68000 reads and
    // writes the word address: TAS's operand
    function tas_at;
        input [23:0] a;
        integer      k;
        reg          rd, wr;
        begin
            rd = 1'b0;
            wr = 1'b0;
            for (k = 0; k < bus_n; k = k + 1)
                if (bus_a[k][23:1] == a[23:1]) begin
                    if (bus_k[k] != 2'd2) rd = 1'b1;
                    if (bus_k[k] != 2'd1) wr = 1'b1;
                end
            tas_at = (init_pf0[15:6] == 10'b0100101011) && (init_pf0 != 16'h4AFC) &&
                     (init_pf0[5:3] >= 3'd2) && rd && wr;
        end
    endfunction

    task fc_check;
        input [23:0] a;
        input        fetch, rd;
        input [2:0]  fc;
        reg   [1:0]  m;
        begin
            m = fc_match(a, fetch, rd, fc);
            if (m != 2'd0) fc_checked = fc_checked + 1;
            if (m == 2'd2) begin
                if (fetch && fc[2] == init_sr[13] && a - (init_pc[23:0] - 24'd4) < 24'd32 &&
                    fc_match(a, 1'b1, 1'b1, {!fc[2], fc[1:0]}) == 2'd1) begin
                    fc_known = fc_known + 1;
                end else begin
                    $display("[FAIL][FC] %0s at %h: FC %0d, not one of the 68000's there",
                             fetch ? "fetch" : rd ? "read" : "write", a, fc);
                    flag(C_FC);
                end
            end
        end
    endtask

    // Fetches from the SR's setup after reset on (the words after the
    // instruction are fetched before it starts), data accesses of the
    // instruction. nx68_wb has no function codes: X.
    reg fc_fetch_on;
    reg fc_reset; // after reset, before the first fetch

    always @(posedge clk)
        fc_reset <= !rst_n || (fc_reset && !fetch_req);

    // the length of the last pulse on reset_out, in cycles (RESET check)
    integer rst_run, rst_pulse;
    initial begin
        rst_run   = 0;
        rst_pulse = 0;
    end
    always @(posedge clk) begin
        if (reset_out === 1'b1) begin
            rst_run = rst_run + 1;
        end else if (rst_run != 0) begin
            rst_pulse = rst_run;
            rst_run   = 0;
        end
    end

    always @(posedge clk) begin
        if (fc_fetch_on && fetch_req && ^fetch_fc !== 1'bx)
            fc_check(fetch_addr, 1'b1, 1'b1, fetch_fc);
        if (in_test && data_start && ^data_fc !== 1'bx)
            fc_check(data_addr, 1'b0, data_rw, data_fc);
        if (in_test && data_start && data_lock !== 1'bx && fc_match(data_addr, 1'b0, data_rw, data_fc) != 2'd0 &&
            data_lock != tas_at(data_addr)) begin
            $display("[FAIL][LOCK] %0s at %h: data_lock %b, %0s", data_rw ? "read" : "write",
                     data_addr, data_lock, tas_at(data_addr) ? "TAS's operand" : "not TAS's operand");
            flag(C_LOCK);
        end
        // the reset vectors (the reads before the first fetch) are read in
        // supervisor program space
        if (fc_reset && data_start && ^data_fc !== 1'bx && data_fc != 3'b110) begin
            $display("[FAIL][FC] reset vector read at %h: FC %0d, not 6", data_addr, data_fc);
            flag(C_FC);
        end
    end

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Runner
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    integer cyc, c;
    reg     done_halt, done_next, started;
    reg [15:0] act_ram, mask;
    reg [31:0] off;

    initial begin
        in_test = 1'b0;
        fc_fetch_on = 1'b0;
        fc_checked = 0;
        fc_known   = 0;
        time_checked = 0;
        time_exact   = 0;
        lenient = $test$plusargs("LENIENT");
        for (c = 0; c < NCAT; c = c + 1) cat_count[c] = 0;

        $display("==================================================");
        $display("  NX68 Single-Step Verification (%0s mode)", lenient ? "lenient" : "strict");
        $display("==================================================");

        if (!$value$plusargs("BATCH_FILE=%s", batch_path)) batch_path = "test_cases_batch.txt";
        file = $fopen(batch_path, "r");
        if (file == 0) begin
            $display("[ERROR] Could not open batch file");
            $finish;
        end
        scan = $fscanf(file, "%s %d", str, batch_size);
        if (str != "BATCH_SIZE") begin
            $display("[ERROR] Invalid batch file format. Expected BATCH_SIZE.");
            $finish;
        end
        $display("Loaded %0d test cases from batch file.", batch_size);

        passed = 0;
        failed = 0;

        for (test_idx = 1; test_idx <= batch_size; test_idx = test_idx + 1) begin
            // xxxxxxxxxxxxxxxx read the case xxxxxxxxxxxxxxxx
            scan = $fscanf(file, "%s %s", str, test_name);
            scan = $fscanf(file, "%s", str);
            for (i = 0; i < 17; i = i + 1) scan = $fscanf(file, "%h", init_r[i]);
            scan = $fscanf(file, "%h %h %h %h", init_sr, init_pc, init_pf0, init_pf1);

            mem.clear;
            scan = $fscanf(file, "%s %d", str, init_ram_count);
            for (i = 0; i < init_ram_count; i = i + 1) begin
                scan = $fscanf(file, "%h %h", raddr, rval);
                mem.write_word(raddr[23:0], rval, 2'b11);
            end

            scan = $fscanf(file, "%s", str);
            for (i = 0; i < 17; i = i + 1) scan = $fscanf(file, "%h", fin_r[i]);
            scan = $fscanf(file, "%h %h", fin_sr, fin_pc);

            scan = $fscanf(file, "%s %d", str, fin_ram_count);
            for (i = 0; i < fin_ram_count; i = i + 1)
                scan = $fscanf(file, "%h %h", chk_addr[i], chk_val[i]);

            scan = $fscanf(file, "%s %d", str, bus_n);
            if (str != "BUS" || bus_n > BUS_MAX) begin
                $display("[ERROR] Batch file without the 68000's bus cycles (BUS), or too many");
                $finish;
            end
            for (i = 0; i < bus_n; i = i + 1)
                scan = $fscanf(file, "%h %d %d", bus_a[i], bus_k[i], bus_fc[i]);
            scan = $fscanf(file, "%s %d %d", str, cyc_68k, cyc_approx);
            if (str != "CYC") begin
                $display("[ERROR] Batch file without the clock counts (CYC)");
                $finish;
            end

            // Reset vectors: SSP, and PC pointing at the opcode
            mem.write_word(24'h000000, init_r[16][31:16], 2'b11);
            mem.write_word(24'h000002, init_r[16][15:0],  2'b11);
            mem.write_word(24'h000004, (init_pc - 32'd4) >> 16, 2'b11);
            mem.write_word(24'h000006, (init_pc - 32'd4),       2'b11);

            // xxxxxxxxxxxxxxxx run xxxxxxxxxxxxxxxx
            mismatch = 1'b0;
            proto0 = mem.proto_violations;
            for (c = 0; c < NCAT; c = c + 1) cat_hit[c] = 1'b0;
            exc_seen   = 1'b0;
            exc_group0 = 1'b0;
            in_test    = 1'b0;

            rst_n = 1'b0;
            @(posedge clk); #1;
            rst_n = 1'b1;
            #1;
            for (i = 0; i < 8; i = i + 1) `ARCH_SET_D(i, init_r[i]);
            for (i = 0; i < 7; i = i + 1) `ARCH_SET_A(i, init_r[8 + i]);
            `ARCH_USP = init_r[15];
            `ARCH_SR  = init_sr;
            fc_fetch_on = 1'b1;

            // Wait for the test instruction to begin
            started = 1'b0;
            cyc = 0;
            while (!started && cyc < 200 * `NX68_SLOW) begin
                @(negedge clk);
                cyc = cyc + 1;
                if (dbg_insn_start) started = 1'b1;
            end
            if (!started || dbg_insn_pc !== init_pc - 32'd4 || dbg_insn_op !== init_pf0) begin
                $display("[FAIL][SETUP] first instruction: started=%b pc=%h op=%h (expected pc=%h op=%h)",
                         started, dbg_insn_pc, dbg_insn_op, init_pc - 32'd4, init_pf0);
                flag(C_SETUP);
                fc_fetch_on = 1'b0;
            end else begin
                in_test = 1'b1;
                // Run to the next instruction boundary. Trace and interrupt
                // exceptions are taken after it, as the vectors record the state.
                done_next = 1'b0;
                pace_cost = 8'bx;
                rst_pulse = 0;
                done_halt = 1'b0;
                cyc = 0;
                while (!done_next && !done_halt && cyc < 400 * `NX68_SLOW) begin
                    @(negedge clk);
                    cyc = cyc + 1;
                    if (dbg_boundary) begin
                        if (dbg_halted) done_halt = 1'b1;
                        else            done_next = 1'b1;
`ifdef NX68_PACE
                        pace_cost = dut.u_leg.g_pace.cost;
`endif
                    end
                end
                in_test     = 1'b0;
                fc_fetch_on = 1'b0;

                if (!done_next && !done_halt) begin
                    $display("[FAIL][TIMEOUT] no instruction boundary within %0d cycles (next_pc=%h)", 400 * `NX68_SLOW, dbg_next_pc);
                    flag(C_TIMEOUT);
                end else begin
                    // Registers
                    check_reg32("D0",  `ARCH_D(0), fin_r[0]);
                    check_reg32("D1",  `ARCH_D(1), fin_r[1]);
                    check_reg32("D2",  `ARCH_D(2), fin_r[2]);
                    check_reg32("D3",  `ARCH_D(3), fin_r[3]);
                    check_reg32("D4",  `ARCH_D(4), fin_r[4]);
                    check_reg32("D5",  `ARCH_D(5), fin_r[5]);
                    check_reg32("D6",  `ARCH_D(6), fin_r[6]);
                    check_reg32("D7",  `ARCH_D(7), fin_r[7]);
                    check_reg32("A0",  `ARCH_A(0), fin_r[8]);
                    check_reg32("A1",  `ARCH_A(1), fin_r[9]);
                    check_reg32("A2",  `ARCH_A(2), fin_r[10]);
                    check_reg32("A3",  `ARCH_A(3), fin_r[11]);
                    check_reg32("A4",  `ARCH_A(4), fin_r[12]);
                    check_reg32("A5",  `ARCH_A(5), fin_r[13]);
                    check_reg32("A6",  `ARCH_A(6), fin_r[14]);
                    check_reg32("USP", `ARCH_USP,  fin_r[15]);
                    check_reg32("SSP", `ARCH_SSP,  fin_r[16]);

                    if (`ARCH_SR !== fin_sr) begin
                        $display("[FAIL][SR] SR  = 0x%h (Expected: 0x%h)", `ARCH_SR, fin_sr);
                        flag(C_SR);
                    end

                    // PC: the vectors record PC past the two prefetch words, except
                    // after STOP, where it is the resume address itself.
                    if (done_halt ? (dbg_next_pc !== fin_pc) : (dbg_next_pc !== fin_pc - 32'd4)) begin
                        $display("[FAIL][PC] PC  = 0x%h (Expected: 0x%h)",
                                 dbg_next_pc, done_halt ? fin_pc : fin_pc - 32'd4);
                        flag(C_PC);
                    end

                    // Memory
                    for (i = 0; i < fin_ram_count; i = i + 1) begin
                        act_ram = mem.read_word(chk_addr[i][23:0]);
                        c = frame_cat(chk_addr[i]);
                        off = (chk_addr[i] - fin_r[16]) & 32'h00FFFFFF;
                        mask = (c == C_FRAME_SSW) ? 16'h001F : 16'hFFFF;
                        if (lenient && exc_seen &&
                            (off == 2 || off == 4 || off == 6 || off == 10 || off == 12)) begin
                            // original testbench did not compare these words
                        end else if ((act_ram & mask) !== (chk_val[i] & mask)) begin
                            $display("[FAIL][%0s] Mem[0x%h] = 0x%h (Expected: 0x%h)",
                                     cat_name(c), chk_addr[i], act_ram, chk_val[i]);
                            flag(c);
                        end
                    end

`ifdef NX68_PACE
                    if (cyc_approx >= 0) begin
                        time_checked = time_checked + 1;
                        if (pace_cost === cyc_68k[7:0] && cyc_68k < 256) time_exact = time_exact + 1;
                        if (pace_cost !== cyc_approx[7:0] || cyc_approx > 255) begin
                            $display("[FAIL][TIME] nx68_pace %0d clocks, approx() %0d (68000 %0d)",
                                     pace_cost, cyc_approx, cyc_68k);
                            flag(C_TIME);
                        end
                    end
`endif
`ifndef NX68_LEGACY
                    // RESET in supervisor mode: the pulse ends with the
                    // instruction; wait for it to fall, then check its length
                    if (init_pf0 == 16'h4E70 && init_sr[13]) begin
                        c = 0;
                        while (reset_out !== 1'b0 && c < 8) begin
                            @(negedge clk);
                            c = c + 1;
                        end
                        @(negedge clk);
                        if (rst_pulse !== 124) begin
                            $display("[FAIL][RESET] reset_out high for %0d cycles (Expected: 124)", rst_pulse);
                            flag(C_RESET);
                        end
                    end
`endif
                    if (mem.overflow_count != 0) begin
                        $display("[FAIL][SETUP] sparse memory overflow (%0d writes lost)", mem.overflow_count);
                        flag(C_SETUP);
                    end
                end
            end

            if (mem.proto_violations != proto0) begin
                $display("[FAIL][PROTO] %0d data port protocol violations", mem.proto_violations - proto0);
                flag(C_PROTO);
            end

            if (mismatch) begin
                $display("[FAIL] Test case '%0s' (index %0d) failed state comparison.", test_name, test_idx);
                for (c = 0; c < NCAT; c = c + 1)
                    if (cat_hit[c]) cat_count[c] = cat_count[c] + 1;
                dump_trace;
                failed = failed + 1;
`ifndef CONTINUE_ON_FAIL
                $finish;
`endif
            end else begin
                passed = passed + 1;
            end
        end

        $display("--------------------------------------------------");
        $display("  STEP VERIFICATION COMPLETED (%0s mode)", lenient ? "lenient" : "strict");
        $display("  Passed Cases: %0d", passed);
        $display("  Failed Cases: %0d", failed);
        for (c = 0; c < NCAT; c = c + 1)
            if (cat_count[c] != 0) $display("  CATEGORY %0s %0d", cat_name(c), cat_count[c]);
        $display("  FC: %0d accesses checked; %0d fetches before a change of mode (known)",
                 fc_checked, fc_known);
`ifdef NX68_PACE
        $display("  TIME: %0d clock counts checked; %0d the 68000's", time_checked, time_exact);
`endif
        if (failed == 0) $display("  >>> ALL %0d TEST CASES PASSED SUCCESSFULLY <<<", passed);
        $display("==================================================");
        $fclose(file);
        $finish;
    end

endmodule
