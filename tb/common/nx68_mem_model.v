/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * File: nx68_mem_model.v
 * Description: Behavioural memory for core-level testbenches.
 *
 * Drives nx68_core's fetch and data ports directly, with no system around the
 * core. By default the handshake is that of a block RAM:
 *   fetch: fetch_ack and fetch_data arrive one cycle after fetch_req.
 *   data : a transaction starts when data_req rises or address/rw/size change
 *          while it is held; data_ack pulses one cycle later. Read data is
 *          sampled every cycle the request is held, writes are applied every
 *          cycle the request is held (idempotent, as the TCM does).
 *
 * EXTRA_LATENCY > 0 adds a pseudo-random 0..EXTRA_LATENCY wait cycles before
 * each acknowledge. Architectural results must not depend on it; the co-sim
 * flow uses it to check exactly that.
 *
 * Storage is either sparse (associative word slots, for the single-step
 * vectors, which scatter a few words over the 24-bit space) or flat
 * (2**FLAT_AW bytes, address bits above FLAT_AW ignored).
 */

`timescale 1ns/1ps

module nx68_mem_model #(
    parameter SPARSE        = 1,
    parameter NUM_SLOTS     = 256,
    parameter FLAT_AW       = 16,
    parameter EXTRA_LATENCY = 0,
    parameter [23:0] RO_LO  = 24'h000000,   // write-protected range [RO_LO, RO_HI)
    parameter [23:0] RO_HI  = 24'h000000,   // empty by default
    parameter [23:0] CTL_LO = 24'h000000,   // control page [CTL_LO, CTL_HI): flat mode,
    parameter [23:0] CTL_HI = 24'h000000,   // writable only at its exact address
    parameter [23:0] STK_LO = 24'h000000,   // stack pages [STK_LO, STK_HI): the same rule
    parameter [23:0] STK_HI = 24'h000000
) (
    input             clk,
    input             rst_n,

    input             fetch_req,
    input      [23:0] fetch_addr,
    output reg [15:0] fetch_data,
    output reg        fetch_ack,

    input             data_req,
    input             data_start,     // the core's start pulse, checked against the rule below
                                      // (left unconnected for a core without one)
    input             data_rw,        // 1 = read
    input      [23:0] data_addr,
    input      [15:0] data_wdata,
    input      [1:0]  data_size,      // 00 = byte
    output reg        data_ack,
    output reg [15:0] data_rdata,

    // Observation, one pulse per cycle in which memory is written
    output reg        wr_valid,
    output reg [23:0] wr_addr,        // word-aligned
    output reg [15:0] wr_data,
    output reg [1:0]  wr_be,          // [1] = high byte (even address)
    // One pulse when a read transaction to the exception vector table starts
    output reg        vec_read,
    output reg [23:0] vec_addr
);

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Storage
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    reg [22:0] slot_addr  [0:NUM_SLOTS-1];
    reg [15:0] slot_data  [0:NUM_SLOTS-1];
    reg        slot_valid [0:NUM_SLOTS-1];
    reg [7:0]  flat       [0:(1 << FLAT_AW) - 1];
    integer    overflow_count;

    function [15:0] read_word;
        input [23:0] addr;
        integer i;
        reg [FLAT_AW-1:0] a;
        begin
            read_word = 16'h0000;
            if (SPARSE) begin
                for (i = 0; i < NUM_SLOTS; i = i + 1)
                    if (slot_valid[i] && slot_addr[i] == addr[23:1])
                        read_word = slot_data[i];
            end else begin
                a = {addr[FLAT_AW-1:1], 1'b0};
                read_word = {flat[a], flat[a | 1]};
            end
        end
    endfunction

    task write_word;  // be[1] = high byte
        input [23:0] addr;
        input [15:0] data;
        input [1:0]  be;
        integer i;
        reg found;
        reg [FLAT_AW-1:0] a;
        begin
            if (SPARSE) begin
                found = 1'b0;
                for (i = 0; i < NUM_SLOTS; i = i + 1)
                    if (!found && slot_valid[i] && slot_addr[i] == addr[23:1]) begin
                        found = 1'b1;
                        if (be[1]) slot_data[i][15:8] = data[15:8];
                        if (be[0]) slot_data[i][7:0]  = data[7:0];
                    end
                for (i = 0; i < NUM_SLOTS; i = i + 1)
                    if (!found && !slot_valid[i]) begin
                        found = 1'b1;
                        slot_valid[i] = 1'b1;
                        slot_addr[i]  = addr[23:1];
                        slot_data[i]  = 16'h0000;
                        if (be[1]) slot_data[i][15:8] = data[15:8];
                        if (be[0]) slot_data[i][7:0]  = data[7:0];
                    end
                if (!found) overflow_count = overflow_count + 1;
            end else begin
                a = {addr[FLAT_AW-1:1], 1'b0};
                if (be[1]) flat[a]     = data[15:8];
                if (be[0]) flat[a | 1] = data[7:0];
            end
        end
    endtask

    task clear;
        integer i;
        begin
            overflow_count = 0;
            if (SPARSE) begin
                for (i = 0; i < NUM_SLOTS; i = i + 1) slot_valid[i] = 1'b0;
            end else begin
                for (i = 0; i < (1 << FLAT_AW); i = i + 1) flat[i] = 8'h00;
            end
        end
    endtask

    initial clear;

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // In flat mode the check uses the address as stored, so a write that
    // aliases into the protected range through ignored upper bits is dropped;
    // so is a write that reaches the control page or the stack pages only
    // through such bits (a stray pointer must not change the cells or the
    // return addresses a test program runs by). The write still appears on
    // wr_valid, so a wrong address remains visible to the testbench.
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    function is_protected;
        input [23:0] addr;
        reg   [23:0] a;
        begin
            a = SPARSE ? addr : (addr & ((24'd1 << FLAT_AW) - 24'd1));
            is_protected = ((a >= RO_LO) && (a < RO_HI)) ||
                           (!SPARSE && (a != addr) && (((a >= CTL_LO) && (a < CTL_HI)) ||
                                                       ((a >= STK_LO) && (a < STK_HI))));
        end
    endfunction

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Latency
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    integer lat_seed;
    initial begin
        if (!$value$plusargs("MEM_SEED=%d", lat_seed)) lat_seed = 1;
    end

    function integer pick_latency;
        input dummy;
        begin
            if (EXTRA_LATENCY == 0) pick_latency = 0;
            else pick_latency = {$random(lat_seed)} % (EXTRA_LATENCY + 1);
        end
    endfunction

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Fetch port: pulse request, in-order responses
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // With EXTRA_LATENCY == 0 this is exactly `fetch_ack <= fetch_req`.
    localparam FQ = 8;
    reg [23:0] fq_addr [0:FQ-1];
    integer    fq_wait [0:FQ-1];
    integer    fq_head, fq_tail, fq_count;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fetch_ack <= 1'b0;
            fq_head = 0; fq_tail = 0; fq_count = 0;
        end else if (EXTRA_LATENCY == 0) begin
            fetch_ack <= fetch_req;
            if (fetch_req) fetch_data <= read_word(fetch_addr);
        end else begin
            fetch_ack <= 1'b0;
            // Enqueue first so that a zero-wait request is answered with the
            // same one-cycle latency as the EXTRA_LATENCY == 0 path.
            if (fetch_req) begin
                fq_addr[fq_tail] = fetch_addr;
                fq_wait[fq_tail] = pick_latency(0);
                fq_tail  = (fq_tail + 1) % FQ;
                fq_count = fq_count + 1;
            end
            // Answer the oldest request once its wait has elapsed (in order)
            if (fq_count > 0) begin
                if (fq_wait[fq_head] == 0) begin
                    fetch_ack  <= 1'b1;
                    fetch_data <= read_word(fq_addr[fq_head]);
                    fq_head  = (fq_head + 1) % FQ;
                    fq_count = fq_count - 1;
                end else begin
                    fq_wait[fq_head] = fq_wait[fq_head] - 1;
                end
            end
        end
    end

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Data port: level request, transaction on rise or change
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    reg        last_req, last_rw;
    reg [23:0] last_addr;
    reg [1:0]  last_size;
    integer    d_wait;
    reg        d_pending;

    wire new_data_req = data_req && (!last_req || data_addr != last_addr ||
                                     data_rw != last_rw || data_size != last_size);

    wire [1:0] write_be = (data_size == 2'b00) ? (data_addr[0] ? 2'b01 : 2'b10) : 2'b11;

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Protocol check: once a transaction has started, address, direction, size
    // and write data must stay unchanged until the cycle in which it is
    // acknowledged. A slow memory or external bus would otherwise see a
    // different access than the one the core meant. And a core's data_start
    // must be high exactly when the rule above starts a transaction.
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    reg        t_open;  // started, acknowledge not yet delivered
    reg [23:0] t_addr;
    reg        t_rw;
    reg [1:0]  t_size;
    reg [15:0] t_wdata;
    integer    proto_violations;
    initial proto_violations = 0;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            t_open <= 1'b0;
        end else begin
            if (t_open && !data_ack &&
                (!data_req || data_addr != t_addr || data_rw != t_rw || data_size != t_size ||
                 (!t_rw && data_wdata != t_wdata))) begin
                proto_violations = proto_violations + 1;
                if (proto_violations <= 5)
                    $display("[MEM PROTOCOL] t=%0t: %s %h size %0d wdata %h became req=%b %s %h size %0d wdata %h before ack",
                             $time, t_rw ? "read" : "write", t_addr, t_size, t_wdata,
                             data_req, data_rw ? "read" : "write", data_addr, data_size, data_wdata);
            end
            // The core's data_start must mark exactly the cycles the rule does
            if ((data_start === 1'b0 || data_start === 1'b1) && data_start !== new_data_req) begin
                proto_violations = proto_violations + 1;
                if (proto_violations <= 5)
                    $display("[MEM PROTOCOL] t=%0t: data_start=%b but the start rule says %b (req=%b %s %h size %0d)",
                             $time, data_start, new_data_req, data_req, data_rw ? "read" : "write",
                             data_addr, data_size);
            end
            if (new_data_req) begin
                t_open  <= 1'b1;
                t_addr  <= data_addr;
                t_rw    <= data_rw;
                t_size  <= data_size;
                t_wdata <= data_wdata;
            end else if (data_ack) begin
                t_open  <= 1'b0;
            end
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            last_req  <= 1'b0;
            last_rw   <= 1'b0;
            last_addr <= 24'd0;
            last_size <= 2'b00;
            data_ack  <= 1'b0;
            wr_valid  <= 1'b0;
            vec_read  <= 1'b0;
            d_pending = 1'b0;
            d_wait    = 0;
        end else begin
            last_req  <= data_req;
            last_rw   <= data_rw;
            last_addr <= data_addr;
            last_size <= data_size;

            wr_valid <= 1'b0;
            vec_read <= 1'b0;

            if (data_req) begin
                data_rdata <= read_word(data_addr);  // read before write
                // The TCM writes every cycle the request is held; a slow memory
                // performs each write transaction once.
                if (!data_rw && (EXTRA_LATENCY == 0 || new_data_req)) begin
                    if (!is_protected(data_addr))
                        write_word(data_addr, data_wdata, write_be);
                    wr_valid <= 1'b1;
                    wr_addr  <= {data_addr[23:1], 1'b0};
                    wr_data  <= data_wdata;
                    wr_be    <= write_be;
                end
            end

            if (new_data_req && data_rw && data_addr < 24'h000400) begin
                vec_read <= 1'b1;
                vec_addr <= data_addr;
            end

            if (EXTRA_LATENCY == 0) begin
                data_ack <= new_data_req;
            end else begin
                data_ack <= 1'b0;
                if (new_data_req) begin
                    d_pending = 1'b1;
                    d_wait    = pick_latency(0);
                end
                if (d_pending) begin
                    if (d_wait == 0) begin
                        data_ack  <= 1'b1;
                        d_pending = 1'b0;
                    end else begin
                        d_wait = d_wait - 1;
                    end
                end
            end
        end
    end

endmodule
