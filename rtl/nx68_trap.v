/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: CERN-OHL-W-2.0 OR GPL-2.0-or-later
 *
 * File: nx68_trap.v
 * Description: Exception engine: writes exception frames (3 words for group 1
 *              and 2, 7 words for group 0), reads the vector, pops SR and PC
 *              for RTE and RTR, and drives the reset output for the RESET
 *              instruction. Uses the data port while busy; the execute stage
 *              multiplexes it.
 *
 * Exception: SP-2..SP-6 receive PC and SR (a group-0 frame then adds IR, the
 * fault address and the special status word down to SP-14), SSP is written,
 * and the vector's two words give the new PC; the new SR has S set, T clear
 * and, for an interrupt, the mask of its level. RTE/RTR pop SR (RTR keeps
 * SR[15:5]) and PC at SP and write SP + 6.
 *
 * A bus error on one of its accesses (a frame word, a vector word, a word RTE
 * or RTR pops), or an odd stack pointer at the start, ends the sequence at
 * once with fault (the execute stage decides: a bus error exception, or a
 * halt on a double bus fault).
 *
 * With IACK = 1 an interrupt first reads its vector number in an interrupt
 * acknowledge: a word read in CPU space at 0xFFFFF0 + 2 x level, whose low
 * byte is the vector; a bus error instead of the acknowledge makes it a
 * spurious interrupt (vector 24). With IACK = 0 the vector is the
 * autovector the execute stage gives, without that access.
 *
 * ea is always the address of the word being accessed; one adder moves it
 * to the next word (+2 or -2/-4 through the frame) and computes the final SP.
 * Accesses are words; the SP written is A7 of the current mode (SSP during an
 * exception).
 */

module nx68_trap #(
    parameter IACK = 0             // 1: interrupts read their vector
) (
    input             clk,
    input             rst_n,

    // Start
    input             start_exc,   // exception sequence
    input             start_rte,   // RTE or RTR
    input             start_reset, // RESET instruction
    input             rtr,         // RTR: only the CCR comes from the stack

    input      [31:0] sp,          // stack pointer: SSP for an exception, SP for RTE/RTR

    // Exception frame
    input      [7:0]  vec,         // vector number (the autovector for an interrupt)
    input             irq,         // the exception is an interrupt
    input      [2:0]  lvl,         // of this level
    input      [31:0] ret_pc,      // PC to stack
    input      [15:0] sr,          // SR to stack
    input      [15:0] ir,          // opcode (group 0)
    input      [31:0] fa,          // fault address (group 0)
    input             fa_rw,       // faulted access: 1 read, 0 write
    input             fa_in,       // faulted access: instruction
    input      [2:0]  fa_fc,       // faulted access: function code
    input             group0,      // 7-word frame

    // Stack pointer write
    output reg        sp_we,
    output     [31:0] sp_wd,

    // Data port
    output reg        mem_req,
    output reg        mem_rw,      // 1: read, 0: write
    output reg [23:0] mem_addr,
    output reg [15:0] mem_wdata,
    output            mem_start,   // an access starts this cycle
    input             mem_ack,
    input      [15:0] mem_rdata,
    input             mem_berr,    // bus error instead of mem_ack
    output            mem_iack,    // the access is an interrupt acknowledge (CPU space)
    output            fault,       // the sequence ends: a bus error on its access, or
    output            fault_odd,   // an odd stack pointer (no access made)

    // Results
    output reg        done,        // sequence finished (one cycle)
    output     [31:0] new_pc,
    output reg        new_pc_we,
    output     [15:0] new_sr,
    output reg        new_sr_we,
    output reg        reset_out,   // drive the reset output (RESET instruction, 124 cycles)
    output reg        busy         // a sequence runs (the data port is the engine's)
);

    localparam [3:0]
        T_IDLE    = 4'd0,
        T_START   = 4'd1,
        T_PC_H    = 4'd2,
        T_PC_L    = 4'd3,
        T_SR      = 4'd4,
        T_IR      = 4'd5,
        T_FA_H    = 4'd6,
        T_FA_L    = 4'd7,
        T_SSW     = 4'd8,
        T_VEC_H   = 4'd9,
        T_VEC_L   = 4'd10,
        T_POP_SR  = 4'd11,
        T_POP_PCH = 4'd12,
        T_POP_PCL = 4'd13,
        T_RESET   = 4'd14,
        T_IACK    = 4'd15;

    reg [3:0]  st, st_n;
    reg        entered;  // st changed at the last clock edge
    reg [15:0] npc_h;    // high word of the new PC (vector or stack)
    reg [15:0] nsr;      // SR popped by RTE/RTR
    reg [31:0] ea;       // address of the word being accessed
    reg [7:0]  rcnt;     // RESET: cycles
    reg [7:0]  ivec;     // vector number read by the interrupt acknowledge

    wire iack = (IACK != 0) && irq;

    // An access other than the acknowledge (where a bus error means a spurious
    // interrupt) that ends in a bus error, or an odd stack pointer
    wire       odd       = (st == T_IDLE) && (start_exc || start_rte) && sp[0];
    wire       berr_f    = mem_req && mem_berr && (st != T_IACK);
    assign     fault     = berr_f || odd;
    assign     fault_odd = odd;
    wire [7:0] vec_ex    = iack ? ivec : vec;

    // One adder: the start address from sp, then the step to the next word
    reg [31:0] step;
    always @(*) begin
        case (st)
            T_IDLE:        step = start_exc ? -32'd4 : 32'd0; // SP - 4, or SP for RTE
            T_PC_L, T_IR,
            T_FA_L:        step = -32'd4;
            T_SR:          step = -32'd2;
            default:       step = 32'd2; // PC_H, FA_H, pops
        endcase
    end
    wire [31:0] ea_next = ((st == T_IDLE) ? sp : ea) + step;

    // SSP after a frame is ea; SP after RTE/RTR is the word after the PC
    assign sp_wd  = (st == T_POP_PCL) ? ea_next : ea;

    // Each state that accesses memory makes one access and is left on its
    // acknowledge, so an access starts in the first cycle of such a state
    assign mem_start = mem_req && entered;
    assign new_pc    = {npc_h, mem_rdata};
    assign new_sr    = (st == T_VEC_L) ?
                       {1'b0, 1'b0, 1'b1, sr[12:11], irq ? lvl : sr[10:8], sr[7:0]} :
                       rtr ? {sr[15:5], nsr[4:0]} : nsr;
    assign mem_iack  = (st == T_IACK);

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Registers
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st        <= T_IDLE;
            entered   <= 1'b0;
            busy      <= 1'b0;
            npc_h     <= 16'd0;
            nsr       <= 16'd0;
            ivec      <= 8'd0;
            ea        <= 32'd0;
            rcnt      <= 8'd0;
            reset_out <= 1'b0;
        end else begin
            st      <= st_n;
            entered <= (st_n != st);
            busy    <= (st_n != T_IDLE);

            if (st == T_IDLE && (start_exc || start_rte) && !odd) ea <= ea_next;
            if (mem_ack && (st == T_PC_H || st == T_PC_L || (st == T_SR && group0) ||
                            st == T_IR || st == T_FA_H || st == T_FA_L ||
                            st == T_POP_SR || st == T_POP_PCH))
                ea <= ea_next;
            if (mem_ack && (st == T_VEC_H || st == T_POP_PCH)) npc_h <= mem_rdata;
            if (mem_ack && st == T_POP_SR) nsr <= mem_rdata;
            if (st == T_IACK && (mem_ack || mem_berr))
                ivec <= mem_berr ? 8'd24 : mem_rdata[7:0]; // spurious interrupt: 24

            if (st == T_IDLE && !start_exc && !start_rte && start_reset) begin
                rcnt      <= 8'd0;
                reset_out <= 1'b1;
            end else if (st == T_RESET) begin
                if (rcnt < 8'd123) begin
                    rcnt      <= rcnt + 8'd1;
                    reset_out <= 1'b1;
                end else begin
                    reset_out <= 1'b0;
                    rcnt      <= 8'd0;
                end
            end
        end
    end

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Next state
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    always @(*) begin
        st_n = st;
        case (st)
            T_IDLE: begin
                if (odd)              st_n = T_IDLE;
                else if (start_exc)   st_n = T_START;
                else if (start_rte)   st_n = T_POP_SR;
                else if (start_reset) st_n = T_RESET;
            end

            T_START:   st_n = iack    ? T_IACK    : T_PC_H;
            T_IACK:    st_n = (mem_ack || mem_berr) ? T_PC_H : T_IACK;
            T_PC_H:    st_n = mem_ack ? T_PC_L    : T_PC_H;
            T_PC_L:    st_n = mem_ack ? T_SR      : T_PC_L;
            T_SR:      if (mem_ack) st_n = group0 ? T_IR : T_VEC_H;
            T_IR:      st_n = mem_ack ? T_FA_H    : T_IR;
            T_FA_H:    st_n = mem_ack ? T_FA_L    : T_FA_H;
            T_FA_L:    st_n = mem_ack ? T_SSW     : T_FA_L;
            T_SSW:     st_n = mem_ack ? T_VEC_H   : T_SSW;
            T_VEC_H:   st_n = mem_ack ? T_VEC_L   : T_VEC_H;
            T_VEC_L:   st_n = mem_ack ? T_IDLE    : T_VEC_L;

            T_POP_SR:  st_n = mem_ack ? T_POP_PCH : T_POP_SR;
            T_POP_PCH: st_n = mem_ack ? T_POP_PCL : T_POP_PCH;
            T_POP_PCL: st_n = mem_ack ? T_IDLE    : T_POP_PCL;

            T_RESET:   if (rcnt >= 8'd123) st_n = T_IDLE;

            default:   st_n = T_IDLE;
        endcase
        if (berr_f) st_n = T_IDLE;
    end

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Outputs
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    always @(*) begin
        mem_req   = 1'b0;
        mem_rw    = 1'b1;
        mem_addr  = ea[23:0];
        mem_wdata = 16'h0000;
        sp_we     = 1'b0;
        done      = 1'b0;
        new_pc_we = 1'b0;
        new_sr_we = 1'b0;

        case (st)
            T_PC_H:  begin mem_req = 1'b1; mem_rw = 1'b0; mem_wdata = ret_pc[31:16]; end
            T_PC_L:  begin mem_req = 1'b1; mem_rw = 1'b0; mem_wdata = ret_pc[15:0]; end
            T_SR:    begin mem_req = 1'b1; mem_rw = 1'b0; mem_wdata = sr; sp_we = mem_ack && !group0; end
            T_IR:    begin mem_req = 1'b1; mem_rw = 1'b0; mem_wdata = ir; end
            T_FA_H:  begin mem_req = 1'b1; mem_rw = 1'b0; mem_wdata = fa[31:16]; end
            T_FA_L:  begin mem_req = 1'b1; mem_rw = 1'b0; mem_wdata = fa[15:0]; end
            T_SSW:   begin mem_req = 1'b1; mem_rw = 1'b0; mem_wdata = {ir[15:5], fa_rw, fa_in, fa_fc};
                           sp_we = mem_ack; end
            T_IACK:  begin mem_req = 1'b1; mem_rw = 1'b1; mem_addr  = {20'hFFFFF, lvl, 1'b0}; end
            T_VEC_H: begin mem_req = 1'b1; mem_rw = 1'b1; mem_addr  = {14'd0, vec_ex, 2'b00}; end
            T_VEC_L: begin
                mem_req = 1'b1; mem_rw = 1'b1; mem_addr = {14'd0, vec_ex, 2'b10};
                done = mem_ack; new_pc_we = mem_ack; new_sr_we = mem_ack;
            end
            T_POP_SR, T_POP_PCH: begin mem_req = 1'b1; mem_rw = 1'b1; end
            T_POP_PCL: begin
                mem_req = 1'b1; mem_rw = 1'b1;
                done = mem_ack; new_pc_we = mem_ack; new_sr_we = mem_ack; sp_we = mem_ack;
            end
            T_RESET: done = (rcnt >= 8'd123);
            default: ;
        endcase
    end

endmodule
