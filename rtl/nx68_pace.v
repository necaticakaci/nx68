/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: CERN-OHL-W-2.0 OR GPL-2.0-or-later
 *
 * File: nx68_pace.v
 * Description: the 68000's clock count of each unit of work nx68 core
 *              finishes, for nx68_legacy's approximate 68000 speed.
 *
 * A unit is what the core's debug interface ends with dbg_boundary: an
 * instruction with any exception it raised itself, or an exception sequence
 * alone (an interrupt, a trace). Of an instruction the module knows what
 * nx68_legacy sees: the opcode, the S bit it began with, whether its next
 * PC is the sequential one, and how many data words it moved; not its
 * extension words or operands. Its count is the 68000's where these
 * suffice, else a mean:
 *   shift or rotate by a count in a register   as by 8
 *   MULU, MULS                                 54 plus the operand's EA
 *   DIVU 116, DIVS 139, CHK trapping 39        plus the operand's EA
 *   Scc Dn 5; DBcc not taken 13 (DBT 12, DBF 14)
 *   BCHG, BCLR, BSET on Dn                     1 more (2 for bits 16-31)
 * The next PC tells a taken Bcc or DBcc, and a trap of CHK, TRAPV, DIVU or
 * DIVS; the data words give MOVEM's count (4 clocks a word). A privileged
 * instruction in user mode takes 34, and so does an encoding not known here
 * (illegal). An exception sequence alone takes 44 after an interrupt
 * acknowledge cycle, else 34 (a trace; an interrupt with IACK = 0). A unit
 * with a bus error on a data access takes 50 more. Address errors are not
 * seen: the instruction's own count. tb/timing/m68k_cycles.py, approx(),
 * is the reference; the single-step testbench checks this module against
 * it and counts the cases that get the 68000's own count.
 */

module nx68_pace (
    input             clk,
    input             rst,

    // nx68_core's debug interface, S, and its data requests
    input             insn_start,
    input      [15:0] insn_op,
    input      [23:0] insn_pc,
    input             s,
    input             boundary,
    input      [23:0] next_pc,
    input             data_start,
    input             iack,         // with data_start: an interrupt acknowledge
    input             berr,         // a data access ended with a bus error
    input             stopped,      // STOP: the core waits for an interrupt

    // the 68000 bus
    input             tick,         // a 68000 clock begins (enPhi1)
    input             wait_st,      // in a wait state of a bus cycle
    input             bus_away,     // with a bus cycle waiting for a bus it does not have

    output     [7:0]  cost,         // the unit's 68000 clocks, with boundary
    output            hold          // no new bus cycle may begin
);

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // The unit being executed
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    reg         u_insn;         // an instruction began since the last boundary
    reg  [15:0] u_op;
    reg         u_s;
    reg  [23:0] u_seq;          // its sequential next PC
    reg  [5:0]  u_nd;           // data words it requested (saturates)
    reg         u_iack, u_berr;

    // The length of the instructions whose next PC tells something: Bcc, DBcc,
    // TRAPV, and CHK, DIVU, DIVS with a word operand
    // verilator lint_off UNUSEDSIGNAL
    function [2:0] seq_len;
        input [15:0] op;
        begin
            if (op[15:12] == 4'h6) begin
                seq_len = (op[7:0] == 8'd0) ? 3'd4 : 3'd2;
            end else if (op[15:12] == 4'h5 || op == 16'h4E76) begin
                seq_len = (op == 16'h4E76) ? 3'd2 : 3'd4;
            end else if (op[5:3] == 3'd5 || op[5:3] == 3'd6 ||
                    (op[5:3] == 3'd7 && op[2:0] != 3'd1 && op[2:0] <= 3'd4)) begin
                seq_len = 3'd4;
            end else if (op[5:3] == 3'd7 && op[2:0] == 3'd1) begin
                seq_len = 3'd6;
            end else begin
                seq_len = 3'd2;
            end
        end
    endfunction
    // verilator lint_on UNUSEDSIGNAL

    wire unit_new = insn_start; // may come with the boundary before it

    // The data requests are counted a cycle late, from registers: data_start
    // comes late in the core's cycle. A unit's last request is at least two
    // cycles before its boundary (its answer comes after it, the boundary
    // after that), so the count is complete when the unit ends.
    reg ds_q, iack_q;

    always @(posedge clk) begin
        if (rst) begin
            ds_q   <= 1'b0;
            iack_q <= 1'b0;
            u_insn <= 1'b0;
            u_op   <= 16'd0;
            u_s    <= 1'b1;
            u_seq  <= 24'd0;
            u_nd   <= 6'd0;
            u_iack <= 1'b0;
            u_berr <= 1'b0;
        end else begin
            ds_q   <= data_start;
            iack_q <= data_start && iack;
            if (unit_new) begin
                u_insn <= 1'b1;
                u_op   <= insn_op;
                u_s    <= s;
                u_seq  <= insn_pc + {21'd0, seq_len(insn_op)};
            end else if (boundary)
                u_insn <= 1'b0;
            if (unit_new || boundary) begin
                u_nd   <= {5'd0, ds_q};
                u_iack <= iack_q;
                u_berr <= berr;
            end else begin
                if (ds_q && u_nd != 6'd63) begin
                    u_nd <= u_nd + 6'd1;
                end if (iack_q) begin
                    u_iack <= 1'b1;
                end if (berr) begin
                    u_berr <= 1'b1;
                end
            end
        end
    end

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Clock counts
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Effective address calculation, byte or word; a long adds 4 in memory
    // verilator lint_off UNUSEDSIGNAL
    function [7:0] ea_bw;
        input [2:0] m, r;
        begin
            case (m)
                3'd0, 3'd1: ea_bw = 8'd0;
                3'd2, 3'd3: ea_bw = 8'd4;
                3'd4:       ea_bw = 8'd6;
                3'd5:       ea_bw = 8'd8;
                3'd6:       ea_bw = 8'd10;
                default:
                    case (r)
                        3'd0:    ea_bw = 8'd8;  // abs.W
                        3'd1:    ea_bw = 8'd12; // abs.L
                        3'd2:    ea_bw = 8'd8;  // d16(PC)
                        3'd3:    ea_bw = 8'd10; // d8(PC,Xn)
                        3'd4:    ea_bw = 8'd4;  // #imm
                        default: ea_bw = 8'd0;
                    endcase
            endcase
        end
    endfunction

    function [7:0] ea_t;
        input [2:0] m, r;
        input       l;
        begin
            ea_t = ea_bw(m, r) + ((l && m >= 3'd2) ? 8'd4 : 8'd0);
        end
    endfunction

    // MOVE's destination: -(An) costs as (An)
    function [7:0] dst_t;
        input [2:0] m, r;
        input       l;
        begin
            dst_t = (m == 3'd4) ? ea_t(3'd2, r, l) : ea_t(m, r, l);
        end
    endfunction

    // JMP; LEA (JSR and PEA 8 more)
    function [7:0] jmp_t;
        input [2:0] m, r;
        begin
            case (m)
                3'd2:    jmp_t = 8'd8;
                3'd5:    jmp_t = 8'd10;
                3'd6:    jmp_t = 8'd14;
                default: jmp_t = (r == 3'd1) ? 8'd12 : (r == 3'd3) ? 8'd14 : 8'd10;
            endcase
        end
    endfunction

    function [7:0] lea_t;
        input [2:0] m, r;
        begin
            case (m)
                3'd2:    lea_t = 8'd4;
                3'd5:    lea_t = 8'd8;
                3'd6:    lea_t = 8'd12;
                default: lea_t = (r == 3'd1 || r == 3'd3) ? 8'd12 : 8'd8;
            endcase
        end
    endfunction

    // ADD, SUB, AND, OR with a data register
    function [7:0] std_t;
        input [15:0] op;
        reg          l;
        begin
            l = op[7:6] == 2'd2;
            if (op[8])  // Dn,<ea>
                std_t = (l ? 8'd12 : 8'd8) + ea_t(op[5:3], op[2:0], l);
            else if (l) // <ea>,Dn
                std_t = 8'd6 + ea_t(op[5:3], op[2:0], 1'b1) +
                        ((op[5:4] == 2'b00 || op[5:0] == 6'o74) ? 8'd2 : 8'd0);
            else
                std_t = 8'd4 + ea_bw(op[5:3], op[2:0]);
        end
    endfunction

    function priv;
        input [15:0] op;
        begin
            priv = op == 16'h027C || op == 16'h0A7C || op == 16'h007C || op == 16'h4E70 ||
                   op == 16'h4E72 || op == 16'h4E73 || op[15:6] == 10'h11B || op[15:4] == 12'h4E6;
        end
    endfunction

    function [7:0] insn_t;
        input [15:0] op;
        input        sv;   // S at the start
        input        flow; // the next PC is not the sequential one
        input [5:0]  nd;   // data words
        reg   [2:0]  m, r;
        reg   [1:0]  sz;
        reg          l, dn, imm;
        reg   [7:0]  eb;
        begin
            m   = op[5:3];
            r   = op[2:0];
            sz  = op[7:6];
            l   = sz == 2'd2;
            dn  = m == 3'd0;
            imm = m == 3'd7 && r == 3'd4;
            eb  = ea_bw(m, r);
            if (!sv && priv(op))
                insn_t = 8'd34;
            else
                case (op[15:12])
                    // immediate operations, bit operations, MOVEP
                    4'h0:
                        if (op[8]) begin
                            if (m == 3'd1)                              // MOVEP
                                insn_t = op[6] ? 8'd24 : 8'd16;
                            else if (dn)                                // BTST BCHG BCLR BSET Dn,Dn
                                insn_t = (sz == 2'd0) ? 8'd6 : (sz == 2'd2) ? 8'd9 : 8'd7;
                            else if (imm)                               // BTST Dn,#imm
                                insn_t = 8'd10;
                            else
                                insn_t = ((sz == 2'd0) ? 8'd4 : 8'd8) + eb;
                        end else if (op[11:9] == 3'd4) begin            // bit number immediate
                            if (dn)
                                insn_t = (sz == 2'd0) ? 8'd10 : (sz == 2'd2) ? 8'd13 : 8'd11;
                            else
                                insn_t = ((sz == 2'd0) ? 8'd8 : 8'd12) + eb;
                        end else if (imm)                               // to CCR, to SR
                            insn_t = 8'd20;
                        else if (op[11:9] == 3'd6)                      // CMPI
                            insn_t = dn ? (l ? 8'd14 : 8'd8) : (l ? 8'd12 : 8'd8) + ea_t(m, r, l);
                        else                                            // ORI ANDI SUBI ADDI EORI
                            insn_t = dn ? (l ? 8'd16 : 8'd8) : (l ? 8'd20 : 8'd12) + ea_t(m, r, l);
                    // MOVE, MOVEA
                    4'h1, 4'h2, 4'h3:                                   // (2: long)
                        insn_t = 8'd4 + ea_t(m, r, op[13:12] == 2'b10) +
                                 dst_t(op[8:6], op[11:9], op[13:12] == 2'b10);
                    // miscellaneous
                    4'h4:
                        if (op == 16'h4E71 || op == 16'h4E72)           // NOP, STOP
                            insn_t = 8'd4;
                        else if (op == 16'h4E70)                        // RESET
                            insn_t = 8'd132;
                        else if (op == 16'h4E73 || op == 16'h4E77)      // RTE, RTR
                            insn_t = 8'd20;
                        else if (op == 16'h4E75)                        // RTS
                            insn_t = 8'd16;
                        else if (op == 16'h4E76)                        // TRAPV
                            insn_t = flow ? 8'd34 : 8'd4;
                        else if (op[15:4] == 12'h4E4 || op == 16'h4AFC) // TRAP, ILLEGAL
                            insn_t = 8'd34;
                        else if (op[15:3] == 13'h09CA)                  // LINK
                            insn_t = 8'd16;
                        else if (op[15:3] == 13'h09CB)                  // UNLK
                            insn_t = 8'd12;
                        else if (op[15:4] == 12'h4E6)                   // MOVE USP
                            insn_t = 8'd4;
                        else if (op[15:6] == 10'h13A)                   // JSR
                            insn_t = jmp_t(m, r) + 8'd8;
                        else if (op[15:6] == 10'h13B)                   // JMP
                            insn_t = jmp_t(m, r);
                        else if (op[15:3] == 13'h0908 || (op & 16'hFFB8) == 16'h4880)   // SWAP, EXT
                            insn_t = 8'd4;
                        else if ((op & 16'hF1C0) == 16'h41C0)           // LEA
                            insn_t = lea_t(m, r);
                        else if (op[15:6] == 10'h121)                   // PEA
                            insn_t = lea_t(m, r) + 8'd8;
                        else if ((op & 16'hFB80) == 16'h4880)           // MOVEM: 4 a word
                            insn_t = (op[10] ? eb + 8'd8 : ((m == 3'd4) ? 8'd4 : eb) + 8'd4) +
                                     {nd, 2'b00};
                        else if ((op & 16'hF1C0) == 16'h4180)           // CHK
                            insn_t = (flow ? 8'd39 : 8'd10) + eb;
                        else if (op[15:6] == 10'h103 || op[15:6] == 10'h120)    // MOVE from SR, NBCD
                            insn_t = dn ? 8'd6 : 8'd8 + eb;
                        else if (op[15:6] == 10'h113 || op[15:6] == 10'h11B)    // MOVE to CCR, SR
                            insn_t = 8'd12 + eb;
                        else if (op[15:6] == 10'h12B)                   // TAS
                            insn_t = dn ? 8'd4 : 8'd10 + eb;
                        else if (op[15:8] == 8'h4A)                     // TST
                            insn_t = 8'd4 + ea_t(m, r, l);
                        else if ((op & 16'hF900) == 16'h4000 && sz != 2'd3)     // NEGX CLR NEG NOT
                            insn_t = dn ? (l ? 8'd6 : 8'd4) : (l ? 8'd12 : 8'd8) + ea_t(m, r, l);
                        else
                            insn_t = 8'd34;
                    // ADDQ, SUBQ, Scc, DBcc
                    4'h5:
                        if (sz == 2'd3) begin
                            if (m == 3'd1)                              // DBcc
                                insn_t = flow ? 8'd10 : (op[11:8] == 4'd0) ? 8'd12 :
                                         (op[11:8] == 4'd1) ? 8'd14 : 8'd13;
                            else if (dn)                                // Scc Dn
                                insn_t = 8'd5;
                            else
                                insn_t = 8'd8 + eb;
                        end else if (dn)
                            insn_t = l ? 8'd8 : 8'd4;
                        else if (m == 3'd1)
                            insn_t = 8'd8;
                        else
                            insn_t = (l ? 8'd12 : 8'd8) + ea_t(m, r, l);
                    // BRA, BSR, Bcc
                    4'h6:
                        if (op[11:8] == 4'd1)
                            insn_t = 8'd18;
                        else if (op[11:8] == 4'd0 || flow)
                            insn_t = 8'd10;
                        else
                            insn_t = (op[7:0] != 8'd0) ? 8'd8 : 8'd12;
                    // MOVEQ
                    4'h7:
                        insn_t = 8'd4;
                    // OR, DIVU, DIVS, SBCD; AND, MULU, MULS, ABCD, EXG
                    4'h8, 4'hC:
                        if (sz == 2'd3) begin
                            if (op[14])                                 // MULU, MULS
                                insn_t = 8'd54 + eb;
                            else                                        // DIVU, DIVS
                                insn_t = (flow ? 8'd38 : op[8] ? 8'd139 : 8'd116) + eb;
                        end else if (op[8:4] == 5'b10000)               // ABCD, SBCD
                            insn_t = op[3] ? 8'd18 : 8'd6;
                        else if (op[14] && op[8] && op[5:4] == 2'b00)   // EXG
                            insn_t = 8'd6;
                        else
                            insn_t = std_t(op);
                    // SUB, SUBA, SUBX; CMP, CMPA, CMPM, EOR; ADD, ADDA, ADDX
                    4'h9, 4'hB, 4'hD:
                        if (sz == 2'd3) begin                           // ADDA SUBA CMPA
                            if (op[15:12] == 4'hB)
                                insn_t = 8'd6 + ea_t(m, r, op[8]);
                            else if (op[8])
                                insn_t = 8'd6 + ea_t(m, r, 1'b1) +
                                         ((m == 3'd0 || m == 3'd1 || imm) ? 8'd2 : 8'd0);
                            else
                                insn_t = 8'd8 + eb;
                        end else if (op[15:12] != 4'hB && op[8] && op[5:4] == 2'b00)  // ADDX SUBX
                            insn_t = op[3] ? (l ? 8'd30 : 8'd18) : (l ? 8'd8 : 8'd4);
                        else if (op[15:12] == 4'hB && op[8]) begin
                            if (m == 3'd1)                              // CMPM
                                insn_t = l ? 8'd20 : 8'd12;
                            else if (dn)                                // EOR Dn,Dn
                                insn_t = l ? 8'd8 : 8'd4;
                            else
                                insn_t = (l ? 8'd12 : 8'd8) + ea_t(m, r, l);
                        end else if (op[15:12] == 4'hB)                 // CMP
                            insn_t = (l ? 8'd6 : 8'd4) + ea_t(m, r, l);
                        else
                            insn_t = std_t(op);
                    // shifts and rotates
                    4'hE:
                        if (sz == 2'd3)                                 // memory, by one
                            insn_t = 8'd8 + eb;
                        else if (op[5])                                 // count in a register
                            insn_t = l ? 8'd24 : 8'd22;
                        else
                            insn_t = (l ? 8'd8 : 8'd6) +
                                     {3'd0, (op[11:9] == 3'd0) ? 4'd8 : {1'b0, op[11:9]}, 1'b0};
                    // line A, line F
                    default:
                        insn_t = 8'd34;
                endcase
        end
    endfunction
    // verilator lint_on UNUSEDSIGNAL

    wire       flow = next_pc != u_seq;
    wire [8:0] c_insn = {1'b0, insn_t(u_op, u_s, flow, u_nd)} + (u_berr ? 9'd50 : 9'd0);

    assign cost = !u_insn ? (u_iack ? 8'd44 : 8'd34) :
                  c_insn[8] ? 8'd255 : c_insn[7:0];

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Pacing
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // bud: the 68000 clocks of the units finished, less the clocks gone by.
    // While it is above zero the core is ahead of a 68000, and no bus cycle
    // begins. Clocks a 68000 would have lost too do not count: wait states,
    // and waiting for the bus while another master or HALT has it. A unit's
    // count comes when it ends, after its own bus cycles; at that point the
    // core may be behind by at most CREDIT clocks, which it then catches up
    // (on the 68000 bus it loses a few clocks on each taken branch, for the
    // fetch still out). Not while stopped, so that it starts from zero after
    // STOP.
    localparam signed [12:0] CREDIT = 13'sd32;
    localparam signed [12:0] TOP    = 13'sd2047;
    localparam signed [12:0] BOTTOM = -13'sd2048;

    reg  signed [11:0] bud;

    wire               count = tick && !wait_st && !(bus_away && bud <= 12'sd0);
    wire signed [12:0] b_sum = {bud[11], bud} + (boundary ? $signed({5'd0, cost}) : 13'sd0) -
                               (count ? 13'sd1 : 13'sd0);
    wire signed [12:0] b_low = stopped ? 13'sd0 : boundary ? -CREDIT : BOTTOM;

    always @(posedge clk) begin
        if (rst) begin
            bud <= 12'sd0;
        end else if (b_sum < b_low) begin
            bud <= b_low[11:0];
        end else if (b_sum > TOP) begin
            bud <= TOP[11:0];
        end else begin
            bud <= b_sum[11:0];
        end
    end

    assign hold = bud > 12'sd0;

endmodule
