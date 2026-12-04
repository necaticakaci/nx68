/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: CERN-OHL-W-2.0 OR GPL-2.0-or-later
 *
 * File: nx68_idec.v
 * Description: Instruction decoder. One function from the opcode word to the
 *              instruction descriptor; every execute control is driven from
 *              these fields.
 */

module nx68_idec #(
    parameter ENABLE_BCD = 1
) (
    input  [15:0]     op,

    output reg [4:0]  cls,        // sequence class (C_*)
    output reg [4:0]  alu_op,     // ALU / shifter operation
    output reg [1:0]  size,       // operation size
    output reg [1:0]  ssz,        // source operand size (immediate width, read size)
    output reg [1:0]  sk,         // source kind (SK_*)
    output reg [5:0]  sea,        // source EA {mode, reg}
    output reg [1:0]  dk,         // destination kind (DK_*)
    output reg [5:0]  dea,        // destination EA {mode, reg}
    output reg [1:0]  fu,         // function unit (FU_*)
    output reg        rmw,        // destination is read
    output reg        wb,         // result is written back
    output reg        sext_src,   // source sign-extended to 32 bits (An destinations)
    output reg [2:0]  ccr_mode,   // CCR_*
    output reg        priv,       // supervisor only
    output reg        dir,        // MOVEM/MOVEP/MOVE USP direction, MUL/DIV signed
    output reg [7:0]  q,          // quick value / 8-bit displacement / trap number
    output reg [3:0]  cond,       // condition field
    output reg [2:0]  ext_n,      // extension words after the opcode (0..4)
    output reg [1:0]  src_ext,    // index of the source EA's first extension word
    output reg [1:0]  dst_ext     // index of the destination EA's first extension word
);

    `include "nx68_consts.vh"

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Effective-address classes
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    wire [2:0] m = op[5:3];
    wire [2:0] r = op[2:0];

    // verilator lint_off UNUSEDSIGNAL
    function ea_all;   input [2:0] mm, rr; ea_all  = (mm != 3'd7) || (rr <= 3'd4);      endfunction
    function ea_data;  input [2:0] mm, rr; ea_data = (mm != 3'd1) && ea_all(mm, rr);    endfunction
    function ea_ctrl;  input [2:0] mm, rr;
        ea_ctrl = (mm == 3'd2) || (mm == 3'd5) || (mm == 3'd6) || ((mm == 3'd7) && (rr <= 3'd3));
                                                                                        endfunction
    function ea_alt;   input [2:0] mm, rr; ea_alt  = (mm != 3'd7) || (rr <= 3'd1);      endfunction
    function ea_dalt;  input [2:0] mm, rr; ea_dalt = (mm != 3'd1) && ea_alt(mm, rr);    endfunction
    function ea_malt;  input [2:0] mm, rr; ea_malt = (mm >= 3'd2) && ea_alt(mm, rr);    endfunction
    function ea_calt;  input [2:0] mm, rr; ea_calt = ea_ctrl(mm, rr) && ea_alt(mm, rr); endfunction

    // Extension words of an EA operand of the given size
    function [1:0] eaw; input [2:0] mm, rr; input [1:0] sz;
        begin
            case (mm)
                3'd5, 3'd6: eaw = 2'd1;
                3'd7: case (rr)
                          3'd0, 3'd2, 3'd3: eaw = 2'd1;
                          3'd1:             eaw = 2'd2;
                          3'd4:             eaw = (sz == SIZE_LONG) ? 2'd2 : 2'd1;
                          default:          eaw = 2'd0;
                      endcase
                default: eaw = 2'd0;
            endcase
        end
    endfunction
    // verilator lint_on UNUSEDSIGNAL

    // Size field of most instructions: 00 byte, 01 word, 10 long, 11 invalid
    wire [1:0] sz    = op[7:6];
    wire       sz_ok = (sz != 2'b11);

    reg [1:0] pre_n;  // extension words that precede the EA words

    // Generic operand instruction with a source and a destination EA
    // verilator lint_off UNUSEDSIGNAL
    task op_ea;
        input [4:0] aop; input [1:0] osz;
        input [1:0] s_k; input [5:0] s_ea;
        input [1:0] d_k; input [5:0] d_ea;
        input       rd;  input wr; input [2:0] ccm;
        begin
            cls      = C_OP;
            alu_op   = aop;
            size     = osz;
            ssz      = osz;
            sk       = s_k;
            sea      = s_ea;
            dk       = d_k;
            dea      = d_ea;
            rmw      = rd;
            wb       = wr;
            ccr_mode = ccm;
        end
    endtask
    // verilator lint_on UNUSEDSIGNAL

    // MOVE / MOVEA size field: 01 byte, 11 word, 10 long
    wire [1:0] msz = (op[13:12] == 2'b01) ? SIZE_BYTE : (op[13:12] == 2'b11) ? SIZE_WORD : SIZE_LONG;

    always @(*) begin
        cls      = C_ILLEGAL;
        alu_op   = ALU_OP_PASS_A;
        size     = SIZE_WORD;
        ssz      = SIZE_WORD;
        sk       = SK_NONE;
        sea      = 6'd0;
        dk       = DK_NONE;
        dea      = 6'd0;
        fu       = FU_ALU;
        rmw      = 1'b0;
        wb       = 1'b0;
        sext_src = 1'b0;
        ccr_mode = CCR_NONE;
        priv     = 1'b0;
        dir      = 1'b0;
        q        = 8'd0;
        cond     = 4'd0;
        pre_n    = 2'd0;

        case (op[15:12])
        // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
        // 0000: immediates, bit operations, MOVEP
        // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
        4'h0: begin
            if (op[8]) begin
                if (m == 3'd1) begin
                    // MOVEP: 0000 ddd1 oo001aaa
                    cls  = C_MOVEP; dir = op[7]; // 1: register to memory
                    size = op[6] ? SIZE_LONG : SIZE_WORD;
                    sea  = {3'd5, r}; dea = {3'd0, op[11:9]}; pre_n = 2'd1;
                end else begin
                    // dynamic bit operation: Dn,<ea>
                    if ((op[7:6] == 2'b00) ? ea_data(m, r) : ea_dalt(m, r)) begin
                        op_ea(op[7:6] == 2'b00 ? ALU_OP_BTST : op[7:6] == 2'b01 ? ALU_OP_BCHG :
                              op[7:6] == 2'b10 ? ALU_OP_BCLR : ALU_OP_BSET,
                              (m == 3'd0) ? SIZE_LONG : SIZE_BYTE,
                              SK_EA, {3'd0, op[11:9]}, DK_EA, op[5:0],
                              1'b1, op[7:6] != 2'b00, CCR_ALU);
                        ssz = SIZE_LONG;
                    end
                end
            end else begin
                case (op[11:9])
                    3'd4: begin
                        // static bit operation: #n,<ea>
                        if ((op[7:6] == 2'b00) ? (ea_data(m, r) && !(m == 3'd7 && r == 3'd4))
                                               : ea_dalt(m, r)) begin
                            op_ea(op[7:6] == 2'b00 ? ALU_OP_BTST : op[7:6] == 2'b01 ? ALU_OP_BCHG :
                                  op[7:6] == 2'b10 ? ALU_OP_BCLR : ALU_OP_BSET,
                                  (m == 3'd0) ? SIZE_LONG : SIZE_BYTE,
                                  SK_EA, 6'o74, DK_EA, op[5:0],
                                  1'b1, op[7:6] != 2'b00, CCR_ALU);
                            ssz = SIZE_BYTE;
                        end
                    end
                    3'd0, 3'd1, 3'd2, 3'd3, 3'd5, 3'd6: begin
                        if (op[5:0] == 6'o74 && (op[11:9] == 3'd0 || op[11:9] == 3'd1 || op[11:9] == 3'd5)
                            && (sz == 2'b00 || sz == 2'b01)) begin
                            // ORI/ANDI/EORI to CCR (byte) and to SR (word)
                            op_ea(op[11:9] == 3'd0 ? ALU_OP_OR : op[11:9] == 3'd1 ? ALU_OP_AND : ALU_OP_EOR,
                                  SIZE_WORD, SK_EA, 6'o74, sz[0] ? DK_SR : DK_CCR, 6'd0,
                                  1'b1, 1'b1, CCR_RES);
                            ssz  = sz[0] ? SIZE_WORD : SIZE_BYTE;
                            priv = sz[0];
                        end else if (sz_ok && ea_dalt(m, r)) begin
                            // ORI/ANDI/SUBI/ADDI/EORI/CMPI #imm,<ea>
                            op_ea(op[11:9] == 3'd0 ? ALU_OP_OR  : op[11:9] == 3'd1 ? ALU_OP_AND :
                                  op[11:9] == 3'd2 ? ALU_OP_SUB : op[11:9] == 3'd3 ? ALU_OP_ADD :
                                  op[11:9] == 3'd5 ? ALU_OP_EOR : ALU_OP_CMP,
                                  sz, SK_EA, 6'o74, DK_EA, op[5:0],
                                  1'b1, op[11:9] != 3'd6, CCR_ALU);
                        end
                    end
                    default: ;  // 0000 111x: MOVES (68010), illegal
                endcase
            end
        end

        // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
        // 0001, 0010, 0011: MOVE / MOVEA
        // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
        4'h1, 4'h2, 4'h3: begin
            if (ea_all(m, r) && !(msz == SIZE_BYTE && m == 3'd1)) begin
                if (op[8:6] == 3'd1) begin
                    if (msz != SIZE_BYTE) begin
                        // MOVEA: size long, source sign-extended, flags unchanged
                        op_ea(ALU_OP_PASS_A, SIZE_LONG, SK_EA, op[5:0], DK_EA, {3'd1, op[11:9]},
                              1'b0, 1'b1, CCR_NONE);
                        ssz = msz; sext_src = 1'b1;
                    end
                end else if (ea_dalt(op[8:6], op[11:9])) begin
                    op_ea(ALU_OP_PASS_A, msz, SK_EA, op[5:0], DK_EA, {op[8:6], op[11:9]},
                          1'b0, 1'b1, CCR_ALU);
                end
            end
        end

        // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
        // 0100: miscellaneous
        // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
        4'h4: begin
            if (op[8]) begin
                if (op[7:6] == 2'b11) begin
                    // LEA <ea>,An
                    if (ea_ctrl(m, r)) begin
                        cls = C_LEA; sea = op[5:0]; dea = {3'd1, op[11:9]}; size = SIZE_LONG;
                    end
                end else if (op[7:6] == 2'b10) begin
                    // CHK <ea>,Dn (word)
                    if (ea_data(m, r)) begin
                        cls = C_CHK; sk = SK_EA; sea = op[5:0]; dk = DK_EA; dea = {3'd0, op[11:9]};
                        size = SIZE_WORD; ssz = SIZE_WORD; ccr_mode = CCR_CHK;
                    end
                end
            end else begin
                case (op[11:9])
                    3'd0: begin
                        if (sz_ok) begin
                            if (ea_dalt(m, r)) // NEGX
                                op_ea(ALU_OP_NEGX, sz, SK_NONE, 6'd0, DK_EA, op[5:0], 1'b1, 1'b1, CCR_ALU);
                        end else if (ea_dalt(m, r)) begin
                            // MOVE from SR (not privileged on the 68000)
                            op_ea(ALU_OP_PASS_A, SIZE_WORD, SK_SR, 6'd0, DK_EA, op[5:0], 1'b0, 1'b1, CCR_NONE);
                        end
                    end
                    3'd1: begin
                        if (sz_ok && ea_dalt(m, r)) // CLR (no read of the destination)
                            op_ea(ALU_OP_CLR, sz, SK_NONE, 6'd0, DK_EA, op[5:0], 1'b0, 1'b1, CCR_ALU);
                    end
                    3'd2: begin
                        if (sz_ok) begin
                            if (ea_dalt(m, r)) // NEG
                                op_ea(ALU_OP_NEG, sz, SK_NONE, 6'd0, DK_EA, op[5:0], 1'b1, 1'b1, CCR_ALU);
                        end else if (ea_data(m, r)) begin
                            // MOVE to CCR
                            op_ea(ALU_OP_PASS_A, SIZE_WORD, SK_EA, op[5:0], DK_CCR, 6'd0, 1'b0, 1'b1, CCR_RES);
                        end
                    end
                    3'd3: begin
                        if (sz_ok) begin
                            if (ea_dalt(m, r)) // NOT
                                op_ea(ALU_OP_NOT, sz, SK_NONE, 6'd0, DK_EA, op[5:0], 1'b1, 1'b1, CCR_ALU);
                        end else if (ea_data(m, r)) begin
                            // MOVE to SR
                            op_ea(ALU_OP_PASS_A, SIZE_WORD, SK_EA, op[5:0], DK_SR, 6'd0, 1'b0, 1'b1, CCR_RES);
                            priv = 1'b1;
                        end
                    end
                    3'd4: begin
                        case (op[7:6])
                            2'b00: if ((ENABLE_BCD != 0) && ea_dalt(m, r)) // NBCD
                                       op_ea(ALU_OP_NBCD, SIZE_BYTE, SK_NONE, 6'd0, DK_EA, op[5:0], 1'b1, 1'b1, CCR_ALU);
                            2'b01: begin
                                if (m == 3'd0) // SWAP
                                    op_ea(ALU_OP_SWAP, SIZE_LONG, SK_NONE, 6'd0, DK_EA, {3'd0, r}, 1'b1, 1'b1, CCR_ALU);
                                else if (ea_ctrl(m, r)) begin   // PEA
                                    cls = C_PEA; sea = op[5:0]; size = SIZE_LONG;
                                end
                            end
                            default: begin
                                if (m == 3'd0) // EXT.w / EXT.l
                                    op_ea(ALU_OP_EXT, op[6] ? SIZE_LONG : SIZE_WORD, SK_NONE, 6'd0,
                                          DK_EA, {3'd0, r}, 1'b1, 1'b1, CCR_ALU);
                                else if (ea_calt(m, r) || m == 3'd4) begin // MOVEM registers to memory
                                    cls = C_MOVEM; dir = 1'b0; sea = op[5:0];
                                    size = op[6] ? SIZE_LONG : SIZE_WORD; pre_n = 2'd1;
                                end
                            end
                        endcase
                    end
                    3'd5: begin
                        if (op == 16'h4AFC) begin
                            cls = C_ILLEGAL;
                        end else if (sz_ok) begin
                            if (ea_dalt(m, r))   // TST
                                op_ea(ALU_OP_PASS_B, sz, SK_NONE, 6'd0, DK_EA, op[5:0], 1'b1, 1'b0, CCR_ALU);
                        end else if (ea_dalt(m, r)) begin // TAS
                            op_ea(ALU_OP_TAS, SIZE_BYTE, SK_NONE, 6'd0, DK_EA, op[5:0], 1'b1, 1'b1, CCR_ALU);
                        end
                    end
                    3'd6: begin
                        if (op[7] && (ea_ctrl(m, r) || m == 3'd3)) begin // MOVEM memory to registers
                            cls = C_MOVEM; dir = 1'b1; sea = op[5:0];
                            size = op[6] ? SIZE_LONG : SIZE_WORD; pre_n = 2'd1;
                        end
                    end
                    3'd7: begin
                        case (op[7:6])
                            2'b01: begin
                                case (op[5:3])
                                    3'd0, 3'd1: begin // TRAP #n
                                        cls = C_TRAP; q = {4'd0, op[3:0]};
                                    end
                                    3'd2: begin       // LINK An,#d16
                                        cls = C_LINK; dea = {3'd1, r}; pre_n = 2'd1; size = SIZE_LONG;
                                    end
                                    3'd3: begin       // UNLK An
                                        cls = C_UNLK; dea = {3'd1, r}; size = SIZE_LONG;
                                    end
                                    3'd4, 3'd5: begin // MOVE An,USP (dir 0) / MOVE USP,An (dir 1)
                                        cls = C_USP; dir = op[3]; dea = {3'd1, r}; priv = 1'b1; size = SIZE_LONG;
                                    end
                                    3'd6: begin
                                        case (r)
                                            3'd0: begin cls = C_RESET; priv = 1'b1; end
                                            3'd1: cls = C_NOP;
                                            3'd2: begin cls = C_STOP; priv = 1'b1; pre_n = 2'd1; end
                                            3'd3: begin cls = C_RTE; priv = 1'b1; end
                                            3'd5: cls = C_RTS;
                                            3'd6: cls = C_TRAPV;
                                            3'd7: cls = C_RTR;
                                            default: ; // RTD (68010)
                                        endcase
                                    end
                                    default: ; // MOVEC (68010)
                                endcase
                            end
                            2'b10: if (ea_ctrl(m, r)) begin cls = C_JSR; sea = op[5:0]; end
                            2'b11: if (ea_ctrl(m, r)) begin cls = C_JMP; sea = op[5:0]; end
                            default: ;
                        endcase
                    end
                    default: ;
                endcase
            end
        end

        // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
        // 0101: ADDQ / SUBQ / Scc / DBcc
        // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
        4'h5: begin
            if (sz_ok) begin
                if (ea_alt(m, r) && !(sz == SIZE_BYTE && m == 3'd1)) begin
                    op_ea(op[8] ? ALU_OP_SUB : ALU_OP_ADD, (m == 3'd1) ? SIZE_LONG : sz,
                          SK_QUICK, 6'd0, DK_EA, op[5:0], 1'b1, 1'b1,
                          (m == 3'd1) ? CCR_NONE : CCR_ALU);
                    q = (op[11:9] == 3'd0) ? 8'd8 : {5'd0, op[11:9]};
                end
            end else if (m == 3'd1) begin
                cls = C_DBCC; cond = op[11:8]; dea = {3'd0, r}; pre_n = 2'd1;
            end else if (ea_dalt(m, r)) begin
                op_ea(ALU_OP_PASS_A, SIZE_BYTE, SK_NONE, 6'd0, DK_EA, op[5:0], 1'b0, 1'b1, CCR_NONE);
                fu = FU_SCC; cond = op[11:8];
            end
        end

        // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
        // 0110: Bcc / BRA / BSR
        // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
        4'h6: begin
            cls   = (op[11:8] == 4'b0001) ? C_BSR : C_BCC;
            cond  = (op[11:8] == 4'b0000) ? 4'b0000 : op[11:8]; // BRA: condition T
            q     = op[7:0];
            pre_n = (op[7:0] == 8'h00) ? 2'd1 : 2'd0;
        end

        // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
        // 0111: MOVEQ
        // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
        4'h7: begin
            if (!op[8]) begin
                op_ea(ALU_OP_PASS_A, SIZE_LONG, SK_QUICK, 6'd0, DK_EA, {3'd0, op[11:9]}, 1'b0, 1'b1, CCR_ALU);
                q = op[7:0];
            end
        end

        // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
        // 1000 / 1100: OR, DIVU/DIVS, SBCD / AND, MULU/MULS, ABCD, EXG
        // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
        4'h8, 4'hC: begin
            if (op[7:6] == 2'b11) begin
                if (ea_data(m, r)) begin
                    cls      = op[14] ? C_MUL : C_DIV;   dir = op[8]; // signed
                    sk       = SK_EA;     sea = op[5:0]; dk  = DK_EA; dea = {3'd0, op[11:9]};
                    size     = SIZE_WORD; ssz = SIZE_WORD;
                    ccr_mode = op[14] ? CCR_MUL : CCR_DIV;
                end
            end else if (op[8] && m <= 3'd1) begin
                if (op[7:6] == 2'b00) begin
                    // SBCD / ABCD: Dy,Dx or -(Ay),-(Ax)
                    if (ENABLE_BCD != 0) begin
                        if (m == 3'd0)
                            op_ea(op[14] ? ALU_OP_ABCD : ALU_OP_SBCD, SIZE_BYTE, SK_EA, {3'd0, r},
                                  DK_EA, {3'd0, op[11:9]}, 1'b1, 1'b1, CCR_ALU);
                        else begin
                            cls = C_XMEM; alu_op = op[14] ? ALU_OP_ABCD : ALU_OP_SBCD;
                            size = SIZE_BYTE; ssz = SIZE_BYTE; sea = {3'd4, r}; dea = {3'd4, op[11:9]};
                            sk = SK_EA; dk = DK_EA; rmw = 1'b1; wb = 1'b1; ccr_mode = CCR_ALU;
                        end
                    end
                end else if (op[14]) begin
                    // EXG
                    if (op[7:3] == 5'b01000 || op[7:3] == 5'b01001 || op[7:3] == 5'b10001) begin
                        cls = C_EXG; size = SIZE_LONG;
                        sea = {2'd0, op[7:3] == 5'b01001, op[11:9]};
                        dea = {2'd0, op[7:3] != 5'b01000, r};
                    end
                end
            end else if (sz_ok) begin
                if (!op[8]) begin
                    if (ea_data(m, r)) // OR/AND <ea>,Dn
                        op_ea(op[14] ? ALU_OP_AND : ALU_OP_OR, sz, SK_EA, op[5:0], DK_EA, {3'd0, op[11:9]},
                              1'b1, 1'b1, CCR_ALU);
                end else if (ea_malt(m, r)) begin // OR/AND Dn,<ea>
                    op_ea(op[14] ? ALU_OP_AND : ALU_OP_OR, sz, SK_EA, {3'd0, op[11:9]}, DK_EA, op[5:0],
                          1'b1, 1'b1, CCR_ALU);
                end
            end
        end

        // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
        // 1001 / 1101: SUB, SUBA, SUBX / ADD, ADDA, ADDX
        // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
        4'h9, 4'hD: begin
            if (op[7:6] == 2'b11) begin
                if (ea_all(m, r)) begin // ADDA / SUBA
                    op_ea(op[14] ? ALU_OP_ADD : ALU_OP_SUB, SIZE_LONG, SK_EA, op[5:0],
                          DK_EA, {3'd1, op[11:9]}, 1'b1, 1'b1, CCR_NONE);
                    ssz = op[8] ? SIZE_LONG : SIZE_WORD; sext_src = 1'b1;
                end
            end else if (op[8] && m <= 3'd1) begin
                // ADDX / SUBX: Dy,Dx or -(Ay),-(Ax)
                if (m == 3'd0)
                    op_ea(op[14] ? ALU_OP_ADDX : ALU_OP_SUBX, sz, SK_EA, {3'd0, r},
                          DK_EA, {3'd0, op[11:9]}, 1'b1, 1'b1, CCR_ALU);
                else begin
                    cls = C_XMEM; alu_op = op[14] ? ALU_OP_ADDX : ALU_OP_SUBX;
                    size = sz; ssz = sz; sea = {3'd4, r}; dea = {3'd4, op[11:9]};
                    sk = SK_EA; dk = DK_EA; rmw = 1'b1; wb = 1'b1; ccr_mode = CCR_ALU;
                end
            end else if (!op[8]) begin
                if (ea_all(m, r) && !(sz == SIZE_BYTE && m == 3'd1)) // ADD/SUB <ea>,Dn
                    op_ea(op[14] ? ALU_OP_ADD : ALU_OP_SUB, sz, SK_EA, op[5:0], DK_EA, {3'd0, op[11:9]},
                          1'b1, 1'b1, CCR_ALU);
            end else if (ea_malt(m, r)) begin   // ADD/SUB Dn,<ea>
                op_ea(op[14] ? ALU_OP_ADD : ALU_OP_SUB, sz, SK_EA, {3'd0, op[11:9]}, DK_EA, op[5:0],
                      1'b1, 1'b1, CCR_ALU);
            end
        end

        // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
        // 1011: CMP, CMPA, CMPM, EOR
        // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
        4'hB: begin
            if (op[7:6] == 2'b11) begin
                if (ea_all(m, r)) begin // CMPA
                    op_ea(ALU_OP_CMP, SIZE_LONG, SK_EA, op[5:0], DK_EA, {3'd1, op[11:9]},
                          1'b1, 1'b0, CCR_ALU);
                    ssz = op[8] ? SIZE_LONG : SIZE_WORD; sext_src = 1'b1;
                end
            end else if (!op[8]) begin
                if (ea_all(m, r) && !(sz == SIZE_BYTE && m == 3'd1)) // CMP <ea>,Dn
                    op_ea(ALU_OP_CMP, sz, SK_EA, op[5:0], DK_EA, {3'd0, op[11:9]}, 1'b1, 1'b0, CCR_ALU);
            end else if (m == 3'd1) begin  // CMPM (Ay)+,(Ax)+
                cls = C_CMPM; alu_op = ALU_OP_CMP; size = sz; ssz = sz;
                sea = {3'd3, r}; dea = {3'd3, op[11:9]};
                sk = SK_EA; dk = DK_EA; rmw = 1'b1; wb = 1'b0; ccr_mode = CCR_ALU;
            end else if (ea_dalt(m, r)) begin  // EOR Dn,<ea>
                op_ea(ALU_OP_EOR, sz, SK_EA, {3'd0, op[11:9]}, DK_EA, op[5:0], 1'b1, 1'b1, CCR_ALU);
            end
        end

        // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
        // 1110: shifts and rotates
        // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
        4'hE: begin
            if (sz_ok) begin
                // register: count in the opcode (i=0) or in Dn (i=1)
                op_ea(shift_op(op[4:3], op[8]), sz, op[5] ? SK_EA : SK_QUICK, {3'd0, op[11:9]},
                      DK_EA, {3'd0, r}, 1'b1, 1'b1, CCR_SHIFT);
                fu  = FU_SHIFT;
                ssz = SIZE_LONG;
                q   = (op[11:9] == 3'd0) ? 8'd8 : {5'd0, op[11:9]};
            end else if (!op[11] && ea_malt(m, r)) begin
                // memory: one bit, word
                op_ea(shift_op(op[10:9], op[8]), SIZE_WORD, SK_QUICK, 6'd0, DK_EA, op[5:0],
                      1'b1, 1'b1, CCR_SHIFT);
                fu = FU_SHIFT;
                q  = 8'd1;
            end
        end

        4'hA: cls = C_LINEA;
        4'hF: cls = C_LINEF;
        default: ;
        endcase

        // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
        // Extension words
        // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
        src_ext = (cls == C_MOVEP) ? 2'd0 : pre_n;
        dst_ext = pre_n + ((sk == SK_EA) ? eaw(sea[5:3], sea[2:0], ssz) : 2'd0);
        ext_n   = {1'b0, pre_n}
                + {1'b0, ((sk  == SK_EA) || cls == C_LEA || cls == C_PEA || cls == C_JMP ||
                           cls == C_JSR  || cls == C_MOVEM) ? eaw(sea[5:3], sea[2:0], ssz) : 2'd0}
                + {1'b0, (dk == DK_EA) ? eaw(dea[5:3], dea[2:0], size) : 2'd0};
    end

    // verilator lint_off UNUSEDSIGNAL
    function [4:0] shift_op;
        input [1:0] t; input left;
        case (t)
            2'b00:   shift_op = left ? ALU_OP_ASL  : ALU_OP_ASR;
            2'b01:   shift_op = left ? ALU_OP_LSL  : ALU_OP_LSR;
            2'b10:   shift_op = left ? ALU_OP_ROXL : ALU_OP_ROXR;
            default: shift_op = left ? ALU_OP_ROL  : ALU_OP_ROR;
        endcase
    endfunction
    // verilator lint_on UNUSEDSIGNAL

endmodule
