/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: CERN-OHL-W-2.0 OR GPL-2.0-or-later
 *
 * File: nx68_consts.vh
 * Description: Constants shared by the core's modules: operand sizes, ALU
 *              operations, status register bits, and the encodings of the
 *              instruction descriptor.
 */

// verilator lint_off UNUSEDPARAM

// xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
// Operand sizes
// xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
localparam [1:0] SIZE_BYTE     = 2'b00; // 8-bit
localparam [1:0] SIZE_WORD     = 2'b01; // 16-bit
localparam [1:0] SIZE_LONG     = 2'b10; // 32-bit

// xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
// ALU operation codes
// xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
localparam [4:0] ALU_OP_ADD    = 5'd0;
localparam [4:0] ALU_OP_SUB    = 5'd1;
localparam [4:0] ALU_OP_AND    = 5'd2;
localparam [4:0] ALU_OP_OR     = 5'd3;
localparam [4:0] ALU_OP_EOR    = 5'd4;
localparam [4:0] ALU_OP_NOT    = 5'd5;
localparam [4:0] ALU_OP_NEG    = 5'd6;
localparam [4:0] ALU_OP_NEGX   = 5'd7;
localparam [4:0] ALU_OP_ASL    = 5'd8;
localparam [4:0] ALU_OP_ASR    = 5'd9;
localparam [4:0] ALU_OP_LSL    = 5'd10;
localparam [4:0] ALU_OP_LSR    = 5'd11;
localparam [4:0] ALU_OP_ROL    = 5'd12;
localparam [4:0] ALU_OP_ROR    = 5'd13;
localparam [4:0] ALU_OP_ROXL   = 5'd14;
localparam [4:0] ALU_OP_ROXR   = 5'd15;
localparam [4:0] ALU_OP_EXT    = 5'd16;
localparam [4:0] ALU_OP_SWAP   = 5'd17;
localparam [4:0] ALU_OP_CMP    = 5'd18; // SUB without writeback
localparam [4:0] ALU_OP_BTST   = 5'd19;
localparam [4:0] ALU_OP_BSET   = 5'd20;
localparam [4:0] ALU_OP_BCLR   = 5'd21;
localparam [4:0] ALU_OP_BCHG   = 5'd22;
localparam [4:0] ALU_OP_CLR    = 5'd23; // Outputs all zeros
localparam [4:0] ALU_OP_PASS_A = 5'd24; // Output = Operand A
localparam [4:0] ALU_OP_PASS_B = 5'd25; // Output = Operand B
localparam [4:0] ALU_OP_ADDX   = 5'd26;
localparam [4:0] ALU_OP_SUBX   = 5'd27;
localparam [4:0] ALU_OP_TAS    = 5'd28;
localparam [4:0] ALU_OP_ABCD   = 5'd29;
localparam [4:0] ALU_OP_SBCD   = 5'd30;
localparam [4:0] ALU_OP_NBCD   = 5'd31;

// xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
// Status register bits
// xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
localparam       SR_T_BIT      = 15; // Trace Mode
localparam       SR_S_BIT      = 13; // Supervisor Flag

localparam       CCR_X_BIT     = 4;  // Extend Flag
localparam       CCR_N_BIT     = 3;  // Negative Flag
localparam       CCR_Z_BIT     = 2;  // Zero Flag
localparam       CCR_V_BIT     = 1;  // Overflow Flag
localparam       CCR_C_BIT     = 0;  // Carry Flag

// xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
// Instruction descriptor - sequence class
// xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
localparam [4:0] C_OP          = 5'd0;  // generic operand instruction (src op dst -> dst)
localparam [4:0] C_BCC         = 5'd1;  // Bcc/BRA
localparam [4:0] C_BSR         = 5'd2;
localparam [4:0] C_DBCC        = 5'd3;
localparam [4:0] C_JMP         = 5'd4;
localparam [4:0] C_JSR         = 5'd5;
localparam [4:0] C_LEA         = 5'd6;
localparam [4:0] C_PEA         = 5'd7;
localparam [4:0] C_RTS         = 5'd8;
localparam [4:0] C_RTE         = 5'd9;
localparam [4:0] C_RTR         = 5'd10;
localparam [4:0] C_LINK        = 5'd11;
localparam [4:0] C_UNLK        = 5'd12;
localparam [4:0] C_MOVEM       = 5'd13;
localparam [4:0] C_MOVEP       = 5'd14;
localparam [4:0] C_CMPM        = 5'd15;
localparam [4:0] C_XMEM        = 5'd16; // ADDX/SUBX/ABCD/SBCD -(Ay),-(Ax)
localparam [4:0] C_MUL         = 5'd17;
localparam [4:0] C_DIV         = 5'd18;
localparam [4:0] C_CHK         = 5'd19;
localparam [4:0] C_TRAP        = 5'd20;
localparam [4:0] C_TRAPV       = 5'd21;
localparam [4:0] C_USP         = 5'd22; // MOVE An,USP / MOVE USP,An
localparam [4:0] C_EXG         = 5'd23;
localparam [4:0] C_STOP        = 5'd24;
localparam [4:0] C_RESET       = 5'd25;
localparam [4:0] C_NOP         = 5'd26;
localparam [4:0] C_ILLEGAL     = 5'd27; // ILLEGAL and every unassigned opcode (vector 4)
localparam [4:0] C_LINEA       = 5'd28;
localparam [4:0] C_LINEF       = 5'd29;

// xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
// Instruction descriptor - operand kinds and function unit
// xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
localparam [1:0] SK_NONE       = 2'd0;
localparam [1:0] SK_EA         = 2'd1;  // effective address (mode, reg): Dn, An, memory, #imm
localparam [1:0] SK_QUICK      = 2'd2;  // 8-bit value from the opcode, sign-extended
localparam [1:0] SK_SR         = 2'd3;  // status register (MOVE from SR, CCR/SR immediates)

localparam [1:0] DK_NONE       = 2'd0;
localparam [1:0] DK_EA         = 2'd1;
localparam [1:0] DK_CCR        = 2'd2;
localparam [1:0] DK_SR         = 2'd3;

// Function unit that produces the result of a C_OP instruction
localparam [1:0] FU_ALU        = 2'd0;
localparam [1:0] FU_SHIFT      = 2'd1;
localparam [1:0] FU_SCC        = 2'd2;

// xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
// Instruction descriptor - condition code update
// xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
localparam [2:0] CCR_NONE      = 3'd0;
localparam [2:0] CCR_ALU       = 3'd1;
localparam [2:0] CCR_SHIFT     = 3'd2;
localparam [2:0] CCR_MUL       = 3'd3;
localparam [2:0] CCR_DIV       = 3'd4;
localparam [2:0] CCR_CHK       = 3'd5;
localparam [2:0] CCR_RES       = 3'd6;  // CCR (or SR, for DK_SR) = result

// verilator lint_on UNUSEDPARAM
