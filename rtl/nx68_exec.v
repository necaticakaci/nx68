/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: CERN-OHL-W-2.0 OR GPL-2.0-or-later
 *
 * File: nx68_exec.v
 * Description: Execute stage. Executes the packet from the decode stage:
 *              register reads, address generation, memory accesses,
 *              ALU / shifter, condition codes and write-back, driven only
 *              by the instruction descriptor and the sequencer state. Owns
 *              every architectural state change and every fetch redirect.
 */

module nx68_exec #(
    parameter ENABLE_BCD = 1,
    parameter FAST_MUL   = 1,
    parameter IACK       = 0
) (
    input                clk,
    input                rst_n,

    // Packet from the decode stage
    input                pk_valid,
    input      [15:0]    pk_op,
    input      [31:0]    pk_pc,
    input      [31:0]    pk_npc,
    input      [31:0]    pk_target,
    input      [31:0]    pk_pcx,
    input      [63:0]    pk_ext,
    input      [4:0]     pk_cls,
    input      [4:0]     pk_alu,
    input      [1:0]     pk_size,
    input      [1:0]     pk_ssz,
    input      [1:0]     pk_sk,
    input      [5:0]     pk_sea,
    input      [1:0]     pk_dk,
    input      [5:0]     pk_dea,
    input      [1:0]     pk_fu,
    input                pk_rmw,
    input                pk_wb,
    input                pk_sext,
    input      [2:0]     pk_ccr,
    input                pk_priv,
    input                pk_dir,
    input      [7:0]     pk_q,
    input      [3:0]     pk_cond,
    input      [1:0]     pk_src_ext,
    input      [1:0]     pk_dst_ext,
    input                pk_ferr,
    input      [23:0]    pk_fa,
    output reg           e_take,

    // Fetch redirect
    output               redirect,
    output     [31:0]    redirect_pc,

    // Register file
    output reg [4:0]     ra_a,
    output reg [4:0]     ra_b,
    input      [31:0]    rd_a,
    input      [31:0]    rd_b,
    output reg [4:0]     wa,
    output reg [31:0]    wd,
    output reg [3:0]     wbe,
    output reg           we,
    output     [31:0]    pc_in,
    output reg           pc_we,
    output reg [15:0]    sr_in,
    output reg           sr_we,
    input      [15:0]    sr,
    input      [31:0]    pc,           // architectural PC (register file)
    output               s_flag,
    input      [31:0]    ssp,
    input      [31:0]    cur_sp,

    // Data port
    output               data_req,
    output               data_start,   // a transaction starts this cycle
    output               data_rw,
    output     [23:0]    data_addr,
    output     [15:0]    data_wdata,
    output     [1:0]     data_size,
    input                data_ack,
    input      [15:0]    data_rdata,
    output     [2:0]     data_fc,      // function code of the transaction
    output               data_lock,    // part of TAS's read-modify-write
    output               halted,       // stopped by a double bus fault (until reset)
    output               fetch_s,      // S of a fetch requested this cycle

    // Interrupts, bus error, RESET
    input      [2:0]     ipl_n,
    input                berr_n,
    output               reset_out,

    // Debug interface
    output reg           dbg_boundary,
    output reg           dbg_insn_start,
    output     [31:0]    dbg_insn_pc,
    output     [15:0]    dbg_insn_op,
    output               dbg_halted
);

    `include "nx68_consts.vh"

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Instruction being executed (latched from the packet)
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    reg [15:0] i_op;
    reg [31:0] i_pc, i_npc, i_target, i_pcx;
    reg [63:0] i_ext;
    reg [4:0]  i_cls, i_alu;
    reg [1:0]  i_size, i_ssz, i_sk, i_dk, i_fu, i_src_ext, i_dst_ext;
    reg [5:0]  i_sea, i_dea;
    reg        i_rmw, i_wb, i_sext, i_priv, i_dir;
    reg [2:0]  i_ccr;
    reg [7:0]  i_q;
    reg [3:0]  i_cond;
    reg [4:0]  i_ra_a, i_ra_b; // register ports of the first cycle
    reg        i_agu_dst;      // the first cycle addresses the destination operand
    reg        i_ferr;         // a word of the instruction came with a fetch bus error
    reg [23:0] i_fa;           // at this address

    assign dbg_insn_pc = i_pc;
    assign dbg_insn_op = i_op;

    // extension word k (0..3)
    // verilator lint_off UNUSEDSIGNAL
    function [15:0] extw; input [63:0] e; input [1:0] k;
        case (k) 2'd0: extw = e[63:48]; 2'd1: extw = e[47:32]; 2'd2: extw = e[31:16]; default: extw = e[15:0]; endcase
    endfunction
    // verilator lint_on UNUSEDSIGNAL
    wire [15:0] x0 = i_ext[63:48];

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Sequencer state
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    localparam [4:0]
        ST_IDLE  = 5'd0,   // no instruction
        ST_RST   = 5'd1,   // reset: read SSP and PC vectors
        ST_FIRST = 5'd2,   // first cycle of an instruction
        ST_SRCX  = 5'd3,   // source d8(An,Xn) / d8(PC,Xn): add the index, start the access
        ST_SRC   = 5'd4,   // source memory access
        ST_DSTS  = 5'd5,   // destination: start the access
        ST_DSTX  = 5'd6,   // destination d8(An,Xn): add the index, start the access
        ST_DST   = 5'd7,   // destination read (read-modify-write) or write
        ST_WR    = 5'd8,   // destination write of a read-modify-write
        ST_EXG2  = 5'd9,   // EXG: second register
        ST_EXC   = 5'd10,  // exception sequence in nx68_trap
        ST_HALT  = 5'd11,  // stopped (STOP)
        ST_EAX   = 5'd12,  // control EA d8(An,Xn) / d8(PC,Xn): add the index
        ST_PUSH  = 5'd13,  // push a long word (BSR, JSR, PEA, LINK): start
        ST_PUSHW = 5'd14,  // push: wait
        ST_POP   = 5'd15,  // RTS: pop the return address
        ST_UNLK  = 5'd16,  // UNLK: pop An
        ST_LINK2 = 5'd17,  // LINK: An = SP
        ST_LINK3 = 5'd18,  // LINK: SP = SP + d16
        ST_MOVEM = 5'd19,  // MOVEM transfers
        ST_MOVEP = 5'd20,  // MOVEP byte transfers
        ST_MUL   = 5'd21,
        ST_DIV   = 5'd22,
        ST_RTE   = 5'd23,  // RTE / RTR in nx68_trap
        ST_RSTI  = 5'd24,  // RESET instruction in nx68_trap
        ST_SH    = 5'd25,  // shift with the count in a register: shift
        ST_CHK   = 5'd26,  // CHK: trap or not, from the comparison registered before
        ST_DFLT  = 5'd27;  // halted by a double bus fault, until reset

    reg [4:0]  st;
    reg        st_new;     // first cycle in st
    reg [4:0]  st_n;       // next state (combinational)

    // Operand registers
    reg [31:0] opa;        // source value / control address
    reg [31:0] opb;        // destination value (read-modify-write)
    reg [31:0] res;        // result waiting to be written
    reg [31:0] ea;         // address of the operand being accessed
    reg [15:0] mm;         // MOVEM: registers still to transfer
    reg [3:0]  mm_last;    // MOVEM: register of the transfer that is completing
    reg [2:0]  mp;         // MOVEP: byte transfers started
    reg        t_start;    // trace bit when the instruction started
    reg        t_exc;      // trace after the exception sequence that is running

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Operand classification
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    wire [2:0] s_m = i_sea[5:3], s_r = i_sea[2:0];
    wire [2:0] d_m = i_dea[5:3], d_r = i_dea[2:0];

    wire src_ea   = (i_sk == SK_EA);
    wire src_imm  = src_ea && (i_sea == 6'o74);
    wire src_reg  = src_ea && (s_m <= 3'd1);
    wire src_mem  = src_ea && (s_m >= 3'd2) && !src_imm;
    wire dst_ea   = (i_dk == DK_EA);
    wire dst_imm  = dst_ea && (i_dea == 6'o74);
    wire dst_reg  = dst_ea && (d_m <= 3'd1);
    wire dst_mem  = dst_ea && (d_m >= 3'd2) && !dst_imm;
    wire is_move  = (i_cls == C_OP) && (i_alu == ALU_OP_PASS_A) && src_ea && dst_ea && !i_rmw;

    // classes that use the generic operand fetch (source, then destination)
    wire gen = (i_cls == C_OP)  || (i_cls == C_CMPM) || (i_cls == C_XMEM) ||
               (i_cls == C_MUL) || (i_cls == C_DIV)  || (i_cls == C_CHK);
    // classes whose source EA is a control address, not an operand
    wire ctl = (i_cls == C_LEA) || (i_cls == C_PEA) || (i_cls == C_JMP) ||
               (i_cls == C_JSR) || (i_cls == C_MOVEM);

    // immediate operand of the given size. An immediate source (and BTST's
    // immediate destination) always starts at extension word 0: nothing
    // precedes it (checked over all opcodes).
    // verilator lint_off UNUSEDSIGNAL
    function [31:0] immv; input [63:0] e; input [1:0] sz;
        if (sz == SIZE_LONG)      immv = e[63:32];
        else if (sz == SIZE_WORD) immv = {16'd0, e[63:48]};
        else                      immv = {24'd0, e[55:48]};
    endfunction
    // verilator lint_on UNUSEDSIGNAL

    // MOVEM: next register (-(An) stores A7 first; the mask is reversed). The
    // index of the lowest set bit of mm is kept in a register, updated when mm
    // is loaded and when a transfer clears that bit, so the register file's
    // read address does not wait for a 16-bit priority encoder.
    wire        mm_pd  = (s_m == 3'd4);
    // verilator lint_off UNUSEDSIGNAL
    function [3:0] lowest; input [15:0] m;
        integer k;
        begin
            lowest = 4'd0;
            for (k = 15; k >= 0; k = k - 1) if (m[k]) lowest = k[3:0];
        end
    endfunction
    // verilator lint_on UNUSEDSIGNAL
    reg  [3:0]  mm_i;                        // lowest set bit of mm
    wire [15:0] mm_rest = mm & (mm - 16'd1); // mm without that bit
    wire [3:0]  mm_reg  = mm_pd ? ~mm_i : mm_i;
    wire [2:0]  mm_step = (i_size == SIZE_LONG) ? 3'd4 : 3'd2;

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Register port and AGU operand selection: a function of the sequencer
    // state and the instruction only (the sequencer itself reads the AGU)
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    reg        agu_dst; // 0: source operand, 1: destination operand
    reg        agu_idx; // second step of an indexed mode: ea + Xn
    reg [2:0]  agu_sp;  // special address arithmetic

    localparam [2:0] AS_NONE = 3'd0, AS_M4 = 3'd1, AS_P4 = 3'd2, AS_LINK = 3'd3,
                     AS_EA_MSTEP = 3'd4, AS_EA_PSTEP = 3'd5, AS_EA_P2 = 3'd6, AS_EA_P4 = 3'd7;

    wire s_indexed = (s_m == 3'd6) || (s_m == 3'd7 && s_r == 3'd3);
    // verilator lint_off UNUSEDSIGNAL
    wire [15:0] sx0 = extw(i_ext, i_src_ext); // only the index register
    wire [15:0] dx0 = extw(i_ext, i_dst_ext); // fields (bits 15:12) are read
    // verilator lint_on UNUSEDSIGNAL

    // the first cycle's ports are chosen from the packet as E takes it and
    // kept in i_ra_a, i_ra_b and i_agu_dst, so that the register file's read
    // address in ST_FIRST comes from a register.
    wire [2:0] p_sm = pk_sea[5:3], p_sr = pk_sea[2:0];
    wire [2:0] p_dm = pk_dea[5:3], p_dr = pk_dea[2:0];
    wire p_src_mem = (pk_sk == SK_EA) && (p_sm >= 3'd2) && (pk_sea != 6'o74);
    wire p_dst_mem = (pk_dk == DK_EA) && (p_dm >= 3'd2) && (pk_dea != 6'o74);
    reg  [4:0] p_ra_a, p_ra_b;
    reg        p_agu_dst;
    always @(*) begin
        p_ra_a = {2'b01, p_sr};         // An of the source EA
        p_ra_b = {1'b0, p_sm[0], p_sr}; // source register
        p_agu_dst = 1'b0;
        case (pk_cls)
            C_OP, C_CMPM, C_XMEM, C_MUL, C_DIV, C_CHK: begin
                if (p_src_mem)      p_ra_a = {2'b01, p_sr};
                else if (p_dst_mem) begin p_ra_a = {2'b01, p_dr}; p_agu_dst = 1'b1; end
                else                p_ra_a = {1'b0, p_dm[0], p_dr};
            end
            C_DBCC: p_ra_a = {2'b00, p_dr};
            C_EXG: begin
                p_ra_a = {1'b0, pk_sea[3], pk_sea[2:0]}; // Rx
                p_ra_b = {1'b0, pk_dea[3], pk_dea[2:0]}; // Ry
            end
            C_BSR, C_RTS, C_RTR: p_ra_a = 5'd15;
            C_LINK: begin p_ra_a = 5'd15; p_ra_b = {2'b01, p_dr}; end
            C_UNLK:       p_ra_a = {2'b01, p_dr};
            C_USP:        p_ra_a = pk_dir ? 5'd18 : {2'b01, p_dr};
            C_MOVEP:      p_ra_b = {2'b00, p_dr}; // Dn
            default: ; // control EA: An of the source EA
        endcase
    end

    always @(*) begin
        ra_a    = {2'b01, s_r};        // An of the source EA
        ra_b    = {1'b0, s_m[0], s_r}; // source register
        agu_dst = 1'b0;
        agu_idx = 1'b0;
        agu_sp  = AS_NONE;
        case (st)
            ST_FIRST: begin
                ra_a = i_ra_a; ra_b = i_ra_b; agu_dst = i_agu_dst;
                case (i_cls)
                    C_BSR, C_LINK: agu_sp = AS_M4;
                    C_RTS, C_UNLK: agu_sp = AS_P4;
                    default: ;
                endcase
            end
            ST_SRCX: begin agu_idx = 1'b1; ra_b = {1'b0, sx0[15], sx0[14:12]}; end
            ST_EAX:  begin agu_idx = 1'b1; ra_b = {1'b0, sx0[15], sx0[14:12]}; end
            ST_SRC:  ra_a = {1'b0, d_m[0], d_r}; // destination register
            ST_DSTS, ST_DST, ST_WR: begin agu_dst = 1'b1; ra_a = {2'b01, d_r}; end
            ST_DSTX: begin agu_dst = 1'b1; agu_idx = 1'b1; ra_b = {1'b0, dx0[15], dx0[14:12]}; end
            ST_RST:  agu_sp = AS_EA_P4; // reset vectors: ea + 4
            ST_PUSH: begin ra_a = 5'd15; agu_sp = AS_M4; end
            ST_POP:  agu_sp = AS_EA_P4;
            ST_LINK2: ra_a = 5'd15;
            ST_LINK3: begin ra_a = 5'd15; agu_sp = AS_LINK; end
            ST_MOVEM: begin ra_b = {1'b0, mm_reg}; agu_sp = mm_pd ? AS_EA_MSTEP : AS_EA_PSTEP; end
            ST_MOVEP: begin ra_a = {2'b00, d_r}; agu_sp = AS_EA_P2; end
            ST_MUL, ST_DIV, ST_CHK: ra_a = {2'b00, d_r};
            ST_SH:   ra_a = {1'b0, d_m[0], d_r}; // the register to shift
            default: ;
        endcase
    end

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Address generation: the operand selected by agu_dst, or a special
    // sum (stack pointer, MOVEM / MOVEP address steps, LINK displacement)
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    wire [2:0]  am    = agu_dst ? d_m : s_m;
    wire [2:0]  ar    = agu_dst ? d_r : s_r;
    wire [1:0]  aext  = agu_dst ? i_dst_ext : i_src_ext;
    wire [1:0]  asz   = agu_dst ? i_size : i_ssz;
    wire [15:0] ax0   = extw(i_ext, aext);
    wire [15:0] ax1   = extw(i_ext, aext + 2'd1);
    wire [2:0]  astep = (asz == SIZE_BYTE) ? ((ar == 3'd7) ? 3'd2 : 3'd1) :
                        (asz == SIZE_WORD) ? 3'd2 : 3'd4;
    wire [31:0] xn    = ax0[11] ? rd_b : {{16{rd_b[15]}}, rd_b[15:0]}; // index register

    // The address is a_base + a_off; which base and which offset is decided
    // on a few bits first, then each is one multiplexer.
    localparam [1:0] AB_RDA  = 2'd0, AB_EA   = 2'd1, AB_ZERO = 2'd2, AB_PCX = 2'd3;
    localparam [2:0] AO_ZERO = 3'd0, AO_STEP = 3'd1, AO_D16  = 3'd2, AO_D8  = 3'd3, AO_ABSL = 3'd4,
                     AO_XN   = 3'd5, AO_LINK = 3'd6;
    reg [1:0] ab_s;
    reg [2:0] ao_s;
    reg [2:0] a_k;  // AO_STEP: +a_k or -a_k (1, 2, 4)
    reg       a_neg;
    always @(*) begin
        ab_s = AB_RDA; ao_s = AO_ZERO; a_k = 3'd4; a_neg = 1'b0;
        case (agu_sp)
            AS_M4:       begin ao_s = AO_STEP; a_neg = 1'b1; end
            AS_P4:       ao_s = AO_STEP;
            AS_LINK:     ao_s = AO_LINK;
            AS_EA_MSTEP: begin ab_s = AB_EA; ao_s = AO_STEP; a_k = mm_step; a_neg = 1'b1; end
            AS_EA_PSTEP: begin ab_s = AB_EA; ao_s = AO_STEP; a_k = mm_step; end
            AS_EA_P2:    begin ab_s = AB_EA; ao_s = AO_STEP; a_k = 3'd2; end
            AS_EA_P4:    begin ab_s = AB_EA; ao_s = AO_STEP; end
            default: begin
                if (agu_idx) begin
                    ab_s = AB_EA; ao_s = AO_XN; // base + d8 from the first step
                end else case (am)
                    // (An)+: the sum is the updated An; CMPM.l from an odd
                    // address keeps An + 2
                    3'd3: begin
                        ao_s = AO_STEP;
                        a_k  = (i_cls == C_CMPM && asz == SIZE_LONG && rd_a[0]) ? 3'd2 : astep;
                    end
                    3'd4: begin ao_s = AO_STEP; a_k = astep; a_neg = 1'b1; end // -(An)
                    3'd5: ao_s = AO_D16; // d16(An)
                    3'd6: ao_s = AO_D8;  // d8(An,Xn), first step
                    3'd7: case (ar)
                              3'd0: begin ab_s = AB_ZERO; ao_s = AO_D16;  end
                              3'd1: begin ab_s = AB_ZERO; ao_s = AO_ABSL; end
                              3'd2: begin ab_s = AB_PCX;  ao_s = AO_D16;  end
                              3'd3: begin ab_s = AB_PCX;  ao_s = AO_D8;   end
                              default: ;
                          endcase
                    default: ; // (An)
                endcase
            end
        endcase
    end

    reg [31:0] a_base, a_off;
    always @(*) begin
        case (ab_s)
            AB_EA:   a_base = ea;
            AB_ZERO: a_base = 32'd0;
            AB_PCX:  a_base = i_pcx;
            default: a_base = rd_a;
        endcase
        case (ao_s)
            AO_STEP: a_off = a_neg ? {29'h1FFFFFFF, 3'd0 - a_k} : {29'd0, a_k};
            AO_D16:  a_off = {{16{ax0[15]}}, ax0};
            AO_D8:   a_off = {{24{ax0[7]}}, ax0[7:0]};
            AO_ABSL: a_off = {ax0, ax1};
            AO_XN:   a_off = xn;
            AO_LINK: a_off = {{16{x0[15]}}, x0};
            default: a_off = 32'd0;
        endcase
    end
    wire [31:0] a_sum  = a_base + a_off;
    wire [31:0] a_addr = (!agu_idx && am == 3'd3) ? rd_a : a_sum;
    wire        a_indexed = (am == 3'd6) || (am == 3'd7 && ar == 3'd3);
    wire        a_upd  = !agu_idx && (am == 3'd3 || am == 3'd4);  // An is updated
    wire        a_pc   = (am == 3'd7) && (ar == 3'd2 || ar == 3'd3);
    wire        a_odd  = a_addr[0] && (asz != SIZE_BYTE);

    // Fault commit rule: is the An update kept
    // when this access takes an address error, and to what value?
    wire keep_on_fault = (i_cls == C_CMPM) ? !agu_dst :
                         (i_cls == C_XMEM) ? (i_size != SIZE_LONG) :
                         (agu_dst && is_move) ? (am == 3'd4 && i_size != SIZE_LONG) :
                         (am == 3'd4 || asz != SIZE_LONG);

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Memory engine: one byte / word / long access, 16 bits at a time
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    reg        go;       // start an access this cycle (from the sequencer)
    reg [31:0] go_addr;
    reg        go_rw;    // 1: read
    reg [1:0]  go_sz;
    reg [31:0] go_wd;
    reg        go_prog;  // program space: a PC-relative operand, the reset vectors

    reg        me_act, me_lo, me_rw, me_long, me_byte, me_prog;
    reg [23:0] me_a, me_a2;
    reg [31:0] me_wd;
    reg [15:0] me_hi;

    // last cycle's bus: an identical request right after an acknowledged one would
    // not be seen as a new transaction, so it is delayed by a cycle.
    reg        lq_req, lq_rw;
    reg [23:0] lq_a;
    reg [1:0]  lq_sz;

    wire [1:0] go_bsz  = (go_sz == SIZE_BYTE) ? SIZE_BYTE : SIZE_WORD;
    wire       go_same = lq_req && (go_addr[23:0] == lq_a) && (go_rw == lq_rw) && (go_bsz == lq_sz);
    wire       go_now  = go && !go_same; // otherwise the request goes out next cycle
    wire       me_bus  = me_act;
    wire       me_ack  = me_bus && data_ack;
    wire       me_sw   = me_ack && me_long && !me_lo;  // high word done, low word next
    wire       me_done = me_ack && (!me_long || me_lo);
    wire       me_berr = me_bus && !berr_n;

    wire [15:0] go_wlane = (go_sz == SIZE_BYTE) ? {go_wd[7:0], go_wd[7:0]} :
                           (go_sz == SIZE_LONG) ? go_wd[31:16] : go_wd[15:0];
    wire [15:0] me_wlane = me_byte ? {me_wd[7:0], me_wd[7:0]} :
                           (me_long && !me_lo && !me_sw) ? me_wd[31:16] : me_wd[15:0];

    wire        e_req   = go_now || me_bus;
    // A transaction starts with a request put out at once, with the low word
    // of a long access (its address follows the high word's acknowledge), and
    // with a request delayed by a cycle (the bus was idle in that cycle)
    wire        e_start = go_now || me_sw || (me_bus && !lq_req);
    wire [23:0] e_addr  = go_now ? go_addr[23:0] : (me_sw || me_lo) ? me_a2 : me_a;
    wire        e_rw    = go_now ? go_rw : me_rw;
    wire [15:0] e_wdata = go_now ? go_wlane : me_wlane;
    wire [1:0]  e_size  = go_now ? go_bsz : (me_byte ? SIZE_BYTE : SIZE_WORD);
    wire        e_prog  = go_now ? go_prog : me_prog;

    // Read data of the completing access
    wire [7:0]  me_rbyte = me_a[0] ? data_rdata[7:0] : data_rdata[15:8];
    wire [31:0] me_rd    = me_long ? {me_hi, data_rdata} :
                           me_byte ? {24'd0, me_rbyte} : {16'd0, data_rdata};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            me_act  <= 1'b0; me_lo   <= 1'b0; me_rw <= 1'b1;  me_prog <= 1'b0;
            me_long <= 1'b0; me_byte <= 1'b0; me_a  <= 24'd0; me_a2   <= 24'd0;
            me_wd   <= 32'd0; me_hi  <= 16'd0;
        end else begin
            if (go) begin
                me_act  <= 1'b1;
                me_lo   <= 1'b0;
                me_rw   <= go_rw;
                me_prog <= go_prog;
                me_long <= (go_sz == SIZE_LONG);
                me_byte <= (go_sz == SIZE_BYTE);
                me_a    <= go_addr[23:0];
                me_a2   <= go_addr[23:0] + 24'd2;
                me_wd   <= go_wd;
            end else begin
                if (me_sw) begin
                    me_lo <= 1'b1;
                    me_hi <= data_rdata;
                end
                if (me_done || me_berr)
                    me_act <= 1'b0;
            end
        end
    end

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Exception engine and data port ownership
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    reg        exc_go; // start an exception sequence (from the sequencer)
    reg        rte_go;
    reg        rst_go;
    reg [7:0]  x_vec;
    reg [31:0] x_pc;
    reg [15:0] x_sr;
    reg [31:0] x_fa;
    reg        x_rw, x_in, x_g0;
    reg [2:0]  x_fc;
    reg        x_irq;  // the sequence is an interrupt
    reg        x_sup;  // the faulted access was supervisor whatever S was
    reg [2:0]  x_lvl;  // of this level

    wire        t_req, t_rw, t_mstart, t_done, t_pc_en, t_sr_en, t_sp_we, t_busy, t_iack;
    wire        t_fault, t_fault_odd;
    wire [23:0] t_addr;
    wire [15:0] t_wdata, t_sr;
    wire [31:0] t_pc, t_sp_wd;

    nx68_trap #(.IACK(IACK)) u_trap (
        .clk(clk),
        .rst_n(rst_n),
        .start_exc(exc_go),
        .start_rte(rte_go),
        .start_reset(rst_go),
        .rtr(i_cls == C_RTR),
        .sp(exc_go ? ssp : cur_sp),
        // IR: i_op, which cannot change while an exception sequence runs
        .vec(x_vec),
        .irq(x_irq),
        .lvl(x_lvl),
        .ret_pc(x_pc),
        .sr(x_sr),
        .ir(i_op),
        .fa(x_fa),
        .fa_rw(x_rw),
        .fa_in(x_in),
        .fa_fc(x_fc),
        .group0(x_g0),
        .sp_we(t_sp_we),
        .sp_wd(t_sp_wd),
        .mem_req(t_req),
        .mem_rw(t_rw),
        .mem_addr(t_addr),
        .mem_wdata(t_wdata),
        .mem_start(t_mstart),
        .mem_ack(data_ack),
        .mem_rdata(data_rdata),
        .mem_berr(!berr_n),
        .mem_iack(t_iack),
        .fault(t_fault),
        .fault_odd(t_fault_odd),
        .done(t_done),
        .new_pc(t_pc),
        .new_pc_we(t_pc_en),
        .new_sr(t_sr),
        .new_sr_we(t_sr_en),
        .reset_out(reset_out),
        .busy(t_busy)
    );

    // the data port is the exception engine's while it is busy (word accesses)

    assign data_req   = t_busy ? t_req     : e_req;
    assign data_start = t_busy ? t_mstart  : e_start;
    assign data_rw    = t_busy ? t_rw      : e_rw;
    assign data_addr  = t_busy ? t_addr    : e_addr;
    assign data_wdata = t_busy ? t_wdata   : e_wdata;
    assign data_size  = t_busy ? SIZE_WORD : e_size;

    // function code, as on the 68000: data space, or program space for
    // PC-relative operands and the reset vectors; S as the accesses are made
    // (an exception sequence is supervisor from its first access on, RTR's
    // pops are user data in user mode); CPU space for an interrupt acknowledge
    wire   d_prog  = !t_busy && e_prog;
    assign data_fc = t_iack ? 3'b111 : {s_flag, d_prog, !d_prog};

    // TAS reads and writes its operand as one indivisible cycle on a 68000:
    // its two transactions are marked, for bus wrappers
    assign data_lock = !t_busy && (i_cls == C_OP) && (i_alu == ALU_OP_TAS);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            lq_req <= 1'b0; lq_rw <= 1'b1; lq_a <= 24'd0; lq_sz <= 2'd0;
        end else begin
            lq_req <= data_req; lq_rw <= data_rw; lq_a <= data_addr; lq_sz <= data_size;
        end
    end

    // supervisor stack during reset and exception processing
    assign s_flag = (st == ST_RST) || (st == ST_EXC) || sr[SR_S_BIT];

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Interrupts, multiplier, divider
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // IPL may come from outside the clock domain: each bit passes two
    // flip-flops (ipl_s1, ipl_s2), and, as on the 68000, a new level is
    // accepted only when two consecutive synchronised samples agree. The bits
    // of a changing level can arrive in different cycles; read at once, they
    // could show for a cycle a level nobody drove, 7 (an NMI) included.
    // Level 7 is edge-triggered: a rise to 7 sets nmi, which holds the request
    // until it is taken, as level 7 even if IPL has left 7 by then.
    reg [2:0] ipl_s1, ipl_s2, ipl_s3;
    reg [2:0] ipl, ipl_prev; // accepted level
    reg       nmi;
    reg       irq_take;
    wire [2:0] irq_lvl = nmi ? 3'd7 : ipl; // the level of an interrupt taken now
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ipl_s1 <= 3'b111; ipl_s2 <= 3'b111; ipl_s3 <= 3'b111;
            ipl <= 3'd0; ipl_prev <= 3'd0; nmi <= 1'b0;
        end else begin
            ipl_s1 <= ipl_n; ipl_s2 <= ipl_s1; ipl_s3 <= ipl_s2;
            if (ipl_s2 == ipl_s3) ipl <= ~ipl_s2;
            ipl_prev <= ipl;
            if (ipl == 3'd7 && ipl_prev != 3'd7) begin
                nmi <= 1'b1;
            end else if (irq_take && nmi) begin
                nmi <= 1'b0;
            end
        end
    end

    reg         mul_go, div_go;
    wire [31:0] mul_res;
    wire        mul_rdy;
    wire [15:0] div_q, div_r;
    wire        div_z, div_ovf, div_rdy;

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Datapath: ALU, shifter, condition
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // operands: a register in the first cycle, the immediate, the memory value
    // as it arrives, or the latched value afterwards
    localparam [2:0] OA_OPA  = 3'd0, OA_RDB  = 3'd1, OA_IMM = 3'd2, OA_MERD = 3'd3, OA_Q = 3'd4,
                     OA_SR   = 3'd5, OA_ZERO = 3'd6;
    localparam [2:0] OB_OPB  = 3'd0, OB_RDA  = 3'd1, OB_IMM = 3'd2, OB_MERD = 3'd3, OB_SR = 3'd4,
                     OB_ZERO = 3'd5;

    wire [2:0] oa_s = (i_sk == SK_QUICK) ? OA_Q : (i_sk == SK_SR) ? OA_SR :
                      (i_sk != SK_EA) ? OA_ZERO : src_imm ? OA_IMM :
                      src_reg ? ((st == ST_FIRST) ? OA_RDB : OA_OPA) :
                      (st == ST_SRC) ? OA_MERD : OA_OPA;
    wire [2:0] ob_s = (i_dk == DK_CCR || i_dk == DK_SR) ? OB_SR : (i_dk != DK_EA) ? OB_ZERO :
                      dst_reg ? OB_RDA : dst_imm ? OB_IMM : (st == ST_DST) ? OB_MERD : OB_OPB;

    reg  [31:0] alu_a0, alu_a, alu_b;
    always @(*) begin
        case (oa_s)
            OA_RDB:  alu_a0 = rd_b;
            OA_IMM:  alu_a0 = immv(i_ext, i_ssz);
            OA_MERD: alu_a0 = me_rd;
            OA_Q:    alu_a0 = {{24{i_q[7]}}, i_q};
            OA_SR:   alu_a0 = {16'd0, sr};
            OA_ZERO: alu_a0 = 32'd0;
            default: alu_a0 = opa;
        endcase
        alu_a = (i_sext && i_ssz == SIZE_WORD) ? {{16{alu_a0[15]}}, alu_a0[15:0]} : alu_a0;
        case (ob_s)
            OB_RDA:  alu_b = rd_a;
            OB_IMM:  alu_b = immv(i_ext, i_size);
            OB_MERD: alu_b = me_rd;
            OB_SR:   alu_b = {16'd0, sr};
            OB_ZERO: alu_b = 32'd0;
            default: alu_b = opb;
        endcase
    end

    wire [31:0] alu_res;
    wire [4:0]  alu_ccr;
    nx68_alu #(.ENABLE_BCD(ENABLE_BCD)) u_alu (
        .op(i_alu),
        .size(i_size),
        .a(alu_a),
        .b(alu_b),
        .ccr_in(sr[4:0]),
        .res(alu_res),
        .ccr(alu_ccr)
    );

    wire [31:0] sh_res;
    wire [4:0]  sh_ccr;
    nx68_shift u_shift (
        .op(i_alu),
        .size(i_size),
        .cnt((i_sk == SK_QUICK) ? i_q[5:0] : opa[5:0]),
        .val(alu_b),
        .x_in(sr[CCR_X_BIT]),
        .res(sh_res),
        .ccr(sh_ccr)
    );

    nx68_mul #(.FAST_MUL(FAST_MUL)) u_mul (
        .clk(clk),
        .rst_n(rst_n),
        .start(mul_go),
        .muls(i_dir),
        .multiplier(alu_a[15:0]),
        .multiplicand(rd_a[15:0]),
        .prod(mul_res),
        .done(mul_rdy)
    );

    nx68_div u_div (
        .clk(clk),
        .rst_n(rst_n),
        .start(div_go),
        .divs(i_dir),
        .divisor(alu_a[15:0]),
        .dividend(rd_a),
        .quot(div_q),
        .rem(div_r),
        .dz(div_z),
        .ovf(div_ovf),
        .done(div_rdy)
    );

    // verilator lint_off UNUSEDSIGNAL
    function cond_true; input [3:0] c; input [4:0] f; // f = {X,N,Z,V,C}
        reg n, z, v, cc;
        begin
            n = f[3]; z = f[2]; v = f[1]; cc = f[0];
            case (c)
                4'h0: cond_true = 1'b1;           4'h1:    cond_true = 1'b0;
                4'h2: cond_true = !cc && !z;      4'h3:    cond_true = cc || z;
                4'h4: cond_true = !cc;            4'h5:    cond_true = cc;
                4'h6: cond_true = !z;             4'h7:    cond_true = z;
                4'h8: cond_true = !v;             4'h9:    cond_true = v;
                4'hA: cond_true = !n;             4'hB:    cond_true = n;
                4'hC: cond_true = n == v;         4'hD:    cond_true = n != v;
                4'hE: cond_true = !z && (n == v); default: cond_true = z || (n != v);
            endcase
        end
    endfunction
    // verilator lint_on UNUSEDSIGNAL

    wire cc_true = cond_true(i_cond, sr[4:0]);

    wire [31:0] op_res = (i_fu == FU_SHIFT)   ? sh_res :
                         (i_fu == FU_SCC)     ? {24'd0, {8{cc_true}}} : alu_res;
    wire [4:0]  op_ccr = (i_ccr == CCR_SHIFT) ? sh_ccr : alu_ccr;

    // byte enables of a data/address register write of the operation size
    wire [3:0] size_be = (i_size == SIZE_BYTE) ? 4'b0001 : (i_size == SIZE_WORD) ? 4'b0011 : 4'b1111;

    // CHK: Dn (port A) against the bound (source), registered for ST_CHK
    wire chk_neg = rd_a[15];
    wire chk_gt  = $signed(rd_a[15:0]) > $signed(alu_a[15:0]);
    reg  chk_neg_q, chk_trap_q;

    // MOVEP: byte k of Dn, most significant first
    wire [7:0] mp_byte = (i_size == SIZE_LONG) ?
                         ((mp == 3'd0) ? opa[31:24] : (mp == 3'd1) ? opa[23:16] :
                          (mp == 3'd2) ? opa[15:8]  : opa[7:0]) :
                         ((mp == 3'd0) ? opa[15:8]  : opa[7:0]);
    wire       mp_last = (i_size == SIZE_LONG) ? (mp == 3'd4) : (mp == 3'd2); // all started

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Sequencer
    //
    // the sequencer only decides which state comes next, which write enables
    // are active and which source each datapath value is taken from (the *_s
    // selects). The values themselves are selected once, in section 11, so
    // each is a single multiplexer however many states use it.
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    localparam [2:0] PC_NPC   = 3'd0,  PC_TGT   = 3'd1, PC_OPA  = 3'd2, PC_MERD  = 3'd3, PC_TPC  = 3'd4;
    localparam [3:0] WD_RES   = 4'd0,  WD_ASUM  = 4'd1, WD_RDA  = 4'd2, WD_RDB   = 4'd3, WD_MERD = 4'd4,
                     WD_OPA   = 4'd5,  WD_EA    = 4'd6, WD_DBCC = 4'd7, WD_MUL   = 4'd8, WD_DIV  = 4'd9,
                     WD_TRAP  = 4'd10, WD_MOVEP = 4'd11;
    localparam [1:0] GA_AADDR = 2'd0,  GA_ASUM  = 2'd1, GA_RDA  = 2'd2, GA_EA    = 2'd3;
    localparam [2:0] GW_RES   = 3'd0,  GW_NPC   = 3'd1, GW_OPA  = 3'd2, GW_RDB   = 3'd3, GW_RREG = 3'd4,
                     GW_MP    = 3'd5;
    localparam [1:0] EN_ASUM  = 2'd0,  EN_AADDR = 2'd1, EN_RDA  = 2'd2, EN_OPA   = 2'd3;
    localparam [1:0] RET_PC   = 2'd0,  RET_PC2  = 2'd1, RET_PC4 = 2'd2, RET_NPC  = 2'd3;
    localparam [1:0] FA_GO    = 2'd0,  FA_PC    = 2'd1, FA_BUS  = 2'd2, FA_FETCH = 2'd3;
    localparam [1:0] SR_CCR   = 2'd0,  SR_RES   = 2'd1, SR_X0   = 2'd2, SR_T     = 2'd3;
    localparam [2:0] CC_OP    = 3'd0,  CC_RES   = 3'd1, CC_MVNZ = 3'd2, CC_MVNZK = 3'd3, CC_CHK  = 3'd4,
                     CC_MUL   = 3'd5,  CC_DIVV  = 3'd6, CC_DIV  = 3'd7;

    reg        done;       // instruction completes this cycle (PC = nx_pc)
    reg        halt_after; // and stops (STOP)
    reg        redir;      // redirect the fetch to nx_pc
    reg [2:0]  pc_s;       // nx_pc: next PC, redirect target, jump target
    reg [3:0]  wd_s;       // register write data
    reg [1:0]  ga_s;       // address of the access (and of its address error)
    reg [2:0]  gw_s;       // write data of the access
    reg        ea_ld;      // load ea
    reg [1:0]  en_s;
    reg        opa_ld;     // load opa with the control address (opa_nx)
    reg        exc_now;    // the instruction raises an exception this cycle
    reg [7:0]  exc_vec;
    reg        exc_g0;
    reg [1:0]  ret_s;      // PC stacked by the exception
    reg [1:0]  fa_s;       // fault address of a group-0 exception
    reg        exc_rw, exc_prog;
    reg        exc_in;     // the fault is not an instruction's (exception processing)
    reg        exc_sup;    // in supervisor data space
    reg        exc_keep;   // keep the PC to stack of the sequence it ends
    reg [1:0]  sr_s;       // SR write: CCR only, or the whole SR from a source
    reg [2:0]  cc_s;       // CCR value of an SR_CCR write
    reg        trace_take;
    reg        sr_whole;   // the whole SR (not only the CCR) is written this cycle
    reg [31:0] nx_pc;

    // Trace uses T as the instruction started; interrupts are checked against the
    // mask the completing instruction leaves behind. Trace is taken first.
    wire trace_after = (st == ST_FIRST) ? sr[SR_T_BIT] : t_start;

    // Exception from the instruction's first cycle
    wire first_exc = (i_cls == C_ILLEGAL) || (i_cls == C_LINEA) || (i_cls == C_LINEF) ||
                     (i_priv && !sr[SR_S_BIT]);
    wire [7:0] first_vec = (i_cls == C_LINEA) ? 8'd10 : (i_cls == C_LINEF) ? 8'd11 :
                           (i_cls == C_ILLEGAL) ? 8'd4 : 8'd8;

    // MOVEM: address of the next transfer (-(An) pre-decrements)
    // verilator lint_off UNUSEDSIGNAL
    wire [31:0] mm_addr = mm_pd ? a_sum : ea; // only bit 0 is read (odd address)
    // verilator lint_on UNUSEDSIGNAL
    // MOVEM from (d16,PC) / (d8,PC,Xn): program space
    wire        mm_prog = (s_m == 3'd7) && (s_r == 3'd2 || s_r == 3'd3);

    // bit 0 of each jump target, indexed by pc_s (a wire, not a function: the
    // sequencer must be sensitive to the targets)
    wire [4:0] tgt_odd = {t_pc[0], me_rd[0], opa[0], i_target[0], i_npc[0]};

    // the sequencer's recurring actions are macros, not tasks: always @* does
    // not look into task bodies, so a task reading module signals would leave
    // the block insensitive to them in simulation.

    // address error: fault address and stacked PC by select
    `define ADDR_ERROR(FA, RW, PROG, RET) begin                                  \
        exc_now = 1'b1; exc_vec = 8'd3; exc_g0 = 1'b1; fa_s = (FA);              \
        exc_rw = (RW); exc_prog = (PROG); ret_s = (RET);                         \
    end

    // start an access of the operand selected by agu_dst at the computed address
    `define START_ACCESS(RW_READ) begin                                          \
        ea_ld = 1'b1; en_s = EN_AADDR; ga_s = GA_AADDR;                          \
        if (a_odd)                                                               \
            `ADDR_ERROR(FA_GO, !(agu_dst && !i_rmw && is_move), a_pc,            \
                        (am == 3'd4) ? RET_PC4 : RET_PC2)                        \
        else begin                                                               \
            go = 1'b1; go_rw = (RW_READ); go_sz = asz; go_prog = a_pc;           \
        end                                                                      \
        if (a_upd && (!a_odd || keep_on_fault)) begin                            \
            we = 1'b1; wa = {2'b01, ar}; wd_s = WD_ASUM; wbe = 4'b1111;          \
        end                                                                      \
    end

    // write the result of a C_OP instruction to a register or the CCR / SR
    `define WRITE_RESULT begin                                                   \
        if (i_dk == DK_SR) begin                                                 \
            sr_we = 1'b1; sr_s = SR_RES;                                         \
        end else if (i_dk == DK_CCR) begin                                       \
            sr_we = 1'b1; sr_s = SR_CCR; cc_s = CC_RES;                          \
        end else if (i_wb && dst_reg) begin                                      \
            we  = 1'b1; wa = {1'b0, d_m[0], d_r}; wd_s = WD_RES;                 \
            wbe = d_m[0] ? 4'b1111 : size_be;                                    \
        end                                                                      \
        if (i_ccr != CCR_NONE && i_ccr != CCR_RES) begin                         \
            sr_we = 1'b1; sr_s = SR_CCR; cc_s = CC_OP;                           \
        end                                                                      \
    end

    // flags of a write-only destination (MOVE, Scc, CLR, MOVE from SR) are set
    // when the write starts. When MOVE's write takes an address error the 68000
    // has set them already, but for a long write only partly (measured from the
    // single-step vectors):
    //   register / immediate source: (An), (An)+ unchanged; d16, d8 N and Z only;
    //                                -(An), absolute: all
    //   memory source:               (An), (An)+, abs.L: N and Z of the low word,
    //                                V = C = 0; the other modes: all
    `define WRITE_FLAGS_ONLY begin                                               \
        if (i_ccr != CCR_NONE && i_ccr != CCR_RES) begin                         \
            if (!exc_now || (is_move && i_size != SIZE_LONG)) begin              \
                sr_we = 1'b1; cc_s = CC_OP;                                      \
            end else if (is_move && src_mem) begin                               \
                sr_we = 1'b1;                                                    \
                if (d_m == 3'd2 || d_m == 3'd3 || (d_m == 3'd7 && d_r == 3'd1))  \
                    cc_s = CC_MVNZ;                                              \
                else                                                             \
                    cc_s = CC_OP;                                                \
            end else if (is_move) begin                                          \
                if (d_m == 3'd4 || d_m == 3'd7) begin                            \
                    sr_we = 1'b1; cc_s = CC_OP;                                  \
                end else if (d_m == 3'd5 || d_m == 3'd6) begin                   \
                    sr_we = 1'b1; cc_s = CC_MVNZK;                               \
                end                                                              \
            end                                                                  \
        end                                                                      \
    end

    // destination phase of a generic instruction (source value is ready)
    `define DEST_PHASE begin                                                     \
        if (a_indexed) begin ea_ld = 1'b1; en_s = EN_ASUM; st_n = ST_DSTX; end   \
        else begin                                                               \
            `START_ACCESS(i_rmw)                                                 \
            st_n = ST_DST;                                                       \
            if (!i_rmw) `WRITE_FLAGS_ONLY                                        \
        end                                                                      \
    end

    // execute step of a generic instruction whose operands are ready
    // (register destination, or MUL / DIV / CHK)
    `define EXEC_STEP begin                                                      \
        case (i_cls)                                                             \
            C_MUL: st_n = ST_MUL;                                                \
            C_DIV: st_n = ST_DIV;                                                \
            C_CHK: st_n = ST_CHK;                                                \
            default: begin `WRITE_RESULT done = 1'b1; end                        \
        endcase                                                                  \
    end

    // push a long word (gw_s selects it) at SP - 4
    `define PUSH(GW) begin                                                       \
        ga_s = GA_ASUM; gw_s = (GW);                                             \
        if (a_sum[0])                                                            \
            `ADDR_ERROR(FA_GO, 1'b0, 1'b0, RET_PC2)                              \
        else begin                                                               \
            go   = 1'b1; go_rw = 1'b0;  go_sz = SIZE_LONG;                       \
            we   = 1'b1; wa    = 5'd15; wd_s  = WD_ASUM;                         \
            st_n = ST_PUSHW;                                                     \
        end                                                                      \
    end

    // jump to the target pc_s selects, or an address error if it is odd
    `define JUMP(PCS) begin                                                      \
        pc_s = (PCS);                                                            \
        if (tgt_odd[PCS])                                                        \
            `ADDR_ERROR(FA_PC, 1'b1, 1'b1, RET_PC2)                              \
        else begin done = 1'b1; redir = 1'b1; end                                \
    end

    always @(*) begin
        st_n    = st;
        we      = 1'b0; wa   = 5'd0; wd_s = WD_RES; wbe = 4'b1111;
        pc_we   = 1'b0; pc_s = PC_NPC;
        sr_we   = 1'b0; sr_s = SR_CCR; cc_s = CC_OP;
        go      = 1'b0; ga_s = GA_AADDR; go_rw = 1'b1; go_sz = SIZE_WORD; gw_s = GW_RES;
        go_prog = 1'b0;
        done    = 1'b0; halt_after = 1'b0; redir = 1'b0;
        ea_ld   = 1'b0; en_s = EN_ASUM;
        opa_ld  = 1'b0;
        exc_now = 1'b0; exc_vec = 8'd4; exc_g0   = 1'b0; ret_s = RET_PC;
        fa_s    = FA_GO; exc_rw = 1'b1; exc_prog = 1'b0;
        exc_in  = 1'b0; exc_sup = 1'b0; exc_keep = 1'b0;
        exc_go  = 1'b0; rte_go  = 1'b0; rst_go   = 1'b0;
        mul_go  = 1'b0; div_go  = 1'b0;

        case (st)
        // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
        ST_RST: begin
            // SSP from 0x000000 (ea is 0 after reset), then PC from 0x000004,
            // in supervisor program space
            pc_s = PC_MERD;
            go_prog = 1'b1;
            if (st_new) begin
                go = 1'b1; go_rw = 1'b1; go_sz = SIZE_LONG; ga_s = GA_EA;
            end
            if (me_done && !ea[2]) begin
                we = 1'b1; wa = 5'd15; wd_s = WD_MERD; // SSP (s_flag forced)
                go = 1'b1; go_rw = 1'b1; go_sz = SIZE_LONG; ga_s = GA_ASUM;
                ea_ld = 1'b1; en_s = EN_ASUM;  // ea + 4
            end
            if (me_done && ea[2]) begin
                pc_we = 1'b1; redir = 1'b1;
                st_n  = ST_IDLE;
            end
        end

        // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
        ST_FIRST: begin
            if (i_ferr) begin
                // a word of the instruction came with a bus error on its fetch
                exc_now = 1'b1; exc_vec = 8'd2; exc_g0 = 1'b1; fa_s = FA_FETCH;
                exc_rw = 1'b1; exc_prog = 1'b1; ret_s = RET_PC2;
            end else if (first_exc) begin
                exc_now = 1'b1; exc_vec = first_vec; ret_s = RET_PC;
            end else if (gen) begin
                if (src_mem) begin
                    if (a_indexed) begin ea_ld = 1'b1; en_s = EN_ASUM; st_n = ST_SRCX; end
                    else begin `START_ACCESS(1'b1) st_n = ST_SRC; end
                end else if (dst_mem)
                    `DEST_PHASE
                else if (i_fu == FU_SHIFT && i_sk == SK_EA)
                    st_n = ST_SH; // the count register is latched in opa first
                else
                    `EXEC_STEP
            end else if (ctl) begin
                // control address of LEA / PEA / JMP / JSR / MOVEM
                if (a_indexed) begin ea_ld = 1'b1; en_s = EN_ASUM; end
                else opa_ld = 1'b1;
                st_n = ST_EAX;
            end else case (i_cls)
            C_BCC: begin
                if (cc_true) `JUMP(PC_TGT)
                else done = 1'b1;
            end
            C_DBCC: begin
                if (cc_true)
                    done = 1'b1;
                else if (rd_a[15:0] != 16'd0 && i_target[0]) begin
                    // odd target: address error before Dn is decremented
                    pc_s = PC_TGT;
                    `ADDR_ERROR(FA_PC, 1'b1, 1'b1, RET_PC2)
                end else begin
                    we = 1'b1; wa = {2'b00, d_r}; wd_s = WD_DBCC; wbe = 4'b0011;
                    done = 1'b1;
                    if (rd_a[15:0] != 16'd0) begin // counter not expired: branch
                        pc_s = PC_TGT; redir = 1'b1;
                    end
                end
            end
            C_BSR:  `PUSH(GW_NPC)
            C_RTS: begin
                // pop the return address at SP
                ga_s = GA_RDA;
                if (rd_a[0])
                    `ADDR_ERROR(FA_GO, 1'b1, 1'b0, RET_PC2)
                else begin
                    go = 1'b1; go_rw = 1'b1; go_sz = SIZE_LONG;
                    ea_ld = 1'b1; en_s = EN_RDA;
                    st_n = ST_POP;
                end
            end
            C_LINK: `PUSH(GW_RDB)
            C_UNLK: begin
                // SP = An + 4, An = (An)
                ga_s = GA_RDA;
                if (rd_a[0])
                    `ADDR_ERROR(FA_GO, 1'b1, 1'b0, RET_PC2)
                else begin
                    go = 1'b1; go_rw = 1'b1; go_sz = SIZE_LONG;
                    we = 1'b1; wa = 5'd15; wd_s = WD_ASUM;
                    st_n = ST_UNLK;
                end
            end
            C_MOVEP: begin
                ea_ld = 1'b1; en_s = EN_ASUM; // An + d16
                st_n = ST_MOVEP;
            end
            C_USP: begin
                we = 1'b1; wa = i_dir ? {2'b01, d_r} : 5'd18; wd_s = WD_RDA;
                done = 1'b1;
            end
            C_EXG: begin
                we = 1'b1; wa = {1'b0, i_sea[3], i_sea[2:0]}; wd_s = WD_RDB;
                st_n = ST_EXG2;
            end
            C_NOP:  done = 1'b1;
            C_TRAP: begin exc_now = 1'b1; exc_vec = 8'd32 + {4'd0, i_q[3:0]}; ret_s = RET_NPC; end
            C_TRAPV: begin
                if (sr[CCR_V_BIT]) begin exc_now = 1'b1; exc_vec = 8'd7; ret_s = RET_NPC; end
                else done = 1'b1;
            end
            C_STOP: begin
                sr_we = 1'b1; sr_s = SR_X0;
                done = 1'b1; halt_after = 1'b1;
            end
            C_RTE: st_n = ST_RTE;
            C_RTR: begin
                // an odd SP: the pop's address error before anything is
                // popped, as for RTS (the frame goes to SSP; an odd SSP then
                // halts, as on the 68000)
                ga_s = GA_RDA;
                if (rd_a[0])
                    `ADDR_ERROR(FA_GO, 1'b1, 1'b0, RET_PC2)
                else
                    st_n = ST_RTE;
            end
            C_RESET:       st_n = ST_RSTI;
            default: begin exc_now = 1'b1; exc_vec = 8'd4; ret_s = RET_PC; end
            endcase
        end

        // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
        // Generic operand instructions
        ST_SRCX: begin
            `START_ACCESS(1'b1)
            st_n = ST_SRC;
        end

        ST_SRC: begin
            if (me_done) begin
                if (dst_mem) st_n = ST_DSTS;
                else `EXEC_STEP
            end
        end

        ST_DSTS: `DEST_PHASE

        ST_DSTX: begin
            `START_ACCESS(i_rmw)
            st_n = ST_DST;
            if (!i_rmw) `WRITE_FLAGS_ONLY
        end

        ST_DST: begin
            if (me_done) begin
                if (i_rmw) begin
                    `WRITE_RESULT // CCR (or nothing for TST / CMP)
                    if (i_wb) st_n = ST_WR;
                    else done = 1'b1;
                end else
                    done = 1'b1;
            end
        end

        ST_WR: begin
            ga_s = GA_EA; gw_s = GW_RREG;
            if (st_new) begin
                go = 1'b1; go_rw = 1'b0; go_sz = i_size;
            end else if (me_done)
                done = 1'b1;
        end

        ST_SH: `EXEC_STEP

        ST_CHK: begin
            sr_we = 1'b1; cc_s = CC_CHK;
            if (chk_trap_q) begin
                exc_now = 1'b1; exc_vec = 8'd6; ret_s = RET_NPC;
            end else done = 1'b1;
        end

        ST_MUL: begin
            if (st_new) mul_go = 1'b1;
            else if (mul_rdy) begin
                we = 1'b1; wa = {2'b00, d_r}; wd_s = WD_MUL;
                sr_we = 1'b1; cc_s = CC_MUL;
                done = 1'b1;
            end
        end

        ST_DIV: begin
            if (st_new) div_go = 1'b1;
            else if (div_rdy) begin
                if (div_z) begin
                    exc_now = 1'b1; exc_vec = 8'd5; ret_s = RET_NPC;
                end else if (div_ovf) begin
                    sr_we = 1'b1; cc_s = CC_DIVV;
                    done = 1'b1;
                end else begin
                    we = 1'b1; wa = {2'b00, d_r}; wd_s = WD_DIV;
                    sr_we = 1'b1; cc_s = CC_DIV;
                    done = 1'b1;
                end
            end
        end

        // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
        // Control address: first step result in opa (or ea + Xn now)
        ST_EAX: begin
            if (st_new && s_indexed)
                opa_ld = 1'b1; // ea + Xn
            else begin
                case (i_cls)
                C_LEA: begin
                    we = 1'b1; wa = {2'b01, d_r}; wd_s = WD_OPA;
                    done = 1'b1;
                end
                C_JMP: `JUMP(PC_OPA)
                C_PEA: st_n = ST_PUSH;
                C_JSR: begin
                    // an odd target faults before the return address is pushed
                    if (opa[0]) begin
                        pc_s = PC_OPA;
                        `ADDR_ERROR(FA_PC, 1'b1, 1'b1, RET_PC2)
                    end else st_n = ST_PUSH;
                end
                default: begin // MOVEM
                    ea_ld = 1'b1; en_s = EN_OPA;
                    st_n = ST_MOVEM;
                end
                endcase
            end
        end

        // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
        // Stack
        ST_PUSH: `PUSH((i_cls == C_PEA) ? GW_OPA : GW_NPC)

        ST_PUSHW: begin
            if (me_done) begin
                case (i_cls)
                C_BSR:  `JUMP(PC_TGT)
                C_JSR:  `JUMP(PC_OPA)
                C_LINK: st_n = ST_LINK2;
                default: done = 1'b1; // PEA
                endcase
            end
        end

        ST_POP: begin
            if (me_done) begin
                we = 1'b1; wa = 5'd15; wd_s = WD_ASUM; // SP + 4
                `JUMP(PC_MERD)
            end
        end

        ST_UNLK: begin
            if (me_done) begin
                we = 1'b1; wa = {2'b01, d_r}; wd_s = WD_MERD;
                done = 1'b1;
            end
        end

        ST_LINK2: begin
            we = 1'b1; wa = {2'b01, d_r}; wd_s = WD_RDA; // An = SP
            st_n = ST_LINK3;
        end

        ST_LINK3: begin
            we = 1'b1; wa = 5'd15; wd_s = WD_ASUM; // SP = SP + d16
            done = 1'b1;
        end

        // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
        // MOVEM: one register per access; ea holds the current address
        ST_MOVEM: begin
            ga_s = mm_pd ? GA_ASUM : GA_EA; gw_s = GW_RDB;
            if (mm == 16'd0 && !me_act) begin
                if (s_m == 3'd3 || s_m == 3'd4) begin
                    we = 1'b1; wa = {2'b01, s_r}; wd_s = WD_EA; // final address
                end
                done = 1'b1;
            end else if (!me_act || me_done) begin
                if (me_done && i_dir) begin
                    // load: word loads are sign-extended
                    we = 1'b1; wa = {1'b0, mm_pd ? ~mm_last : mm_last}; wd_s = WD_MERD;
                end
                if (mm != 16'd0) begin
                    // next transfer: -(An) pre-decrements, the others post-increment
                    if (st_new && mm_addr[0])
                        `ADDR_ERROR(FA_GO, i_dir, mm_prog, RET_PC2)
                    else begin
                        go = 1'b1; go_rw = i_dir; go_sz = i_size; go_prog = mm_prog;
                        ea_ld = 1'b1; en_s = EN_ASUM;
                    end
                end
            end
        end

        // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
        // MOVEP: bytes at An + d16, +2, +4, +6; opa holds Dn
        ST_MOVEP: begin
            ga_s = st_new ? GA_EA : GA_ASUM; gw_s = GW_MP;
            if (!me_act || me_done) begin
                if (me_done && !i_dir && mp_last) begin
                    we = 1'b1; wa = {2'b00, d_r}; wd_s = WD_MOVEP;
                    wbe = (i_size == SIZE_LONG) ? 4'b1111 : 4'b0011;
                    done = 1'b1;
                end else if (me_done && i_dir && mp_last)
                    done = 1'b1;
                else begin
                    go = 1'b1; go_rw = !i_dir; go_sz = SIZE_BYTE;
                    if (!st_new) begin ea_ld = 1'b1; en_s = EN_ASUM; end
                end
            end
        end

        // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
        ST_EXG2: begin
            we = 1'b1; wa = {1'b0, i_dea[3], i_dea[2:0]}; wd_s = WD_OPA;
            done = 1'b1;
        end

        ST_EXC: begin
            pc_s = PC_TPC;
            if (st_new) exc_go = 1'b1;
            if (t_pc_en) begin pc_we = 1'b1; redir = 1'b1; end
            if (t_sr_en) begin sr_we = 1'b1; sr_s = SR_T; end
            if (t_sp_we) begin we = 1'b1; wa = 5'd15; wd_s = WD_TRAP; wbe = 4'b1111; end
            // A bus error during a bus / address error or with an odd SSP: a
            // double bus fault. During another exception: a bus error
            // exception, its access supervisor data, not an instruction's.
            if (t_fault) begin
                if (x_g0 || t_fault_odd)
                    st_n = ST_DFLT;
                else begin
                    exc_now = 1'b1; exc_vec = 8'd2; exc_g0 = 1'b1; fa_s = FA_BUS;
                    exc_rw = data_rw; exc_in = 1'b1; exc_sup = 1'b1; exc_keep = 1'b1;
                end
            end
        end

        ST_RTE: begin
            if (st_new) rte_go = 1'b1;
            if (t_sr_en) begin sr_we = 1'b1; sr_s = SR_T; end
            if (t_sp_we) begin we = 1'b1; wa = 5'd15; wd_s = WD_TRAP; wbe = 4'b1111; end
            if (t_done) `JUMP(PC_TPC)
            // a bus error on a pop: the instruction's bus error. An odd stack
            // pointer gets here only for RTE (supervisor: SSP; RTR checks its
            // SP in its first cycle) and ends, as on the 68000, in a double
            // bus fault
            if (t_fault) begin
                if (t_fault_odd)
                    st_n = ST_DFLT;
                else begin
                    exc_now = 1'b1; exc_vec = 8'd2; exc_g0 = 1'b1; fa_s = FA_BUS;
                    exc_rw = 1'b1; ret_s = RET_PC2;
                end
            end
        end

        ST_RSTI: begin
            if (st_new) rst_go = 1'b1;
            else if (t_done) done = 1'b1;
        end

        default: ;
        endcase

        // a bus error on a reset vector: a double bus fault
        if (me_berr && st == ST_RST)
            st_n = ST_DFLT;

        // bus error on any access of the instruction
        if (me_berr && st != ST_RST) begin
            exc_now = 1'b1; exc_vec = 8'd2; exc_g0 = 1'b1; fa_s = FA_BUS;
            exc_rw = me_rw; exc_prog = me_prog; ret_s = RET_PC2;
            done = 1'b0; redir = 1'b0; st_n = st;
        end

        if (exc_now) begin
            done = 1'b0; redir = 1'b0;
            st_n = ST_EXC;
        end
        if (st == ST_DFLT) st_n = ST_DFLT;

        // STOP halts even with T set (as in the single-step vectors). An
        // instruction that raises TRAP, TRAPV, CHK or divide-by-zero is traced
        // after that exception.
        //
        // Interrupts are checked against the SR register. A unit that writes
        // the whole SR (MOVE/ANDI/ORI/EORI to SR, STOP, RTE, an exception
        // sequence) takes no packet in that cycle; the check runs in the next
        // one, against the new mask, so it never waits for an ALU result.
        trace_take = (done && trace_after && !halt_after) || (st == ST_EXC && t_done && t_exc);
        sr_whole   = sr_we && (sr_s != SR_CCR);
        irq_take   = !trace_take && !sr_whole && (nmi || ((ipl != 3'd0) && (ipl > sr[10:8]))) &&
                     (done || (st == ST_IDLE) || (st == ST_EXC && t_done) || st == ST_HALT);
        e_take     = pk_valid && !redir && !exc_now && !trace_take && !irq_take && !halt_after &&
                     !sr_whole && ((st == ST_IDLE) || done);

        if (done) begin
            pc_we = 1'b1;
            if (trace_take || irq_take) st_n = ST_EXC;
            else if (halt_after) st_n = ST_HALT;
            else if (e_take) st_n = ST_FIRST;
            else st_n = ST_IDLE;
        end else if (st == ST_IDLE || st == ST_HALT) begin
            if (irq_take) st_n = ST_EXC;
            else if (e_take) st_n = ST_FIRST;
        end else if (st == ST_EXC && t_done) begin
            if (trace_take || irq_take) st_n = ST_EXC;
            else st_n = ST_IDLE;
        end
    end

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Datapath values selected by the sequencer
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    always @(*) begin
        case (pc_s)
            PC_TGT:  nx_pc = i_target;
            PC_OPA:  nx_pc = opa;
            PC_MERD: nx_pc = me_rd;
            PC_TPC:  nx_pc = t_pc;
            default: nx_pc = i_npc;
        endcase
    end
    assign pc_in       = nx_pc;
    assign redirect    = redir;
    assign redirect_pc = nx_pc;
    assign dbg_halted  = (st == ST_HALT);
    assign halted      = (st == ST_DFLT);

    // MOVEM word loads are sign-extended (the other register loads are long)
    wire [31:0] me_rdx = me_long ? me_rd : {{16{me_rd[15]}}, me_rd[15:0]};

    always @(*) begin
        case (wd_s)
            WD_ASUM:  wd = a_sum;
            WD_RDA:   wd = rd_a;
            WD_RDB:   wd = rd_b;
            WD_MERD:  wd = me_rdx;
            WD_OPA:   wd = opa;
            WD_EA:    wd = ea;
            WD_DBCC:  wd = {16'd0, rd_a[15:0] - 16'd1};
            WD_MUL:   wd = mul_res;
            WD_DIV:   wd = {div_r, div_q};
            WD_TRAP:  wd = t_sp_wd;
            WD_MOVEP: wd = {res[23:0], me_rd[7:0]};
            default:  wd = op_res;
        endcase
    end

    always @(*) begin
        case (ga_s)
            GA_ASUM: go_addr = a_sum;
            GA_RDA:  go_addr = rd_a;
            GA_EA:   go_addr = ea;
            default: go_addr = a_addr;
        endcase
        case (gw_s)
            GW_NPC:  go_wd = i_npc;
            GW_OPA:  go_wd = opa;
            GW_RDB:  go_wd = rd_b;
            GW_RREG: go_wd = res;
            GW_MP:   go_wd = {24'd0, mp_byte};
            default: go_wd = op_res;
        endcase
    end

    wire [31:0] ea_nx  = (en_s == EN_AADDR) ? a_addr : (en_s == EN_RDA) ? rd_a :
                         (en_s == EN_OPA) ? opa : a_sum;
    // control address: An itself for (An)+ / -(An) (MOVEM steps it), else the sum
    wire [31:0] opa_nx = (!agu_idx && (am == 3'd3 || am == 3'd4)) ? rd_a : a_sum;

    // SR write: the CCR from a source, or the whole SR
    reg [4:0] ccr_v;
    always @(*) begin
        case (cc_s)
            CC_RES:   ccr_v = op_res[4:0];
            CC_MVNZ:  ccr_v = {sr[4], op_res[15], op_res[15:0] == 16'd0, 2'b00};
            CC_MVNZK: ccr_v = {sr[4], op_ccr[3:2], sr[1:0]};
            CC_CHK:   ccr_v = {sr[4], chk_neg_q, 3'b000};
            CC_MUL:   ccr_v = {sr[4], mul_res[31], mul_res == 32'd0, 2'b00};
            CC_DIVV:  ccr_v = {sr[4], 4'b1010};
            CC_DIV:   ccr_v = {sr[4], div_q[15], div_q == 16'd0, 2'b00};
            default:  ccr_v = op_ccr;
        endcase
        case (sr_s)
            SR_RES:  sr_in = op_res[15:0];
            SR_X0:   sr_in = x0;
            SR_T:    sr_in = t_sr;
            default: sr_in = {sr[15:5], ccr_v};
        endcase
    end

    // S of a fetch: the value that holds from the next cycle on (a redirect
    // writes the SR of an exception or of RTE in the cycle it requests the
    // first fetch)
    assign fetch_s = sr_whole ? sr_in[SR_S_BIT] : sr[SR_S_BIT];

    // Exception parameters
    wire [31:0] ret_pc = (ret_s == RET_NPC) ? i_npc : i_pc + {28'd0, ret_s, 1'b0};
    wire [31:0] fa_val = (fa_s == FA_PC) ? nx_pc : (fa_s == FA_BUS) ? {8'd0, data_addr} :
                         (fa_s == FA_FETCH) ? {8'd0, i_fa} : go_addr;

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Registers
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= ST_RST; st_new <= 1'b1;
            opa <= 32'd0; opb <= 32'd0; res <= 32'd0; ea <= 32'd0; mm <= 16'd0; mp <= 3'd0;
            mm_last <= 4'd0; mm_i <= 4'd0; t_start <= 1'b0; t_exc <= 1'b0;
            chk_neg_q <= 1'b0; chk_trap_q <= 1'b0;
            i_op <= 16'h4E71; i_pc <= 32'd0; i_npc <= 32'd0; i_target <= 32'd0; i_pcx <= 32'd0;
            i_ext <= 64'd0; i_cls <= C_NOP; i_alu <= 5'd0; i_size <= 2'd0; i_ssz <= 2'd0;
            i_sk <= 2'd0; i_dk <= 2'd0; i_fu <= 2'd0; i_src_ext <= 2'd0; i_dst_ext <= 2'd0;
            i_sea <= 6'd0; i_dea <= 6'd0; i_rmw <= 1'b0; i_wb <= 1'b0; i_sext <= 1'b0;
            i_priv <= 1'b0; i_dir <= 1'b0; i_ccr <= 3'd0; i_q <= 8'd0; i_cond <= 4'd0;
            i_ra_a <= 5'd0; i_ra_b <= 5'd0; i_agu_dst <= 1'b0;
            i_ferr <= 1'b0; i_fa <= 24'd0;
            x_vec <= 8'd0; x_pc <= 32'd0; x_sr <= 16'd0; x_fa <= 32'd0;
            x_rw <= 1'b1; x_in <= 1'b0; x_g0 <= 1'b0; x_fc <= 3'd0;
            x_irq <= 1'b0; x_lvl <= 3'd0; x_sup <= 1'b0;
            dbg_boundary <= 1'b0; dbg_insn_start <= 1'b0;
        end else begin
            st     <= st_n;
            st_new <= (st_n != st) || done || (st == ST_EXC && (t_done || t_fault));
            dbg_insn_start <= e_take;
            dbg_boundary   <= done || (st == ST_EXC && t_done);

            if (e_take) begin
                mm_i <= lowest(pk_ext[63:48]);
                i_op <= pk_op; i_pc <= pk_pc; i_npc <= pk_npc; i_target <= pk_target;
                i_pcx <= pk_pcx; i_ext <= pk_ext; i_cls <= pk_cls; i_alu <= pk_alu;
                i_size <= pk_size; i_ssz <= pk_ssz; i_sk <= pk_sk; i_sea <= pk_sea;
                i_dk <= pk_dk; i_dea <= pk_dea; i_fu <= pk_fu; i_rmw <= pk_rmw; i_wb <= pk_wb;
                i_sext <= pk_sext; i_ccr <= pk_ccr; i_priv <= pk_priv; i_dir <= pk_dir;
                i_q <= pk_q; i_cond <= pk_cond; i_src_ext <= pk_src_ext; i_dst_ext <= pk_dst_ext;
                i_ra_a <= p_ra_a; i_ra_b <= p_ra_b; i_agu_dst <= p_agu_dst;
                i_ferr <= pk_ferr; i_fa <= pk_fa;
                mm <= pk_ext[63:48]; // MOVEM register mask
                mp <= 3'd0;
            end

            // trace bit as the instruction starts (after the previous one's SR write)
            if (st == ST_FIRST) t_start <= sr[SR_T_BIT];
            if (exc_now)
                t_exc <= trace_after && (exc_vec == 8'd5 || exc_vec == 8'd6 || exc_vec == 8'd7 ||
                                         exc_vec[7:4] == 4'h2);
            else if (trace_take || irq_take)
                t_exc <= 1'b0;

            if (ea_ld) ea <= ea_nx;

            // CHK's comparison of the cycle its operands are ready (ST_CHK uses it)
            chk_neg_q  <= chk_neg;
            chk_trap_q <= chk_neg || chk_gt;

            // operand latches
            if (st == ST_FIRST) opa <= rd_b;
            if (st == ST_FIRST && i_cls == C_EXG) opa <= rd_a;
            if (opa_ld) opa <= opa_nx;
            if (st == ST_SRC && me_done) opa <= me_rd;
            if (st == ST_DST && me_done) begin opb <= me_rd; res <= op_res; end

            // MOVEM: a transfer starts -> its register is done
            if (st == ST_MOVEM && go) begin
                mm      <= mm_rest;
                mm_i    <= lowest(mm_rest);
                mm_last <= mm_i;
            end
            // MOVEP: a byte transfer starts
            if (st == ST_MOVEP && go) mp <= mp + 3'd1;
            if (st == ST_MOVEP && me_done) res <= {res[23:0], me_rd[7:0]};

            // exception parameters
            if (exc_now) begin
                x_vec <= exc_vec;
                if (!exc_keep) x_pc <= ret_pc;
                x_fa <= fa_val; x_rw <= exc_rw; x_in <= exc_in; x_g0 <= exc_g0;
                x_fc[1:0] <= {exc_prog, !exc_prog};
                x_irq <= 1'b0;
                x_sup <= exc_sup;
            end else if (trace_take || irq_take) begin
                x_vec <= trace_take ? 8'd9 : (8'd24 + {5'd0, irq_lvl});
                x_irq <= !trace_take;
                x_sup <= 1'b0;
                x_lvl <= irq_lvl;
                x_pc  <= (done || st == ST_EXC) ? nx_pc : pc;
                x_g0  <= 1'b0;
            end else if (st == ST_FIRST && (i_cls == C_RTE || i_cls == C_RTR))
                x_sr <= sr; // RTR keeps SR[15:5]
            // the SR to stack, and the S bit of a faulted access, are taken from
            // the SR register in the sequence's first cycle: it then holds any
            // write of the cycle that raised the exception (a CCR set before
            // MOVE's write faulted, the SR popped by RTE, the SR a finished
            // sequence set). nx68_trap reads them from its third state on.
            if (st == ST_EXC && st_new) begin
                x_sr    <= sr;
                x_fc[2] <= sr[SR_S_BIT] || x_sup;
            end
        end
    end

endmodule
