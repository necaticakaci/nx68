/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * File: idec_dump_tb.v
 * Description: Dumps the decoder's classification, length and operand
 *              descriptor for every opcode (tb/unit/check_idec.py).
 */

`timescale 1ns/1ps
module idec_dump_tb;
    reg  [15:0] op;
    wire [4:0]  cls, alu_op;
    wire [1:0]  size, ssz, sk, dk, fu;
    wire [5:0]  sea, dea;
    wire        rmw, wb, sext_src, priv, dir;
    wire [2:0]  ccr_mode, ext_n;
    wire [7:0]  q;
    wire [3:0]  cond;
    wire [1:0]  src_ext, dst_ext;
    nx68_idec u (.op(op), .cls(cls), .alu_op(alu_op), .size(size), .ssz(ssz), .sk(sk), .sea(sea),
                 .dk(dk), .dea(dea), .fu(fu), .rmw(rmw), .wb(wb), .sext_src(sext_src),
                 .ccr_mode(ccr_mode), .priv(priv), .dir(dir), .q(q), .cond(cond), .ext_n(ext_n),
                 .src_ext(src_ext), .dst_ext(dst_ext));
    integer i, f;
    initial begin
        f = $fopen("idec_dump.txt", "w");
        for (i = 0; i < 65536; i = i + 1) begin
            op = i[15:0];
            #1;
            $fwrite(f, "%04h %0d %0d %0d %0d %02o %0d %02o %0d %0d\n", op, cls, priv, ext_n,
                    sk, sea, dk, dea, src_ext, dst_ext);
        end
        $fclose(f);
        $finish;
    end
endmodule
