/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * File: m68k_bus_check.vh
 * Description: 68000 bus checker.
 *
 * Watches a 68000 bus master on clock enables (enPhi1, enPhi2) and stops the
 * simulation with a [68K PROTOCOL] line when it breaks a rule of the 68000
 * bus. The edges are those of the 68000 clock: a clk edge that ends an enPhi1
 * cycle (a rising edge) or an enPhi2 cycle (a falling edge).
 *
 * A module in a header: nx68_dut.v includes it for nx68_legacy, and the
 * Python runners hash the headers with the sources they build.
 */

module m68k_bus_check (
    input        clk,
    input        rst_n,   // the checker restarts while low
    input        enPhi1,
    input        enPhi2,

    // the master's outputs
    input        ASn,
    input        UDSn,
    input        LDSn,
    input        eRWn,
    input        FC2,
    input        FC1,
    input        FC0,
    input [23:1] eab,
    input [15:0] oEdb,
    input        E,
    input        VMAn,
    input        BGn,
    input        oRESETn,

    // its inputs
    input        DTACKn,
    input        BERRn,
    input        HALTn,
    input        BRn,
    input        BGACKn
);

    wire [45:0] o_now = {ASn, UDSn, LDSn, eRWn, FC2, FC1, FC0, eab, oEdb};
    reg  [45:0] o_prev;                         // the outputs before the last clk edge
    wire [3:0]  x_now = {E, VMAn, BGn, oRESETn};
    reg  [3:0]  x_prev;
    reg         r_prev, f_prev;                 // the last clk edge was a rising / falling edge
    reg         term;                           // DTACK, BERR or VMA low at a falling edge since AS fell
    integer     r_n;                            // rising edges since AS fell
    integer     e_n;                            // falling edges since E changed
    reg         e_known;                        // E has changed since the reset: e_n is valid
    integer     rst_n_cnt;                      // rising edges with RESET out
    reg  [2:0]  halt_h;                         // HALT low at the last three rising edges ([0] last)
    reg  [1:0]  br_h;                           // BR low at the last two rising edges
    integer     ds_n;                           // data transfers (UDS/LDS falls) since AS fell
    reg         rmw;                            // the cycle turned from read to write (TAS)
    reg         bg_cyc;                         // BG fell since AS fell
    wire        e_chg    = E !== x_prev[3];
    wire        vma_fell = !VMAn && x_prev[2];
    wire        vma_rose = VMAn && !x_prev[2];
    wire        bg_fell  = !BGn && x_prev[1];
    wire        rst_fell = !oRESETn && x_prev[0];
    wire        rst_rose = oRESETn && !x_prev[0];
    wire        as_fell = !ASn && o_prev[45];
    wire        as_rose = ASn && !o_prev[45];
    wire        ds_fell = (!UDSn && o_prev[44]) || (!LDSn && o_prev[43]);
    wire        ds_rose = (UDSn && !o_prev[44]) || (LDSn && !o_prev[43]);
    wire [2:0]  fc_now  = {FC2, FC1, FC0};
    wire        rw_fell  = !eRWn && o_prev[42];
    wire        rmw_turn = rw_fell && !as_fell && !ASn;  // a read-modify-write turns to its write

    task bus_fail;
        input [8*64-1:0] msg;
        begin
            $display("[68K PROTOCOL] t=%0t: %0s", $time, msg);
            $finish;
        end
    endtask

    always @(posedge clk) begin
        if (!rst_n) begin
            // A reset may cut a bus cycle short and change any output: after
            // it the outputs are taken as they are, with AS and UDS/LDS high
            o_prev    <= {3'b111, o_now[42:0]};
            x_prev    <= 4'b0111;   // E low, VMA, BG and RESET high

            r_prev    <= 1'b1;
            f_prev    <= 1'b1;
            term      <= 1'b0;
            r_n       <= 0;
            e_n       <= 0;
            e_known   <= 1'b0;      // E runs on through a reset: its phase is open
            rst_n_cnt <= 0;
            halt_h    <= 3'b000;
            br_h      <= 2'b00;
            ds_n      <= 0;
            rmw       <= 1'b0;
            bg_cyc    <= 1'b0;
        end else begin
            if ((^{o_now, x_now}) === 1'bx)
                bus_fail("an output unknown");
            if (e_chg && !f_prev)
                bus_fail("E changed at a rising edge");
            if (e_chg && e_known && e_n != (E ? 6 : 4))
                bus_fail("E not low for 6 clocks and high for 4");
            if (vma_fell && !f_prev)
                bus_fail("VMA fell at a rising edge");
            if (vma_rose && !r_prev)
                bus_fail("VMA rose at a falling edge");
            if (vma_fell && ASn)
                bus_fail("VMA without a bus cycle");
            if (vma_fell && (E || (e_known && e_n != 4)))
                bus_fail("VMA not two clocks before E rises");
            if (as_rose && !VMAn && !(x_prev[3] && !E))
                bus_fail("a 6800 cycle did not end as E fell");
            if (x_now[1:0] !== x_prev[1:0] && !r_prev)
                bus_fail("BG or RESET changed at a falling edge");
            if (bg_fell && !br_h[1])
                bus_fail("BG without BR");
            // BG may fall during a cycle (the other master waits for AS to
            // rise), but no cycle may begin while it is out
            if (as_fell && !x_prev[1])
                bus_fail("a bus cycle began while BG was out");
            if (!BGACKn && !ASn)
                bus_fail("a bus cycle while another master has the bus");
            if (as_fell && halt_h[2])
                bus_fail("a bus cycle began while HALT was low");
            if (rst_rose && rst_n_cnt != 124)
                bus_fail("RESET out for other than 124 clocks");
            if (!r_prev && !f_prev && o_now !== o_prev)
                bus_fail("an output changed between edges of the 68000 clock");
            if (as_fell && !r_prev)
                bus_fail("AS fell at a falling edge");
            if (as_rose && !f_prev)
                bus_fail("AS rose at a rising edge");
            if (as_rose && !term)
                bus_fail("AS rose without DTACK or BERR");
            if (as_rose && r_n < 2)
                bus_fail("a bus cycle shorter than four clocks");
            if (ASn && !(UDSn && LDSn))
                bus_fail("UDS/LDS low without AS");
            if (ds_fell && !r_prev)
                bus_fail("UDS/LDS fell at a falling edge");
            if (ds_rose && !f_prev)
                bus_fail("UDS/LDS rose at a rising edge");
            if (ds_fell && eRWn && !as_fell)
                bus_fail("read: UDS/LDS did not fall with AS");
            if (ds_fell && !eRWn && as_fell)
                bus_fail("write: UDS/LDS fell with AS, not a clock later");
            if (!ASn && !o_prev[45] && {fc_now, eab} !== o_prev[41:16])
                bus_fail("FC or address changed during a bus cycle");
            // R/W stays during a cycle, except in a read-modify-write (TAS):
            // from read to write once, after the read's strobes rose
            if (!ASn && !o_prev[45] && eRWn !== o_prev[42] &&
                !(rw_fell && ds_n == 1 && UDSn && LDSn && o_prev[44] && o_prev[43]))
                bus_fail("R/W changed during a bus cycle");
            if (!ASn && !o_prev[45] && !eRWn && !rw_fell && oEdb !== o_prev[15:0])
                bus_fail("write data changed during a bus cycle");
            if (ds_fell && !as_fell && ds_n >= 1 && (eRWn || ds_n >= 2))
                bus_fail("a second data transfer, other than a read-modify-write's write");
            if (ds_fell && !eRWn && rw_fell)
                bus_fail("write: UDS/LDS fell with R/W, not a clock later");
            if (ds_rose && !term)
                bus_fail("UDS/LDS rose without DTACK or BERR");
            if ((rmw_turn && (bg_cyc || !BGn)) || (bg_fell && !ASn && !as_fell && rmw))
                bus_fail("the bus granted during a read-modify-write cycle");
            if (!ASn && (fc_now == 3'b000 || fc_now == 3'b011 || fc_now == 3'b100))
                bus_fail("a reserved function code");
            // CPU space: only the interrupt acknowledge, a read at A23-A4 high,
            // A3-A1 the level, with both data strobes
            if (!ASn && fc_now == 3'b111 && (!eRWn || eab[23:4] != 20'hFFFFF || eab[3:1] == 3'd0))
                bus_fail("a CPU space cycle other than an interrupt acknowledge");
            if (!ASn && fc_now == 3'b111 && (UDSn != LDSn))
                bus_fail("an interrupt acknowledge without both data strobes");
            if (!ASn && !oRESETn)
                bus_fail("a bus cycle while RESET is out");

            if (as_fell || rmw_turn)
                term <= 1'b0;
            else if (enPhi2 && !ASn && (!DTACKn || !BERRn || !VMAn))
                term <= 1'b1;
            if (as_fell) begin
                ds_n   <= ds_fell ? 1 : 0;
                rmw    <= 1'b0;
                bg_cyc <= 1'b0;
            end else begin
                if (ds_fell) ds_n <= ds_n + 1;
                if (rmw_turn) rmw <= 1'b1;
                if (bg_fell && !ASn) bg_cyc <= 1'b1;
            end
            if (as_fell)
                r_n <= 0;
            else if (enPhi1 && !ASn)
                r_n <= r_n + 1;
            if (e_chg) begin
                e_n     <= enPhi2 ? 1 : 0;
                e_known <= 1'b1;
            end else if (enPhi2) begin
                e_n <= e_n + 1;
            end
            if (rst_fell)
                rst_n_cnt <= 0;
            else if (enPhi1 && !oRESETn)
                rst_n_cnt <= rst_n_cnt + 1;
            if (enPhi1) begin
                halt_h <= {halt_h[1:0], !HALTn};
                br_h   <= {br_h[0], !BRn};
            end

            o_prev <= o_now;
            x_prev <= x_now;
            r_prev <= enPhi1;
            f_prev <= enPhi2;
        end
    end

endmodule
