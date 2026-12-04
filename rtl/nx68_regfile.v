/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: CERN-OHL-W-2.0 OR GPL-2.0-or-later
 *
 * File: nx68_regfile.v
 * Description: Register file: D0-D7 and A0-A6 with two asynchronous read
 *              ports and one write port with byte enables; USP, SSP, PC and
 *              SR as registers. A7 is USP or SSP according to s_flag.
 */

module nx68_regfile #(
    parameter RF_FF = 0
) (
    input         clk,
    input         rst_n,

    // read port A
    input  [4:0]  rd_addr_a,
    output [31:0] rd_data_a,

    // read port B
    input  [4:0]  rd_addr_b,
    output [31:0] rd_data_b,

    // write port
    input  [4:0]  wr_addr,
    input  [31:0] wr_data,
    input  [3:0]  wr_byte_en,
    input         wr_en,

    // direct PC interface
    input  [31:0] pc_in,
    input         pc_wr_en,
    output [31:0] pc_out,

    // direct SR interface
    input  [15:0] sr_in,
    input         sr_wr_en,
    output [15:0] sr_out,

    // supervisor flag
    input         s_flag,

    // direct stack pointer outputs
    output [31:0] ssp_out,
    output [31:0] usp_out
);

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // General-purpose registers: D0-D7 and A0-A6
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    wire        is_rf_wr = wr_en && (wr_addr < 5'd15);
    wire [31:0] rf_data_a, rf_data_b;

    generate if (RF_FF != 0) begin : g_rf // flip-flop based register file

        // flip-flops; entry 15 is never written (A7 is USP/SSP)
        reg [7:0] b0 [0:15];
        reg [7:0] b1 [0:15];
        reg [7:0] b2 [0:15];
        reg [7:0] b3 [0:15];

        integer k;
        always @(posedge clk or negedge rst_n) begin
            if (!rst_n) begin
                for (k = 0; k < 16; k = k + 1) begin
                    b0[k] <= 8'd0; b1[k] <= 8'd0; b2[k] <= 8'd0; b3[k] <= 8'd0;
                end
            end else if (is_rf_wr) begin
                if (wr_byte_en[0]) b0[wr_addr[3:0]] <= wr_data[7:0];
                if (wr_byte_en[1]) b1[wr_addr[3:0]] <= wr_data[15:8];
                if (wr_byte_en[2]) b2[wr_addr[3:0]] <= wr_data[23:16];
                if (wr_byte_en[3]) b3[wr_addr[3:0]] <= wr_data[31:24];
            end
        end

        assign rf_data_a = {b3[rd_addr_a[3:0]], b2[rd_addr_a[3:0]], b1[rd_addr_a[3:0]], b0[rd_addr_a[3:0]]};
        assign rf_data_b = {b3[rd_addr_b[3:0]], b2[rd_addr_b[3:0]], b1[rd_addr_b[3:0]], b0[rd_addr_b[3:0]]};

    end else begin : g_rf // lutram based register file

        // byte-wide arrays: distributed RAM with a write enable per byte
        (* ram_style = "distributed" *) reg [7:0] b0 [0:15];
        (* ram_style = "distributed" *) reg [7:0] b1 [0:15];
        (* ram_style = "distributed" *) reg [7:0] b2 [0:15];
        (* ram_style = "distributed" *) reg [7:0] b3 [0:15];

        integer k;
        initial begin
            for (k = 0; k < 16; k = k + 1) begin
                b0[k] = 8'd0; b1[k] = 8'd0; b2[k] = 8'd0; b3[k] = 8'd0;
            end
        end

        always @(posedge clk) begin
            if (is_rf_wr) begin
                if (wr_byte_en[0]) b0[wr_addr[3:0]] <= wr_data[7:0];
                if (wr_byte_en[1]) b1[wr_addr[3:0]] <= wr_data[15:8];
                if (wr_byte_en[2]) b2[wr_addr[3:0]] <= wr_data[23:16];
                if (wr_byte_en[3]) b3[wr_addr[3:0]] <= wr_data[31:24];
            end
        end

        assign rf_data_a = {b3[rd_addr_a[3:0]], b2[rd_addr_a[3:0]], b1[rd_addr_a[3:0]], b0[rd_addr_a[3:0]]};
        assign rf_data_b = {b3[rd_addr_b[3:0]], b2[rd_addr_b[3:0]], b1[rd_addr_b[3:0]], b0[rd_addr_b[3:0]]};

    end endgenerate

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Dedicated special registers (USP, SSP, PC, SR)
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    reg [31:0] usp; // user stack pointer (A7 user)
    reg [31:0] ssp; // supervisor stack pointer (A7 Supervisor)
    reg [31:0] pc;  // program counter
    reg [15:0] sr;  // status register

    // Direct outputs
    assign pc_out  = pc;
    assign sr_out  = sr;
    assign ssp_out = ssp;
    assign usp_out = usp;

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Asynchronous dual read ports multiplexing
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    reg [31:0] rd_data_a_reg;
    reg [31:0] rd_data_b_reg;

    always @(*) begin
        case (rd_addr_a[4:3])
            2'b00: rd_data_a_reg = rf_data_a; // D0-D7 (0..7)
            2'b01: rd_data_a_reg = (rd_addr_a[2:0] == 3'd7) ? (s_flag ? ssp : usp) : rf_data_a; // A0-A6 (8..14) or A7
            2'b10: begin
                case (rd_addr_a[2:0])
                    3'd0: rd_data_a_reg    = pc;
                    3'd1: rd_data_a_reg    = {16'h0000, sr};
                    3'd2: rd_data_a_reg    = usp;
                    default: rd_data_a_reg = 32'h00000000;
                endcase
            end
            default: rd_data_a_reg = 32'h00000000;
        endcase
    end

    always @(*) begin
        case (rd_addr_b[4:3])
            2'b00: rd_data_b_reg = rf_data_b; // D0-D7 (0..7)
            2'b01: rd_data_b_reg = (rd_addr_b[2:0] == 3'd7) ? (s_flag ? ssp : usp) : rf_data_b; // A0-A6 (8..14) or A7
            2'b10: begin
                case (rd_addr_b[2:0])
                    3'd0: rd_data_b_reg    = pc;
                    3'd1: rd_data_b_reg    = {16'h0000, sr};
                    3'd2: rd_data_b_reg    = usp;
                    default: rd_data_b_reg = 32'h00000000;
                endcase
            end
            default: rd_data_b_reg = 32'h00000000;
        endcase
    end

    assign rd_data_a = rd_data_a_reg;
    assign rd_data_b = rd_data_b_reg;

    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // Special registers seq logic (USP, SSP, PC, SR with asynchronous reset)
    // xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx
    // stack pointers (USP & SSP)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            usp <= 32'h00000000;
            ssp <= 32'h00000000;
        end else begin
            // USP write (via A7 in user mode OR direct USP address 5'd18)
            if (wr_en && (((wr_addr == 5'd15) && !s_flag) || (wr_addr == 5'd18))) begin
                if (wr_byte_en[0]) usp[7:0]   <= wr_data[7:0];
                if (wr_byte_en[1]) usp[15:8]  <= wr_data[15:8];
                if (wr_byte_en[2]) usp[23:16] <= wr_data[23:16];
                if (wr_byte_en[3]) usp[31:24] <= wr_data[31:24];
            end

            // SSP write (via A7 in supervisor mode)
            if (wr_en && (wr_addr == 5'd15) && s_flag) begin
                if (wr_byte_en[0]) ssp[7:0]   <= wr_data[7:0];
                if (wr_byte_en[1]) ssp[15:8]  <= wr_data[15:8];
                if (wr_byte_en[2]) ssp[23:16] <= wr_data[23:16];
                if (wr_byte_en[3]) ssp[31:24] <= wr_data[31:24];
            end
        end
    end

    // program counter (PC)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pc <= 32'h00000000;
        end else begin
            if (pc_wr_en) begin
                pc <= pc_in;
            end else if (wr_en && (wr_addr == 5'd16)) begin
                if (wr_byte_en[0]) pc[7:0]   <= wr_data[7:0];
                if (wr_byte_en[1]) pc[15:8]  <= wr_data[15:8];
                if (wr_byte_en[2]) pc[23:16] <= wr_data[23:16];
                if (wr_byte_en[3]) pc[31:24] <= wr_data[31:24];
            end
        end
    end

    // status register (SR)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sr <= 16'h2700; // supervisor mode, interrupts masked
        end else begin
            if (sr_wr_en) begin
                sr <= sr_in & 16'hA71F;
            end else if (wr_en && (wr_addr == 5'd17)) begin
                if (wr_byte_en[0]) sr[7:0]  <= wr_data[7:0] & 8'h1F;
                if (wr_byte_en[1]) sr[15:8] <= wr_data[15:8] & 8'hA7;
            end
        end
    end

endmodule
