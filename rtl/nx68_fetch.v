/*
 * Copyright (C) 2026 Necati Çakacı
 * SPDX-License-Identifier: CERN-OHL-W-2.0 OR GPL-2.0-or-later
 *
 * File: nx68_fetch.v
 * Description: Instruction fetch queue. Holds up to DEPTH words and keeps up
 *              to MAXOUT requests in flight, so a 1-cycle memory delivers one
 *              word per cycle. When the queue is empty, an arriving word goes
 *              straight to the decoder. A redirect empties the queue, drops
 *              the requests in flight and fetches from the new address in the
 *              same cycle. A word with fetch_err is marked (word_err); the bus
 *              error is taken only if the word is executed. Fetch port: the
 *              bus must take every request; acknowledges come in order, at
 *              least one cycle after their request.
 */

module nx68_fetch #(
    parameter DEPTH  = 4,          // queue size in words, 2-4
    parameter MAXOUT = 2           // requests in flight, 1-2 (+1 right after a redirect)
) (
    input             clk,
    input             rst_n,

    // Control
    input             redirect,    // restart fetching at redirect_pc
    input             stop,        // double bus fault: no more requests
    // verilator lint_off UNUSEDSIGNAL
    input      [31:0] redirect_pc, // even address; only bits 23:0 are used
    // verilator lint_on UNUSEDSIGNAL

    // Consumer (decode stage)
    output     [15:0] word,        // next instruction word
    output            word_err,    // its fetch ended in a bus error
    output            valid,       // word is valid
    input             take,        // word is consumed this cycle

    // Fetch port
    output            fetch_req,   // at most one per cycle; the bus must take it
    output     [23:0] fetch_addr,
    input      [15:0] fetch_data,
    input             fetch_ack,   // in order, at least one cycle after the request
    input             fetch_err    // with fetch_ack: bus error on this fetch
);

    // Widths: rd, wr and cnt fit DEPTH <= 4; outs and disc (2 bits) fit
    // MAXOUT <= 2 plus the extra request of a redirect. On a slow bus the
    // queue stays empty; on a fast one it runs up to DEPTH words ahead.

    reg [15:0] q [0:DEPTH-1];
    reg        qe [0:DEPTH-1]; // fetch_err of each word
    reg [1:0]  rd, wr;         // read and write pointers
    reg [2:0]  cnt;            // words in the queue
    reg [1:0]  outs;           // requests in flight
    reg [1:0]  disc;           // requests to drop (issued before a redirect)
    reg [23:0] fpc;            // address of the next request
    reg        run;            // fetching enabled (after the first redirect)

    localparam [1:0] LAST = DEPTH[1:0] - 2'd1; // the last queue entry

    wire incoming   = fetch_ack && (disc == 2'd0) && !redirect;
    wire [1:0] rd_n = (rd == LAST) ? 2'd0 : rd + 2'd1;
    wire [1:0] wr_n = (wr == LAST) ? 2'd0 : wr + 2'd1;

    assign word     = (cnt != 3'd0) ? q[rd] : fetch_data;
    assign word_err = (cnt != 3'd0) ? qe[rd] : fetch_err;
    assign valid    = !redirect && ((cnt != 3'd0) || incoming);

    wire pop = take && valid; // the decoder takes a word

    // Words in the queue once the requests not dropped have arrived
    wire [2:0] live   = cnt + {1'b0, outs} - {1'b0, disc};
    wire       room   = (live - {2'b00, pop}) < DEPTH;
    wire [1:0] outs_a = outs - {1'b0, fetch_ack};

    // A redirect sends its request at once, even beyond MAXOUT. Only when
    // three are already in flight (two redirects in a row on a busy bus) does
    // it wait; fetching then resumes from fpc.
    wire r_issue = redirect && (outs_a != 2'd3);
    wire issue   = !stop && (r_issue || (run && room && (outs_a < MAXOUT)));

    assign fetch_req  = issue;
    assign fetch_addr = redirect ? redirect_pc[23:0] : fpc;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rd   <= 2'd0;  wr   <= 2'd0; cnt <= 3'd0;
            outs <= 2'd0;  disc <= 2'd0;
            fpc  <= 24'd0; run  <= 1'b0;
        end else begin
            outs <= outs_a + {1'b0, issue};

            if (redirect) begin
                rd   <= 2'd0;
                wr   <= 2'd0;
                cnt  <= 3'd0;
                disc <= outs_a; // everything still in flight is stale
                fpc  <= redirect_pc[23:0] + {22'd0, r_issue, 1'b0};
                run  <= 1'b1;
            end else begin
                if (fetch_ack && disc != 2'd0) disc <= disc - 2'd1;
                if (issue) fpc <= fpc + 24'd2;

                // store the arriving word, unless the decoder takes it directly
                if (incoming && !(pop && cnt == 3'd0)) begin
                    q[wr]  <= fetch_data;
                    qe[wr] <= fetch_err;
                    wr     <= wr_n;
                end
                if (pop && cnt != 3'd0) rd <= rd_n;

                cnt <= cnt + {2'b00, incoming && !(pop && cnt == 3'd0)} - {2'b00, pop && cnt != 3'd0};
            end
        end
    end

endmodule
