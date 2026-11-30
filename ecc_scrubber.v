`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// ecc_scrubber.v  -  Background memory scrubber FSM
//
//   Walks through every address 0 .. DEPTH-1, reads the codeword and, if the
//   decoder finds a single-bit error, has the corrected codeword written back.
//
//   Arbitration (user port always wins, nothing is ever stalled or lost):
//     * read  : the scrubber issues its read only in a cycle where the user
//               does NOT read (scr_rd = (state==S_RD) & ~user_rd).  It simply
//               waits in S_RD otherwise.
//     * write : the corrected word is written back in the following cycle
//               (S_CHK) only if the user does not write in that cycle and did
//               not write the same address in the cycle of the scrub read.
//               These conditions are evaluated in ecc_engine_top and returned
//               as wb_done.  If a write-back was needed but blocked, the
//               scrubber re-reads the same address (retry) instead of
//               advancing, so a stale corrected word is never written over
//               newer user data.
//
//   Step timing without user traffic: S_RD (1) + S_CHK (1) + interval idle
//   cycles in S_WAIT, i.e. one address every (interval + 2) clocks.
//
//   Counters (16 bit, saturating, cleared by cnt_clr):
//     pass_count : number of completed passes over the whole memory
//     corr_count : words corrected and written back by the scrubber
//     dbe_count  : uncorrectable words found by the scrubber
// -----------------------------------------------------------------------------
module ecc_scrubber #(
    parameter ADDR_W = 8
) (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               en,
    input  wire [15:0]        interval,
    input  wire               cnt_clr,

    input  wire               user_rd,      // user read in this cycle
    output wire               scr_rd,       // scrubber read issued this cycle
    output reg  [ADDR_W-1:0]  scr_addr,     // address being scrubbed

    // result of the scrub read, valid in S_CHK
    input  wire               chk_sbe,
    input  wire               chk_dbe,
    input  wire               wb_done,      // corrected word was written back

    output wire               busy,
    output reg  [15:0]        pass_count,
    output reg  [15:0]        corr_count,
    output reg  [15:0]        dbe_count
);
    localparam [1:0] S_IDLE = 2'd0,
                     S_WAIT = 2'd1,
                     S_RD   = 2'd2,
                     S_CHK  = 2'd3;

    localparam [ADDR_W-1:0] LAST = {ADDR_W{1'b1}};

    reg [1:0]  state;
    reg [15:0] wait_cnt;

    assign scr_rd = (state == S_RD) & ~user_rd;
    assign busy   = (state != S_IDLE);

    wire retry   = chk_sbe & ~wb_done;          // write-back was blocked
    wire advance = (state == S_CHK) & ~retry;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state    <= S_IDLE;
            wait_cnt <= 16'd0;
            scr_addr <= {ADDR_W{1'b0}};
        end else begin
            case (state)
                S_IDLE: begin
                    if (en) begin
                        if (interval == 16'd0) begin
                            state <= S_RD;
                        end else begin
                            state    <= S_WAIT;
                            wait_cnt <= interval - 16'd1;
                        end
                    end
                end

                S_WAIT: begin
                    if (!en)
                        state <= S_IDLE;
                    else if (wait_cnt == 16'd0)
                        state <= S_RD;
                    else
                        wait_cnt <= wait_cnt - 16'd1;
                end

                S_RD: begin
                    if (!en)
                        state <= S_IDLE;     // nothing outstanding yet
                    else if (!user_rd)
                        state <= S_CHK;      // read issued this cycle
                end

                S_CHK: begin
                    if (retry) begin
                        state <= en ? S_RD : S_IDLE;
                    end else begin
                        scr_addr <= scr_addr + {{(ADDR_W-1){1'b0}}, 1'b1};
                        if (!en) begin
                            state <= S_IDLE;
                        end else if (interval == 16'd0) begin
                            state <= S_RD;
                        end else begin
                            state    <= S_WAIT;
                            wait_cnt <= interval - 16'd1;
                        end
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

    // ------------------------------------------------------------ counters
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pass_count <= 16'd0;
            corr_count <= 16'd0;
            dbe_count  <= 16'd0;
        end else if (cnt_clr) begin
            pass_count <= 16'd0;
            corr_count <= 16'd0;
            dbe_count  <= 16'd0;
        end else if (advance) begin
            if (scr_addr == LAST && pass_count != 16'hFFFF)
                pass_count <= pass_count + 16'd1;
            if (chk_sbe && wb_done && corr_count != 16'hFFFF)
                corr_count <= corr_count + 16'd1;
            if (chk_dbe && dbe_count != 16'hFFFF)
                dbe_count <= dbe_count + 16'd1;
        end
    end
endmodule
