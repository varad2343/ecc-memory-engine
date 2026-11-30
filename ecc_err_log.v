`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// ecc_err_log.v  -  Error log FIFO (default depth 8)
//
//   One entry is pushed for every detected error (user read or scrub read):
//     addr     : memory address
//     dbl      : error type, 0 = single-bit (corrected), 1 = double/uncorrectable
//     src      : 0 = user read, 1 = background scrubber read
//     syndrome : Hamming syndrome
//     pos      : flipped codeword bit (8'hFF for an uncorrectable error)
//
//   The oldest entry is always visible on the head_* outputs; pop removes it.
//   A push into a full FIFO is dropped and sets the sticky 'overflow' flag
//   (cleared by ovf_clr or flush).  A push and a pop in the same cycle are
//   both accepted, even when the FIFO is full.
// -----------------------------------------------------------------------------
module ecc_err_log #(
    parameter ADDR_W = 8,
    parameter PAR_W  = 6,
    parameter DEPTH  = 8,           // must be a power of two
    parameter PTR_W  = 3            // log2(DEPTH)
) (
    input  wire               clk,
    input  wire               rst_n,

    input  wire               push,
    input  wire [ADDR_W-1:0]  in_addr,
    input  wire               in_dbl,
    input  wire               in_src,
    input  wire [PAR_W-1:0]   in_syndrome,
    input  wire [7:0]         in_pos,

    input  wire               pop,
    input  wire               flush,
    input  wire               ovf_clr,

    output wire [ADDR_W-1:0]  head_addr,
    output wire               head_dbl,
    output wire               head_src,
    output wire [PAR_W-1:0]   head_syndrome,
    output wire [7:0]         head_pos,

    output reg  [PTR_W:0]     count,
    output wire               empty,
    output wire               full,
    output reg                overflow
);
    localparam ENT_W = ADDR_W + 2 + PAR_W + 8;

    reg [ENT_W-1:0] fifo [0:DEPTH-1];
    reg [PTR_W-1:0] wptr, rptr;

    assign empty = (count == 0);
    assign full  = (count == DEPTH);

    wire do_pop  = pop  & ~empty;
    wire do_push = push & (~full | do_pop);

    wire [ENT_W-1:0] head = fifo[rptr];
    assign head_addr     = head[ENT_W-1 -: ADDR_W];
    assign head_dbl      = head[PAR_W+9];
    assign head_src      = head[PAR_W+8];
    assign head_syndrome = head[PAR_W+7 : 8];
    assign head_pos      = head[7:0];

    // storage (no reset needed: an entry is only visible after it is written)
    always @(posedge clk) begin
        if (do_push && !flush)
            fifo[wptr] <= {in_addr, in_dbl, in_src, in_syndrome, in_pos};
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wptr     <= {PTR_W{1'b0}};
            rptr     <= {PTR_W{1'b0}};
            count    <= {(PTR_W+1){1'b0}};
            overflow <= 1'b0;
        end else if (flush) begin
            wptr     <= {PTR_W{1'b0}};
            rptr     <= {PTR_W{1'b0}};
            count    <= {(PTR_W+1){1'b0}};
            overflow <= 1'b0;
        end else begin
            if (do_push) wptr <= wptr + {{(PTR_W-1){1'b0}}, 1'b1};
            if (do_pop)  rptr <= rptr + {{(PTR_W-1){1'b0}}, 1'b1};
            if (do_push && !do_pop)
                count <= count + {{PTR_W{1'b0}}, 1'b1};
            else if (do_pop && !do_push)
                count <= count - {{PTR_W{1'b0}}, 1'b1};

            if (push && !do_push)
                overflow <= 1'b1;
            else if (ovf_clr)
                overflow <= 1'b0;
        end
    end

    // power-up contents (FPGA init value; keeps simulation X-free)
    integer n;
    initial begin
        for (n = 0; n < DEPTH; n = n + 1)
            fifo[n] = {ENT_W{1'b0}};
    end
endmodule
