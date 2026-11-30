`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// ecc_memory.v  -  Simple dual-port synchronous RAM holding ECC codewords (v1, unchanged)
//   Port A: write.  Port B: registered read (1-cycle latency, read-first).
//   Infers block RAM on FPGAs. Powers up to all zeros, which is the valid
//   codeword for data = 0.
// -----------------------------------------------------------------------------
module ecc_memory #(
    parameter WIDTH  = 39,
    parameter ADDR_W = 8
) (
    input  wire               clk,
    input  wire               we,
    input  wire [ADDR_W-1:0]  waddr,
    input  wire [WIDTH-1:0]   wdata,
    input  wire               re,
    input  wire [ADDR_W-1:0]  raddr,
    output reg  [WIDTH-1:0]   rdata
);
    reg [WIDTH-1:0] mem [0:(1<<ADDR_W)-1];

    integer n;
    initial begin
        for (n = 0; n < (1<<ADDR_W); n = n + 1)
            mem[n] = {WIDTH{1'b0}};
        rdata = {WIDTH{1'b0}};
    end

    always @(posedge clk) begin
        if (we)
            mem[waddr] <= wdata;
        if (re)
            rdata <= mem[raddr];
    end
endmodule
