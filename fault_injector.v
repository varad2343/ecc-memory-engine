`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// fault_injector.v  -  Fault masks for the ECC engine (v2)
//
// 1) Bit-flip mask (XORed onto a codeword), selected by mode:
//      2'b00 : no fault
//      2'b01 : single-bit fault at bit_a
//      2'b10 : double-bit fault at bit_a and bit_b (use two different bits)
//      2'b11 : random fault - a free-running 32-bit LFSR picks one or two
//              distinct bit positions
//    The top level applies it either to the word being written (persistent)
//    or to the word being read (transient).
//
// 2) Stuck-at cell emulation: while stuck_en = 1, every read of stuck_addr
//    returns codeword bit stuck_bit forced to stuck_val, no matter what was
//    written or scrubbed into that cell.  stk_mask selects the forced bit for
//    the address currently in the read stage (chk_addr).
// -----------------------------------------------------------------------------
module fault_injector #(
    parameter CODE_W = 39,
    parameter ADDR_W = 8
) (
    input  wire               clk,
    input  wire               rst_n,
    // bit-flip faults
    input  wire [1:0]         mode,
    input  wire [7:0]         bit_a,
    input  wire [7:0]         bit_b,
    output reg  [CODE_W-1:0]  mask,
    // stuck-at cell
    input  wire               stuck_en,
    input  wire [ADDR_W-1:0]  stuck_addr,
    input  wire [7:0]         stuck_bit,
    input  wire [ADDR_W-1:0]  chk_addr,
    output wire [CODE_W-1:0]  stk_mask
);
    // 32-bit maximal-length LFSR (taps 32,22,2,1)
    reg [31:0] lfsr;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            lfsr <= 32'hACE1_2B5D;
        else
            lfsr <= {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
    end

    wire [7:0] rnd_a  = lfsr[7:0]   % CODE_W;
    wire [7:0] rnd_b0 = lfsr[19:12] % CODE_W;
    wire [7:0] rnd_b  = (rnd_b0 == rnd_a) ? ((rnd_a + 8'd1) % CODE_W) : rnd_b0;
    wire       rnd_double = lfsr[25];

    wire [CODE_W-1:0] one = {{(CODE_W-1){1'b0}}, 1'b1};

    always @* begin
        mask = {CODE_W{1'b0}};
        case (mode)
            2'b01: begin
                if (bit_a < CODE_W) mask = one << bit_a;
            end
            2'b10: begin
                if (bit_a < CODE_W) mask = one << bit_a;
                if (bit_b < CODE_W) mask = mask | (one << bit_b);
            end
            2'b11: begin
                mask = one << rnd_a;
                if (rnd_double) mask = mask | (one << rnd_b);
            end
            default: mask = {CODE_W{1'b0}};
        endcase
    end

    assign stk_mask = (stuck_en && (chk_addr == stuck_addr) && (stuck_bit < CODE_W))
                    ? (one << stuck_bit) : {CODE_W{1'b0}};
endmodule
