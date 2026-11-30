`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// ecc_encoder.v  -  Extended Hamming SEC-DED encoder (combinational)
//
// Codeword layout (CODE_W = DATA_W + PAR_W + 1 bits):
//   bit 0            : overall parity (gives double-error detection)
//   bit 2^j          : Hamming parity bit j  (positions 1,2,4,8,...)
//   all other bits   : data bits, filled LSB first
//
// PAR_W must satisfy 2^PAR_W >= DATA_W + PAR_W + 1
//   DATA_W = 8  -> PAR_W = 4  (13,8)
//   DATA_W = 16 -> PAR_W = 5  (22,16)
//   DATA_W = 32 -> PAR_W = 6  (39,32)
//   DATA_W = 64 -> PAR_W = 7  (72,64)
// -----------------------------------------------------------------------------
module ecc_encoder #(
    parameter DATA_W = 32,
    parameter PAR_W  = 6
) (
    input  wire [DATA_W-1:0]      data_in,
    output reg  [DATA_W+PAR_W:0]  code_out
);
    localparam M = DATA_W + PAR_W;      // highest Hamming position

    integer i, j, k;
    reg [M:0] cw;
    reg       p;

    always @* begin
        cw = {(M+1){1'b0}};

        // 1. place data bits in the non-power-of-two positions
        k = 0;
        for (i = 1; i <= M; i = i + 1) begin
            if ((i & (i - 1)) != 0) begin
                cw[i] = data_in[k];
                k = k + 1;
            end
        end

        // 2. Hamming parity bit j covers every position whose index has bit j set
        for (j = 0; j < PAR_W; j = j + 1) begin
            p = 1'b0;
            for (i = 1; i <= M; i = i + 1)
                if ((i >> j) & 1)
                    p = p ^ cw[i];
            cw[1 << j] = p;
        end

        // 3. overall parity over the whole Hamming codeword
        cw[0] = ^cw[M:1];

        code_out = cw;
    end
endmodule
