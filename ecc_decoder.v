`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// ecc_decoder.v  -  Extended Hamming SEC-DED decoder (combinational)
//
// Decision table
//   syndrome  overall parity   meaning
//   --------  --------------   ------------------------------------------
//      0            0          no error
//      S            1          single-bit error at codeword bit S -> fixed
//                              (S = 0 means the overall parity bit itself)
//    S != 0         0          double-bit error -> detected, NOT correctable
//    S > M          1          odd multi-bit error -> flagged uncorrectable
// -----------------------------------------------------------------------------
module ecc_decoder #(
    parameter DATA_W = 32,
    parameter PAR_W  = 6
) (
    input  wire [DATA_W+PAR_W:0]  code_in,
    output reg  [DATA_W-1:0]      data_out,    // corrected data
    output reg  [DATA_W+PAR_W:0]  code_corr,   // corrected codeword (for scrubbing)
    output reg                    sbe,         // single-bit error, corrected
    output reg                    dbe,         // uncorrectable error detected
    output reg  [PAR_W-1:0]       syndrome,
    output reg  [7:0]             err_pos      // codeword bit that was flipped (valid when sbe)
);
    localparam M = DATA_W + PAR_W;

    integer i, j, k;
    reg     p;
    reg     overall;

    always @* begin
        // syndrome: recompute each parity group including its parity bit
        syndrome = {PAR_W{1'b0}};
        for (j = 0; j < PAR_W; j = j + 1) begin
            p = 1'b0;
            for (i = 1; i <= M; i = i + 1)
                if ((i >> j) & 1)
                    p = p ^ code_in[i];
            syndrome[j] = p;
        end

        overall = ^code_in;          // 1 => odd number of bit flips

        sbe       = 1'b0;
        dbe       = 1'b0;
        err_pos   = 8'd0;
        code_corr = code_in;

        if (overall) begin
            if (syndrome <= M) begin
                sbe                 = 1'b1;
                err_pos             = syndrome;
                code_corr[syndrome] = ~code_in[syndrome];
            end else begin
                dbe = 1'b1;          // syndrome points outside the codeword
            end
        end else if (syndrome != 0) begin
            dbe = 1'b1;
        end

        // pull the data bits back out of the corrected codeword
        data_out = {DATA_W{1'b0}};
        k = 0;
        for (i = 1; i <= M; i = i + 1) begin
            if ((i & (i - 1)) != 0) begin
                data_out[k] = code_corr[i];
                k = k + 1;
            end
        end
    end
endmodule
