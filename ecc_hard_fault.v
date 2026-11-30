`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// ecc_hard_fault.v  -  Hard-fault (stuck bit) detector
//
//   A soft error disappears once the corrected word is written back.  A stuck
//   cell does not: the very next read of that word shows the same single-bit
//   error again.  This block remembers the last write-back (address + bit) and
//   checks the next access to that address:
//
//     write-back of a corrected word      -> track {addr, bit}
//     next read of the tracked address:
//         single-bit error at same bit    -> HARD FAULT (sticky, addr+bit saved)
//         anything else                   -> stop tracking
//     user write to the tracked address   -> stop tracking (new data)
//
//   Reads issued in the same cycle as the write-back of the same address
//   return the old word (read-first RAM) and are marked 'stale'; they are
//   ignored so they cannot raise a false hard fault.
//
//   Single-entry tracker: if another word is corrected before the tracked
//   word is accessed again, tracking moves to the newer word.
// -----------------------------------------------------------------------------
module ecc_hard_fault #(
    parameter ADDR_W = 8
) (
    input  wire               clk,
    input  wire               rst_n,

    input  wire               acc_vld,      // a read is in the decode stage
    input  wire               acc_stale,    // ...but it returned pre-write-back data
    input  wire [ADDR_W-1:0]  acc_addr,
    input  wire               acc_sbe,
    input  wire [7:0]         acc_pos,

    input  wire               wb_do,        // corrected word written back now (addr = acc_addr)
    input  wire               user_wr,
    input  wire [ADDR_W-1:0]  user_wr_addr,

    input  wire               clr,          // clear sticky hard_fault

    output reg                hard_fault,
    output reg  [ADDR_W-1:0]  hf_addr,
    output reg  [7:0]         hf_pos,
    output wire               hf_event      // one-cycle pulse on detection
);
    reg              trk_vld;
    reg [ADDR_W-1:0] trk_addr;
    reg [7:0]        trk_pos;

    wire hit = acc_vld & ~acc_stale & trk_vld & (acc_addr == trk_addr);
    assign hf_event = hit & acc_sbe & (acc_pos == trk_pos);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            trk_vld    <= 1'b0;
            trk_addr   <= {ADDR_W{1'b0}};
            trk_pos    <= 8'd0;
            hard_fault <= 1'b0;
            hf_addr    <= {ADDR_W{1'b0}};
            hf_pos     <= 8'd0;
        end else begin
            // tracker
            if (wb_do) begin
                trk_vld  <= 1'b1;
                trk_addr <= acc_addr;
                trk_pos  <= acc_pos;
            end else if (hit) begin
                trk_vld  <= 1'b0;
            end else if (user_wr && trk_vld && user_wr_addr == trk_addr) begin
                trk_vld  <= 1'b0;
            end

            // sticky status
            if (hf_event) begin
                hard_fault <= 1'b1;
                hf_addr    <= acc_addr;
                hf_pos     <= acc_pos;
            end else if (clr) begin
                hard_fault <= 1'b0;
            end
        end
    end
endmodule
