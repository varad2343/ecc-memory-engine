`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// ecc_engine_top.v  -  SEC-DED ECC memory protection engine, v2
//
//   WRITE : wr_data -> encoder -> [persistent bit-flip fault] -> RAM
//   READ  : RAM -> [transient bit-flip fault] -> [stuck-at cell] -> decoder
//
//   User read latency: 2 clocks (rd_en -> rd_valid), same as v1.
//     cycle 0 : rd_en/rd_addr sampled, RAM read
//     cycle 1 : decode stage ("stage 1"); write-back of a corrected word
//     cycle 2 : rd_valid, rd_data, err_single/err_double, err_syndrome, err_pos
//
//   The user port never stalls: user reads and writes are accepted in every
//   cycle and always have priority over the background scrubber, which only
//   uses the RAM read port in cycles without a user read and the RAM write
//   port in cycles without a user write (see ecc_scrubber.v).  No ready signal
//   is therefore needed on the user port.
//
//   Same-cycle read and write of one address returns the OLD word
//   (read-first RAM), as in v1.
//
//   Write-back of a corrected word (one shared write-back path):
//     * background scrubber read with a single-bit error  (always), or
//     * user read with a single-bit error when CTRL.SOR_EN = 1 (scrub-on-read)
//     and only if no user write happens in this cycle and the address was not
//     written by the user while it was being read.
//
//   Control and status: APB3 register block (ecc_csr_apb.v), one irq output.
// -----------------------------------------------------------------------------
module ecc_engine_top #(
    parameter DATA_W = 32,
    parameter PAR_W  = 6,
    parameter ADDR_W = 8                // 256 words
) (
    input  wire                   clk,          // also APB PCLK
    input  wire                   rst_n,        // also APB PRESETn

    // user write port
    input  wire                   wr_en,
    input  wire [ADDR_W-1:0]      wr_addr,
    input  wire [DATA_W-1:0]      wr_data,

    // user read port
    input  wire                   rd_en,
    input  wire [ADDR_W-1:0]      rd_addr,
    output reg                    rd_valid,
    output reg  [DATA_W-1:0]      rd_data,

    // error status, aligned with rd_valid
    output reg                    err_single,   // corrected
    output reg                    err_double,   // uncorrectable
    output reg  [PAR_W-1:0]       err_syndrome,
    output reg  [7:0]             err_pos,
    output reg  [DATA_W+PAR_W:0]  dbg_inj_mask, // debug: transient mask applied to this read

    // APB3 slave
    input  wire                   PSEL,
    input  wire                   PENABLE,
    input  wire                   PWRITE,
    input  wire [7:0]             PADDR,
    input  wire [31:0]            PWDATA,
    output wire [31:0]            PRDATA,
    output wire                   PREADY,
    output wire                   PSLVERR,

    output wire                   irq
);
    localparam CODE_W = DATA_W + PAR_W + 1;

    // ------------------------------------------------------------ CSR wires
    wire              scrub_en, sor_en, fi_en, fi_persist;
    wire [1:0]        fi_mode;
    wire [7:0]        fi_bit_a, fi_bit_b;
    wire [15:0]       scrub_interval;
    wire              stuck_en, stuck_val;
    wire [7:0]        stuck_bit;
    wire [ADDR_W-1:0] stuck_addr;
    wire [15:0]       sbe_thresh;
    wire              cnt_clr, hf_clr, ovf_clr, log_pop, log_flush;

    // ------------------------------------------------------------ write path
    wire [CODE_W-1:0] enc_code;
    wire [CODE_W-1:0] fi_mask;
    wire [CODE_W-1:0] stk_mask;

    ecc_encoder #(.DATA_W(DATA_W), .PAR_W(PAR_W)) u_enc (
        .data_in  (wr_data),
        .code_out (enc_code)
    );

    wire [CODE_W-1:0] wr_code =
        enc_code ^ ((fi_en && fi_persist) ? fi_mask : {CODE_W{1'b0}});

    // ------------------------------------------------------------ read port arbitration
    wire              scr_rd;               // scrubber read granted this cycle
    wire [ADDR_W-1:0] scr_addr;

    wire              mem_re    = rd_en | scr_rd;
    wire [ADDR_W-1:0] mem_raddr = rd_en ? rd_addr : scr_addr;

    // ------------------------------------------------------------ memory
    wire [CODE_W-1:0] mem_q;
    wire [CODE_W-1:0] dec_code_corr;
    wire              wb_do;

    reg               u_vld_q;              // stage 1 holds a user read
    reg               s_vld_q;              // stage 1 holds a scrubber read
    reg  [ADDR_W-1:0] addr_q;
    reg  [CODE_W-1:0] mask_q;
    reg               coll_q;               // user wrote this address during the read
    reg               stale_q;              // read overlapped a write-back of this address

    wire              mem_we    = wr_en | wb_do;
    wire [ADDR_W-1:0] mem_waddr = wr_en ? wr_addr : addr_q;
    wire [CODE_W-1:0] mem_wdata = wr_en ? wr_code : dec_code_corr;

    ecc_memory #(.WIDTH(CODE_W), .ADDR_W(ADDR_W)) u_mem (
        .clk   (clk),
        .we    (mem_we),
        .waddr (mem_waddr),
        .wdata (mem_wdata),
        .re    (mem_re),
        .raddr (mem_raddr),
        .rdata (mem_q)
    );

    // ------------------------------------------------------------ stage 1
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            u_vld_q <= 1'b0;
            s_vld_q <= 1'b0;
            addr_q  <= {ADDR_W{1'b0}};
            mask_q  <= {CODE_W{1'b0}};
            coll_q  <= 1'b0;
            stale_q <= 1'b0;
        end else begin
            u_vld_q <= rd_en;
            s_vld_q <= scr_rd;
            if (mem_re) begin
                addr_q  <= mem_raddr;
                mask_q  <= (rd_en && fi_en && !fi_persist) ? fi_mask : {CODE_W{1'b0}};
                coll_q  <= wr_en && (wr_addr == mem_raddr);
                stale_q <= wb_do && (addr_q == mem_raddr);
            end
        end
    end

    fault_injector #(.CODE_W(CODE_W), .ADDR_W(ADDR_W)) u_fi (
        .clk        (clk),
        .rst_n      (rst_n),
        .mode       (fi_mode),
        .bit_a      (fi_bit_a),
        .bit_b      (fi_bit_b),
        .mask       (fi_mask),
        .stuck_en   (stuck_en),
        .stuck_addr (stuck_addr),
        .stuck_bit  (stuck_bit),
        .chk_addr   (addr_q),
        .stk_mask   (stk_mask)
    );

    wire [CODE_W-1:0] flip_code = mem_q ^ mask_q;
    wire [CODE_W-1:0] rd_code   = (flip_code & ~stk_mask) |
                                  (stuck_val ? stk_mask : {CODE_W{1'b0}});

    wire [DATA_W-1:0] dec_data;
    wire              dec_sbe, dec_dbe;
    wire [PAR_W-1:0]  dec_syn;
    wire [7:0]        dec_pos;

    ecc_decoder #(.DATA_W(DATA_W), .PAR_W(PAR_W)) u_dec (
        .code_in   (rd_code),
        .data_out  (dec_data),
        .code_corr (dec_code_corr),
        .sbe       (dec_sbe),
        .dbe       (dec_dbe),
        .syndrome  (dec_syn),
        .err_pos   (dec_pos)
    );

    wire acc_vld = u_vld_q | s_vld_q;
    wire acc_sbe = acc_vld & dec_sbe;
    wire acc_dbe = acc_vld & dec_dbe;

    // shared write-back of the corrected codeword
    wire wb_req = dec_sbe & (s_vld_q | (u_vld_q & sor_en));
    assign wb_do = wb_req & ~wr_en & ~coll_q;

    // ------------------------------------------------------------ background scrubber
    wire        scrub_busy;
    wire [15:0] scrub_pass, scrub_corr, scrub_dbe;

    ecc_scrubber #(.ADDR_W(ADDR_W)) u_scrub (
        .clk        (clk),
        .rst_n      (rst_n),
        .en         (scrub_en),
        .interval   (scrub_interval),
        .cnt_clr    (cnt_clr),
        .user_rd    (rd_en),
        .scr_rd     (scr_rd),
        .scr_addr   (scr_addr),
        .chk_sbe    (s_vld_q & dec_sbe),
        .chk_dbe    (s_vld_q & dec_dbe),
        .wb_done    (s_vld_q & wb_do),
        .busy       (scrub_busy),
        .pass_count (scrub_pass),
        .corr_count (scrub_corr),
        .dbe_count  (scrub_dbe)
    );

    // ------------------------------------------------------------ hard-fault detector
    wire              hard_fault, hf_event;
    wire [ADDR_W-1:0] hf_addr;
    wire [7:0]        hf_pos;

    ecc_hard_fault #(.ADDR_W(ADDR_W)) u_hf (
        .clk          (clk),
        .rst_n        (rst_n),
        .acc_vld      (acc_vld),
        .acc_stale    (stale_q),
        .acc_addr     (addr_q),
        .acc_sbe      (dec_sbe),
        .acc_pos      (dec_pos),
        .wb_do        (wb_do),
        .user_wr      (wr_en),
        .user_wr_addr (wr_addr),
        .clr          (hf_clr),
        .hard_fault   (hard_fault),
        .hf_addr      (hf_addr),
        .hf_pos       (hf_pos),
        .hf_event     (hf_event)
    );

    // ------------------------------------------------------------ error log
    wire [ADDR_W-1:0] log_addr;
    wire              log_dbl, log_src, log_empty, log_full, log_ovf;
    wire [PAR_W-1:0]  log_syn;
    wire [7:0]        log_pos;
    wire [3:0]        log_count;

    ecc_err_log #(.ADDR_W(ADDR_W), .PAR_W(PAR_W), .DEPTH(8), .PTR_W(3)) u_log (
        .clk           (clk),
        .rst_n         (rst_n),
        .push          (acc_sbe | acc_dbe),
        .in_addr       (addr_q),
        .in_dbl        (dec_dbe),
        .in_src        (s_vld_q),
        .in_syndrome   (dec_syn),
        .in_pos        (dec_sbe ? dec_pos : 8'hFF),
        .pop           (log_pop),
        .flush         (log_flush),
        .ovf_clr       (ovf_clr),
        .head_addr     (log_addr),
        .head_dbl      (log_dbl),
        .head_src      (log_src),
        .head_syndrome (log_syn),
        .head_pos      (log_pos),
        .count         (log_count),
        .empty         (log_empty),
        .full          (log_full),
        .overflow      (log_ovf)
    );

    // ------------------------------------------------------------ stage 2 (user read output) + counters
    reg  [15:0] sbe_count, dbe_count;

    wire u_sbe = u_vld_q & dec_sbe;
    wire u_dbe = u_vld_q & dec_dbe;
    wire sbe_inc = u_sbe & ~cnt_clr & (sbe_count != 16'hFFFF);
    wire ev_thresh = sbe_inc & (sbe_thresh != 16'd0) &
                     ((sbe_count + 16'd1) == sbe_thresh);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rd_valid     <= 1'b0;
            rd_data      <= {DATA_W{1'b0}};
            err_single   <= 1'b0;
            err_double   <= 1'b0;
            err_syndrome <= {PAR_W{1'b0}};
            err_pos      <= 8'd0;
            dbg_inj_mask <= {CODE_W{1'b0}};
            sbe_count    <= 16'd0;
            dbe_count    <= 16'd0;
        end else begin
            rd_valid   <= u_vld_q;
            err_single <= u_sbe;
            err_double <= u_dbe;
            if (u_vld_q) begin
                rd_data      <= dec_data;
                err_syndrome <= dec_syn;
                err_pos      <= dec_pos;
                dbg_inj_mask <= mask_q;
            end

            if (cnt_clr) begin
                sbe_count <= 16'd0;
                dbe_count <= 16'd0;
            end else begin
                if (sbe_inc) sbe_count <= sbe_count + 16'd1;
                if (u_dbe && dbe_count != 16'hFFFF) dbe_count <= dbe_count + 16'd1;
            end
        end
    end

    // ------------------------------------------------------------ CSR block
    ecc_csr_apb #(.DATA_W(DATA_W), .PAR_W(PAR_W), .ADDR_W(ADDR_W)) u_csr (
        .clk            (clk),
        .rst_n          (rst_n),
        .PSEL           (PSEL),
        .PENABLE        (PENABLE),
        .PWRITE         (PWRITE),
        .PADDR          (PADDR),
        .PWDATA         (PWDATA),
        .PRDATA         (PRDATA),
        .PREADY         (PREADY),
        .PSLVERR        (PSLVERR),
        .scrub_en       (scrub_en),
        .sor_en         (sor_en),
        .fi_en          (fi_en),
        .fi_persist     (fi_persist),
        .fi_mode        (fi_mode),
        .fi_bit_a       (fi_bit_a),
        .fi_bit_b       (fi_bit_b),
        .scrub_interval (scrub_interval),
        .stuck_en       (stuck_en),
        .stuck_val      (stuck_val),
        .stuck_bit      (stuck_bit),
        .stuck_addr     (stuck_addr),
        .sbe_thresh     (sbe_thresh),
        .cnt_clr        (cnt_clr),
        .hf_clr         (hf_clr),
        .ovf_clr        (ovf_clr),
        .log_pop        (log_pop),
        .log_flush      (log_flush),
        .hard_fault     (hard_fault),
        .hf_addr        (hf_addr),
        .hf_pos         (hf_pos),
        .scrub_busy     (scrub_busy),
        .scrub_addr     (scr_addr),
        .scrub_pass     (scrub_pass),
        .scrub_corr     (scrub_corr),
        .scrub_dbe      (scrub_dbe),
        .sbe_count      (sbe_count),
        .dbe_count      (dbe_count),
        .log_empty      (log_empty),
        .log_full       (log_full),
        .log_ovf        (log_ovf),
        .log_count      (log_count),
        .log_addr       (log_addr),
        .log_dbl        (log_dbl),
        .log_src        (log_src),
        .log_syndrome   (log_syn),
        .log_pos        (log_pos),
        .ev_sbe         (acc_sbe),
        .ev_dbe         (acc_dbe),
        .ev_thresh      (ev_thresh),
        .ev_hard        (hf_event),
        .irq            (irq)
    );
endmodule
