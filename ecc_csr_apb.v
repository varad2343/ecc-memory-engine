`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// ecc_csr_apb.v  -  AMBA APB3 control/status register block
//
//   * PCLK = clk, PRESETn = rst_n (same clock domain as the engine)
//   * zero wait states: PREADY is always 1
//   * PSLVERR = 1 for an access to an unmapped address (write is ignored)
//   * writes to read-only registers are ignored (no error)
//   * PRDATA is driven combinationally during a read transfer, 0 otherwise
//
//   Register map (byte offsets, 32-bit registers)
//   0x00 CTRL        RW  [0] SCRUB_EN  [1] SOR_EN (scrub-on-read)  [2] FI_EN
//                        [3] FI_PERSIST [5:4] FI_MODE  [8] CNT_CLR (W, self-clear)
//   0x04 FI_BITS     RW  [7:0] BIT_A  [15:8] BIT_B
//   0x08 SCRUB_IVL   RW  [15:0] idle cycles between scrub steps
//   0x0C STUCK       RW  [0] STUCK_EN [1] STUCK_VAL [15:8] STUCK_BIT [31:16] STUCK_ADDR
//   0x10 STATUS      RO/W1C [0] HARD_FAULT (W1C) [1] LOG_OVF (W1C) [2] SCRUB_BUSY
//                        [3] LOG_EMPTY [4] LOG_FULL [11:8] LOG_COUNT
//   0x14 HF_INFO     RO  [15:0] hard-fault address  [23:16] hard-fault bit
//   0x18 SBE_CNT     RO  [15:0] corrected errors on user reads
//   0x1C DBE_CNT     RO  [15:0] uncorrectable errors on user reads
//   0x20 SBE_THRESH  RW  [15:0] SBE count that raises IRQ bit 2 (0 = off)
//   0x24 SCRUB_PASS  RO  [15:0] completed scrub passes
//   0x28 SCRUB_ADDR  RO  current scrub address
//   0x2C SCRUB_CORR  RO  [15:0] words corrected by the scrubber
//   0x30 SCRUB_DBE   RO  [15:0] uncorrectable words found by the scrubber
//   0x34 LOG_INFO    RO  head of error log: [7:0] BIT (FF=double) [8+:PAR_W] SYNDROME
//                        [16] TYPE (1=double) [17] SRC (1=scrubber) [31] VALID
//   0x38 LOG_ADDR    RO  head of error log: address
//   0x3C LOG_CTRL    WO  [0] POP  [1] FLUSH (reads 0)
//   0x40 IRQ_EN      RW  [0] SBE [1] DBE [2] SBE_THRESH [3] HARD_FAULT
//   0x44 IRQ_STATUS  W1C same bits as IRQ_EN
//   0x48 ID          RO  32'hECC5_0002
//   0x4C CONFIG      RO  [7:0] DATA_W [15:8] PAR_W [23:16] ADDR_W
//
//   irq = |(IRQ_STATUS & IRQ_EN)
// -----------------------------------------------------------------------------
module ecc_csr_apb #(
    parameter DATA_W = 32,
    parameter PAR_W  = 6,
    parameter ADDR_W = 8          // must be <= 16 (field width in STUCK/HF_INFO)
) (
    input  wire               clk,
    input  wire               rst_n,

    // APB3 slave
    input  wire               PSEL,
    input  wire               PENABLE,
    input  wire               PWRITE,
    input  wire [7:0]         PADDR,
    input  wire [31:0]        PWDATA,
    output reg  [31:0]        PRDATA,
    output wire               PREADY,
    output wire               PSLVERR,

    // control outputs
    output reg                scrub_en,
    output reg                sor_en,
    output reg                fi_en,
    output reg                fi_persist,
    output reg  [1:0]         fi_mode,
    output reg  [7:0]         fi_bit_a,
    output reg  [7:0]         fi_bit_b,
    output reg  [15:0]        scrub_interval,
    output reg                stuck_en,
    output reg                stuck_val,
    output reg  [7:0]         stuck_bit,
    output reg  [ADDR_W-1:0]  stuck_addr,
    output reg  [15:0]        sbe_thresh,
    output wire               cnt_clr,      // 1-cycle pulses
    output wire               hf_clr,
    output wire               ovf_clr,
    output wire               log_pop,
    output wire               log_flush,

    // status inputs
    input  wire               hard_fault,
    input  wire [ADDR_W-1:0]  hf_addr,
    input  wire [7:0]         hf_pos,
    input  wire               scrub_busy,
    input  wire [ADDR_W-1:0]  scrub_addr,
    input  wire [15:0]        scrub_pass,
    input  wire [15:0]        scrub_corr,
    input  wire [15:0]        scrub_dbe,
    input  wire [15:0]        sbe_count,
    input  wire [15:0]        dbe_count,
    input  wire               log_empty,
    input  wire               log_full,
    input  wire               log_ovf,
    input  wire [3:0]         log_count,
    input  wire [ADDR_W-1:0]  log_addr,
    input  wire               log_dbl,
    input  wire               log_src,
    input  wire [PAR_W-1:0]   log_syndrome,
    input  wire [7:0]         log_pos,

    // interrupt events (1-cycle pulses)
    input  wire               ev_sbe,
    input  wire               ev_dbe,
    input  wire               ev_thresh,
    input  wire               ev_hard,
    output wire               irq
);
    // ------------------------------------------------------------ decode
    localparam [7:0] A_CTRL   = 8'h00, A_FIBITS = 8'h04, A_IVL    = 8'h08,
                     A_STUCK  = 8'h0C, A_STATUS = 8'h10, A_HFINFO = 8'h14,
                     A_SBECNT = 8'h18, A_DBECNT = 8'h1C, A_THRESH = 8'h20,
                     A_SPASS  = 8'h24, A_SADDR  = 8'h28, A_SCORR  = 8'h2C,
                     A_SDBE   = 8'h30, A_LINFO  = 8'h34, A_LADDR  = 8'h38,
                     A_LCTRL  = 8'h3C, A_IRQEN  = 8'h40, A_IRQST  = 8'h44,
                     A_ID     = 8'h48, A_CONFIG = 8'h4C;

    localparam [31:0] ID_VALUE = 32'hECC5_0002;

    reg addr_ok;
    always @* begin
        case (PADDR)
            A_CTRL, A_FIBITS, A_IVL, A_STUCK, A_STATUS, A_HFINFO,
            A_SBECNT, A_DBECNT, A_THRESH, A_SPASS, A_SADDR, A_SCORR,
            A_SDBE, A_LINFO, A_LADDR, A_LCTRL, A_IRQEN, A_IRQST,
            A_ID, A_CONFIG: addr_ok = 1'b1;
            default:        addr_ok = 1'b0;
        endcase
    end

    wire access = PSEL & PENABLE;
    wire wr     = access & PWRITE & addr_ok;

    assign PREADY  = 1'b1;
    assign PSLVERR = access & ~addr_ok;

    // ------------------------------------------------------------ write pulses
    assign cnt_clr   = wr & (PADDR == A_CTRL)   & PWDATA[8];
    assign hf_clr    = wr & (PADDR == A_STATUS) & PWDATA[0];
    assign ovf_clr   = wr & (PADDR == A_STATUS) & PWDATA[1];
    assign log_pop   = wr & (PADDR == A_LCTRL)  & PWDATA[0];
    assign log_flush = wr & (PADDR == A_LCTRL)  & PWDATA[1];

    // ------------------------------------------------------------ RW registers
    reg [3:0] irq_en;
    reg [3:0] irq_status;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            scrub_en       <= 1'b0;
            sor_en         <= 1'b0;
            fi_en          <= 1'b0;
            fi_persist     <= 1'b0;
            fi_mode        <= 2'b00;
            fi_bit_a       <= 8'd0;
            fi_bit_b       <= 8'd0;
            scrub_interval <= 16'd0;
            stuck_en       <= 1'b0;
            stuck_val      <= 1'b0;
            stuck_bit      <= 8'd0;
            stuck_addr     <= {ADDR_W{1'b0}};
            sbe_thresh     <= 16'd0;
            irq_en         <= 4'd0;
        end else if (wr) begin
            case (PADDR)
                A_CTRL: begin
                    scrub_en   <= PWDATA[0];
                    sor_en     <= PWDATA[1];
                    fi_en      <= PWDATA[2];
                    fi_persist <= PWDATA[3];
                    fi_mode    <= PWDATA[5:4];
                end
                A_FIBITS: begin
                    fi_bit_a <= PWDATA[7:0];
                    fi_bit_b <= PWDATA[15:8];
                end
                A_IVL:    scrub_interval <= PWDATA[15:0];
                A_STUCK: begin
                    stuck_en   <= PWDATA[0];
                    stuck_val  <= PWDATA[1];
                    stuck_bit  <= PWDATA[15:8];
                    stuck_addr <= PWDATA[16 +: ADDR_W];
                end
                A_THRESH: sbe_thresh <= PWDATA[15:0];
                A_IRQEN:  irq_en     <= PWDATA[3:0];
                default: ;
            endcase
        end
    end

    // ------------------------------------------------------------ interrupts
    wire [3:0] ev     = {ev_hard, ev_thresh, ev_dbe, ev_sbe};
    wire [3:0] w1c    = (wr && PADDR == A_IRQST) ? PWDATA[3:0] : 4'd0;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            irq_status <= 4'd0;
        else
            irq_status <= (irq_status & ~w1c) | ev;     // a new event wins
    end

    assign irq = |(irq_status & irq_en);

    // ------------------------------------------------------------ read mux
    reg [31:0] rd;
    always @* begin
        rd = 32'd0;
        case (PADDR)
            A_CTRL: begin
                rd[0]   = scrub_en;
                rd[1]   = sor_en;
                rd[2]   = fi_en;
                rd[3]   = fi_persist;
                rd[5:4] = fi_mode;
            end
            A_FIBITS: begin
                rd[7:0]  = fi_bit_a;
                rd[15:8] = fi_bit_b;
            end
            A_IVL:    rd[15:0] = scrub_interval;
            A_STUCK: begin
                rd[0]            = stuck_en;
                rd[1]            = stuck_val;
                rd[15:8]         = stuck_bit;
                rd[16 +: ADDR_W] = stuck_addr;
            end
            A_STATUS: begin
                rd[0]    = hard_fault;
                rd[1]    = log_ovf;
                rd[2]    = scrub_busy;
                rd[3]    = log_empty;
                rd[4]    = log_full;
                rd[11:8] = log_count;
            end
            A_HFINFO: begin
                rd[ADDR_W-1:0] = hf_addr;
                rd[23:16]      = hf_pos;
            end
            A_SBECNT: rd[15:0] = sbe_count;
            A_DBECNT: rd[15:0] = dbe_count;
            A_THRESH: rd[15:0] = sbe_thresh;
            A_SPASS:  rd[15:0] = scrub_pass;
            A_SADDR:  rd[ADDR_W-1:0] = scrub_addr;
            A_SCORR:  rd[15:0] = scrub_corr;
            A_SDBE:   rd[15:0] = scrub_dbe;
            A_LINFO: begin
                if (!log_empty) begin
                    rd[7:0]         = log_pos;
                    rd[8 +: PAR_W]  = log_syndrome;
                    rd[16]          = log_dbl;
                    rd[17]          = log_src;
                    rd[31]          = 1'b1;
                end
            end
            A_LADDR: begin
                if (!log_empty) rd[ADDR_W-1:0] = log_addr;
            end
            A_IRQEN:  rd[3:0] = irq_en;
            A_IRQST:  rd[3:0] = irq_status;
            A_ID:     rd      = ID_VALUE;
            A_CONFIG: begin
                rd[7:0]   = DATA_W;
                rd[15:8]  = PAR_W;
                rd[23:16] = ADDR_W;
            end
            default:  rd = 32'd0;
        endcase
    end

    always @* begin
        if (PSEL && !PWRITE)
            PRDATA = rd;
        else
            PRDATA = 32'd0;
    end
endmodule
