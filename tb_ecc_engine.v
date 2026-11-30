`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// tb_ecc_engine.v  -  Self-checking testbench for ecc_engine_top (v2)
//
//   Reference model : model[] holds the data each address must return,
//                     ref_encode() is an independent (39,32) encoder used to
//                     check the raw RAM contents.
//   Bus model       : apb_wr / apb_rd tasks (APB3, zero wait states).
//
//   T1  APB register access (read-back, ID/CONFIG, PSLVERR on unmapped address)
//   T2  clean write/read of all 256 words
//   T3  transient single-bit fault in each of the 39 codeword bits
//   T4  transient double-bit fault in all 741 bit pairs
//   T5  persistent faults: scrub-on-read repair, double fault + rewrite
//   T6  background scrubber: 64 faulty words, full pass, counters, interval
//   T7  scrubber vs random user traffic (interval 0, scrub-on-read on)
//   T8  stuck-at cell -> hard fault (via scrub-on-read and via scrubber)
//   T9  error log contents and overflow
//   T10 interrupts: status, enable mask, write-1-to-clear
//   T11 random fault campaign, 5000 reads, checked against mask popcount
//   T12 error counters and counter clear
//
//   Run with +vcd to dump ecc_engine.vcd.
// -----------------------------------------------------------------------------
module tb_ecc_engine;
    localparam DATA_W = 32;
    localparam PAR_W  = 6;
    localparam ADDR_W = 8;
    localparam CODE_W = DATA_W + PAR_W + 1;
    localparam DEPTH  = 1 << ADDR_W;

    // register offsets
    localparam [7:0] R_CTRL = 8'h00, R_FIBITS = 8'h04, R_IVL = 8'h08,
                     R_STUCK = 8'h0C, R_STATUS = 8'h10, R_HFINFO = 8'h14,
                     R_SBECNT = 8'h18, R_DBECNT = 8'h1C, R_THRESH = 8'h20,
                     R_SPASS = 8'h24, R_SADDR = 8'h28, R_SCORR = 8'h2C,
                     R_SDBE = 8'h30, R_LINFO = 8'h34, R_LADDR = 8'h38,
                     R_LCTRL = 8'h3C, R_IRQEN = 8'h40, R_IRQST = 8'h44,
                     R_ID = 8'h48, R_CONFIG = 8'h4C;

    reg                  clk = 1'b0;
    reg                  rst_n = 1'b0;
    reg                  wr_en = 1'b0;
    reg  [ADDR_W-1:0]    wr_addr = 0;
    reg  [DATA_W-1:0]    wr_data = 0;
    reg                  rd_en = 1'b0;
    reg  [ADDR_W-1:0]    rd_addr = 0;
    wire                 rd_valid;
    wire [DATA_W-1:0]    rd_data;
    wire                 err_single, err_double;
    wire [PAR_W-1:0]     err_syndrome;
    wire [7:0]           err_pos;
    wire [CODE_W-1:0]    dbg_inj_mask;

    reg                  PSEL = 1'b0, PENABLE = 1'b0, PWRITE = 1'b0;
    reg  [7:0]           PADDR = 8'd0;
    reg  [31:0]          PWDATA = 32'd0;
    wire [31:0]          PRDATA;
    wire                 PREADY, PSLVERR;
    wire                 irq;

    ecc_engine_top #(.DATA_W(DATA_W), .PAR_W(PAR_W), .ADDR_W(ADDR_W)) dut (
        .clk(clk), .rst_n(rst_n),
        .wr_en(wr_en), .wr_addr(wr_addr), .wr_data(wr_data),
        .rd_en(rd_en), .rd_addr(rd_addr), .rd_valid(rd_valid), .rd_data(rd_data),
        .err_single(err_single), .err_double(err_double),
        .err_syndrome(err_syndrome), .err_pos(err_pos), .dbg_inj_mask(dbg_inj_mask),
        .PSEL(PSEL), .PENABLE(PENABLE), .PWRITE(PWRITE), .PADDR(PADDR),
        .PWDATA(PWDATA), .PRDATA(PRDATA), .PREADY(PREADY), .PSLVERR(PSLVERR),
        .irq(irq)
    );

    always #5 clk = ~clk;

    integer cyc = 0;
    always @(posedge clk) cyc = cyc + 1;

    // ------------------------------------------------------------ scoreboard
    reg [DATA_W-1:0] model [0:DEPTH-1];
    integer errors  = 0;
    integer checks  = 0;
    integer exp_sbe = 0;
    integer exp_dbe = 0;
    integer t_err;
    integer a, b, n, k, i;
    reg [31:0] r, r2;
    reg        last_slverr;
    reg [CODE_W-1:0] cw;

    // CTRL shadow
    reg c_scrub = 0, c_sor = 0, c_fi = 0, c_pers = 0;
    reg [1:0] c_mode = 0;

    // ------------------------------------------------------------ reference encoder
    function [CODE_W-1:0] ref_encode;
        input [DATA_W-1:0] d;
        integer p, q, di;
        reg [CODE_W-1:0] c;
        begin
            c  = 0;
            di = 0;
            for (p = 1; p < CODE_W; p = p + 1)
                if ((p & (p - 1)) != 0) begin
                    c[p] = d[di];
                    di = di + 1;
                end
            for (q = 0; q < PAR_W; q = q + 1)
                for (p = 1; p < CODE_W; p = p + 1)
                    if (((p >> q) & 1) && p != (1 << q))
                        c[1 << q] = c[1 << q] ^ c[p];
            c[0] = ^c[CODE_W-1:1];
            ref_encode = c;
        end
    endfunction

    function integer popcount;
        input [CODE_W-1:0] v;
        integer q;
        begin
            popcount = 0;
            for (q = 0; q < CODE_W; q = q + 1)
                popcount = popcount + v[q];
        end
    endfunction

    function integer lowest_bit;
        input [CODE_W-1:0] v;
        integer q;
        begin
            lowest_bit = -1;
            for (q = CODE_W - 1; q >= 0; q = q - 1)
                if (v[q]) lowest_bit = q;
        end
    endfunction

    // number of RAM words that differ from ref_encode(model)
    function integer raw_bad_words;
        input dummy;
        integer w;
        begin
            raw_bad_words = 0;
            for (w = 0; w < DEPTH; w = w + 1)
                if (dut.u_mem.mem[w] !== ref_encode(model[w]))
                    raw_bad_words = raw_bad_words + 1;
        end
    endfunction

    task fail;
        input [8*80-1:0] msg;
        begin
            errors = errors + 1;
            $display("  FAIL @%0t: %0s", $time, msg);
        end
    endtask

    task expect32;
        input [8*40-1:0] what;
        input [31:0] got, exp;
        begin
            if (got !== exp) begin
                errors = errors + 1;
                $display("  FAIL @%0t: %0s = %h, expected %h", $time, what, got, exp);
            end
        end
    endtask

    // ------------------------------------------------------------ APB tasks
    task apb_wr;
        input [7:0]  addr;
        input [31:0] data;
        begin
            @(negedge clk);
            PSEL = 1'b1; PENABLE = 1'b0; PWRITE = 1'b1; PADDR = addr; PWDATA = data;
            @(negedge clk);
            PENABLE = 1'b1;
            #1;
            last_slverr = PSLVERR;
            if (PREADY !== 1'b1) fail("PREADY not 1");
            @(posedge clk);
            #1;
            PSEL = 1'b0; PENABLE = 1'b0; PWRITE = 1'b0;
        end
    endtask

    task apb_rd;
        input  [7:0]  addr;
        output [31:0] data;
        begin
            @(negedge clk);
            PSEL = 1'b1; PENABLE = 1'b0; PWRITE = 1'b0; PADDR = addr;
            @(negedge clk);
            PENABLE = 1'b1;
            #1;
            data = PRDATA;
            last_slverr = PSLVERR;
            if (PREADY !== 1'b1) fail("PREADY not 1");
            @(posedge clk);
            #1;
            PSEL = 1'b0; PENABLE = 1'b0;
        end
    endtask

    task set_ctrl;
        begin
            apb_wr(R_CTRL, {26'd0, c_mode, c_pers, c_fi, c_sor, c_scrub});
        end
    endtask

    task fi_set;            // fault injection control + bits
        input       en, pers;
        input [1:0] mode;
        input [7:0] ba, bb;
        begin
            apb_wr(R_FIBITS, {16'd0, bb, ba});
            c_fi = en; c_pers = pers; c_mode = mode;
            set_ctrl;
        end
    endtask

    task cnt_clear;
        begin
            apb_wr(R_CTRL, {23'd0, 1'b1, 2'b00, c_mode, c_pers, c_fi, c_sor, c_scrub});
            exp_sbe = 0; exp_dbe = 0;
        end
    endtask

    // ------------------------------------------------------------ user port tasks
    task do_write;
        input [ADDR_W-1:0] addr;
        input [DATA_W-1:0] data;
        begin
            @(negedge clk);
            wr_en = 1'b1; wr_addr = addr; wr_data = data;
            @(negedge clk);
            wr_en = 1'b0;
            model[addr] = data;
        end
    endtask

    // persistent single-bit fault stored at addr (data = model value)
    task store_fault1;
        input [ADDR_W-1:0] addr;
        input [7:0]        bit_a;
        begin
            fi_set(1'b1, 1'b1, 2'b01, bit_a, 8'd0);
            do_write(addr, model[addr]);
            fi_set(1'b0, 1'b0, 2'b00, 8'd0, 8'd0);
        end
    endtask

    task do_read;
        input [ADDR_W-1:0] addr;
        begin
            @(negedge clk);
            rd_en = 1'b1; rd_addr = addr;
            @(negedge clk);
            rd_en = 1'b0;
            @(negedge clk);
            if (rd_valid !== 1'b1) fail("rd_valid missing");
        end
    endtask

    // compare DUT outputs with expectation (e_pos < 0 : position not checked)
    task check;
        input [ADDR_W-1:0] addr;
        input              e_sbe, e_dbe;
        input integer      e_pos;
        begin
            checks = checks + 1;
            if (e_sbe) exp_sbe = exp_sbe + 1;
            if (e_dbe) exp_dbe = exp_dbe + 1;
            if (err_single !== e_sbe || err_double !== e_dbe) begin
                errors = errors + 1;
                $display("  FAIL @%0t addr %0d: flags sbe=%b dbe=%b, expected sbe=%b dbe=%b",
                         $time, addr, err_single, err_double, e_sbe, e_dbe);
            end
            if (!e_dbe && rd_data !== model[addr]) begin
                errors = errors + 1;
                $display("  FAIL @%0t addr %0d: data %h, expected %h",
                         $time, addr, rd_data, model[addr]);
            end
            if (e_sbe && e_pos >= 0 && err_pos !== e_pos) begin
                errors = errors + 1;
                $display("  FAIL @%0t addr %0d: err_pos %0d, expected %0d",
                         $time, addr, err_pos, e_pos);
            end
        end
    endtask

    task report;
        input [8*56-1:0] name;
        begin
            if (errors == t_err) $display("%0s : PASS", name);
            else                 $display("%0s : FAIL", name);
            t_err = errors;
        end
    endtask

    // wait until SCRUB_PASS >= target (polls the APB, with timeout)
    task wait_pass;
        input integer target;
        integer guard;
        begin
            guard = 0;
            apb_rd(R_SPASS, r);
            while (r < target && guard < 20000) begin
                repeat (20) @(negedge clk);
                apb_rd(R_SPASS, r);
                guard = guard + 1;
            end
            if (r < target) fail("scrub pass timeout");
        end
    endtask

    // ------------------------------------------------------------ scrub pass timing monitor
    integer pass_t [0:7];
    integer pass_n = 0;
    always @(dut.scrub_pass) begin
        if (pass_n < 8) pass_t[pass_n] = cyc;
        pass_n = pass_n + 1;
    end

    // ------------------------------------------------------------ traffic test state
    reg [DATA_W-1:0] q_data [0:15];
    reg [ADDR_W-1:0] q_addr [0:15];
    integer q_wr = 0, q_rd = 0;
    integer n_issued = 0, n_returned = 0, n_mismatch = 0, n_dbe = 0;
    integer n_blocked = 0, n_coll = 0, n_stale = 0;
    reg     traffic_on = 1'b0;

    always @(posedge clk) if (traffic_on) begin
        if (dut.s_vld_q && dut.dec_sbe && !dut.wb_do) n_blocked = n_blocked + 1;
        if (dut.s_vld_q && dut.coll_q)                n_coll    = n_coll + 1;
        if ((dut.s_vld_q || dut.u_vld_q) && dut.stale_q) n_stale = n_stale + 1;
    end

    // ------------------------------------------------------------ arbitration monitor
    // Runs during the whole simulation and looks at the RAM ports:
    //   M1 the scrubber never uses the RAM read port in a user-read cycle
    //   M2 a user write always reaches the RAM unchanged (when FI is off)
    //   M3 after a scrub read with a single-bit error, the scrubber either
    //      wrote the corrected word to that address in the same cycle, or it
    //      retries the same address (it never skips a word)
    //   M4 SCRUB_CORR only counts write-backs that really reached the RAM
    reg         mon_pend = 1'b0;
    reg [ADDR_W-1:0] mon_addr;
    reg         mon_wrote = 1'b0, mon_prev_wrote = 1'b0;
    reg [15:0]  mon_corr = 16'd0;
    integer     mon_err = 0;

    always @(posedge clk) if (rst_n) begin
        if (dut.scr_rd && rd_en) begin
            mon_err = mon_err + 1; errors = errors + 1;
            $display("  FAIL MON1 @%0t: scrub read in a user-read cycle", $time);
        end
        if (wr_en && !dut.fi_en &&
            !(dut.u_mem.we && dut.u_mem.waddr == wr_addr && dut.u_mem.wdata === ref_encode(wr_data))) begin
            mon_err = mon_err + 1; errors = errors + 1;
            $display("  FAIL MON2 @%0t: user write did not reach the RAM", $time);
        end
        if (mon_pend && dut.scr_addr !== mon_addr) begin
            mon_err = mon_err + 1; errors = errors + 1;
            $display("  FAIL MON3 @%0t: scrubber skipped address %0d", $time, mon_addr);
        end
        if (dut.scrub_corr == mon_corr + 16'd1 && !mon_prev_wrote) begin
            mon_err = mon_err + 1; errors = errors + 1;
            $display("  FAIL MON4 @%0t: SCRUB_CORR counted a write-back that did not happen", $time);
        end
        // sample this cycle (values before the clock edge updates)
        mon_wrote = dut.s_vld_q && dut.dec_sbe && dut.u_mem.we && !wr_en &&
                    dut.u_mem.waddr == dut.addr_q && dut.u_mem.wdata === dut.dec_code_corr;
        mon_pend  = dut.s_vld_q && dut.dec_sbe && !mon_wrote;
        mon_addr  = dut.addr_q;
        mon_prev_wrote = mon_wrote;
        mon_corr  = dut.scrub_corr;
    end

    // ------------------------------------------------------------ main sequence
    initial begin
        if ($test$plusargs("vcd")) begin
            $dumpfile("ecc_engine.vcd");
            $dumpvars(0, tb_ecc_engine);
        end

        for (n = 0; n < DEPTH; n = n + 1) model[n] = 0;
        repeat (3) @(negedge clk);
        rst_n = 1'b1;
        t_err = 0;

        // ================================================================ T1
        apb_rd(R_ID, r);      expect32("ID", r, 32'hECC5_0002);
        if (last_slverr !== 1'b0) fail("PSLVERR on ID");
        apb_rd(R_CONFIG, r);  expect32("CONFIG", r, {8'd0, 8'd8, 8'd6, 8'd32});
        apb_wr(R_FIBITS, 32'hFFFF_A5C3);
        apb_rd(R_FIBITS, r);  expect32("FI_BITS", r, 32'h0000_A5C3);
        apb_wr(R_FIBITS, 32'd0);
        apb_wr(R_STUCK, 32'h00AB_2602);   // en = 0, val = 1, bit 0x26, addr 0xAB
        apb_rd(R_STUCK, r);   expect32("STUCK", r, 32'h00AB_2602);
        apb_wr(R_STUCK, 32'd0);
        apb_wr(R_THRESH, 32'h1234_5678);
        apb_rd(R_THRESH, r);  expect32("SBE_THRESH", r, 32'h0000_5678);
        apb_wr(R_THRESH, 32'd0);
        apb_wr(R_IVL, 32'h0001_00FF);
        apb_rd(R_IVL, r);     expect32("SCRUB_IVL", r, 32'h0000_00FF);
        apb_wr(R_IVL, 32'd0);
        apb_wr(R_IRQEN, 32'hFFFF_FFFF);
        apb_rd(R_IRQEN, r);   expect32("IRQ_EN", r, 32'h0000_000F);
        apb_wr(R_IRQEN, 32'd0);
        apb_rd(R_CTRL, r);    expect32("CTRL reset", r, 32'd0);
        apb_rd(R_STATUS, r);  expect32("STATUS reset", r, 32'h0000_0008);  // log empty
        apb_rd(R_LINFO, r);   expect32("LOG_INFO empty", r, 32'd0);
        apb_rd(8'h50, r);
        if (last_slverr !== 1'b1) fail("no PSLVERR on read of 0x50");
        apb_wr(8'hFC, 32'h1);
        if (last_slverr !== 1'b1) fail("no PSLVERR on write of 0xFC");
        apb_wr(R_CTRL, 32'd0);
        if (last_slverr !== 1'b0) fail("PSLVERR on CTRL");
        if (irq !== 1'b0) fail("irq after reset");
        report("T1  APB register access");

        // ================================================================ T2
        for (n = 0; n < DEPTH; n = n + 1)
            do_write(n, $random);
        for (n = 0; n < DEPTH; n = n + 1) begin
            do_read(n);
            check(n, 1'b0, 1'b0, -1);
        end
        if (raw_bad_words(0) != 0) fail("raw memory differs from reference encoder");
        report("T2  clean write/read, 256 words");

        // ================================================================ T3
        for (b = 0; b < CODE_W; b = b + 1) begin
            fi_set(1'b1, 1'b0, 2'b01, b, 8'd0);
            do_read(b);
            check(b, 1'b1, 1'b0, b);
        end
        fi_set(1'b0, 1'b0, 2'b00, 8'd0, 8'd0);
        report("T3  single-bit fault, all 39 bits");

        // ================================================================ T4
        k = 0;
        c_fi = 1; c_pers = 0; c_mode = 2'b10; set_ctrl;
        for (a = 0; a < CODE_W; a = a + 1)
            for (b = a + 1; b < CODE_W; b = b + 1) begin
                apb_wr(R_FIBITS, {16'd0, b[7:0], a[7:0]});
                do_read(k & (DEPTH - 1));
                check(k & (DEPTH - 1), 1'b0, 1'b1, -1);
                if (rd_data === model[k & (DEPTH - 1)] && err_double !== 1'b1)
                    fail("double error silently accepted");
                k = k + 1;
            end
        fi_set(1'b0, 1'b0, 2'b00, 8'd0, 8'd0);
        if (k != 741) fail("pair count is not 741");
        report("T4  double-bit fault, all 741 pairs");

        // ================================================================ T5
        model[5] = 32'hDEAD_BEEF;
        store_fault1(5, 17);
        if (dut.u_mem.mem[5] !== (ref_encode(32'hDEAD_BEEF) ^ (39'd1 << 17)))
            fail("persistent fault not stored");
        do_read(5);  check(5, 1'b1, 1'b0, 17);
        do_read(5);  check(5, 1'b1, 1'b0, 17);          // still there (SOR off)
        c_sor = 1; set_ctrl;
        do_read(5);  check(5, 1'b1, 1'b0, 17);          // corrected + written back
        do_read(5);  check(5, 1'b0, 1'b0, -1);          // memory is clean now
        c_sor = 0; set_ctrl;
        if (dut.u_mem.mem[5] !== ref_encode(32'hDEAD_BEEF)) fail("word 5 not repaired");
        apb_rd(R_STATUS, r);
        if (r[0] !== 1'b0) fail("false hard fault after soft-error repair");
        // persistent double fault, then recovery by rewriting
        fi_set(1'b1, 1'b1, 2'b10, 8'd3, 8'd30);
        do_write(6, 32'hCAFE_F00D);
        fi_set(1'b0, 1'b0, 2'b00, 8'd0, 8'd0);
        do_read(6);  check(6, 1'b0, 1'b1, -1);
        do_write(6, 32'hCAFE_F00D);
        do_read(6);  check(6, 1'b0, 1'b0, -1);
        report("T5  persistent fault: scrub-on-read, double+rewrite");

        // ================================================================ T6
        for (i = 0; i < 64; i = i + 1)
            store_fault1(i * 4 + 1, (i * 7) % CODE_W);
        if (raw_bad_words(0) != 64) fail("expected 64 faulty words in RAM");
        cnt_clear;
        apb_rd(R_SADDR, r);   expect32("SCRUB_ADDR start", r, 32'd0);
        apb_wr(R_IVL, 32'd3);
        c_scrub = 1; set_ctrl;
        pass_n = 0;
        wait_pass(2);
        c_scrub = 0; set_ctrl;
        repeat (10) @(negedge clk);
        apb_rd(R_STATUS, r);
        if (r[2] !== 1'b0) fail("scrubber still busy after disable");
        apb_rd(R_SCORR, r);   expect32("SCRUB_CORR", r, 32'd64);
        apb_rd(R_SDBE, r);    expect32("SCRUB_DBE", r, 32'd0);
        apb_rd(R_SPASS, r);   expect32("SCRUB_PASS", r, 32'd2);
        if (raw_bad_words(0) != 0) fail("raw memory not clean after scrub pass");
        // one pass = 256 steps x (interval 3 + 2) clocks
        if (pass_n < 2 || (pass_t[1] - pass_t[0]) != 256 * 5) begin
            errors = errors + 1;
            $display("  FAIL: scrub pass took %0d clocks, expected %0d",
                     pass_t[1] - pass_t[0], 256 * 5);
        end
        for (n = 0; n < DEPTH; n = n + 1) begin
            do_read(n);
            check(n, 1'b0, 1'b0, -1);
        end
        apb_rd(R_SBECNT, r);  expect32("user SBE_CNT after scrub", r, 32'd0);
        report("T6  background scrubber, 64 faulty words");

        // ================================================================ T7
        for (i = 0; i < 64; i = i + 1)
            store_fault1(i * 4 + 2, (i * 5 + 3) % CODE_W);
        cnt_clear;
        apb_wr(R_STATUS, 32'h3);               // clear hard fault / overflow
        apb_wr(R_IVL, 32'd0);
        c_scrub = 1; c_sor = 1; set_ctrl;
        traffic_on = 1'b1;
        for (n = 0; n < 6000; n = n + 1) begin
            @(negedge clk);
            // check a returning read
            if (rd_valid) begin
                n_returned = n_returned + 1;
                if (err_double) n_dbe = n_dbe + 1;
                if (rd_data !== q_data[q_rd]) begin
                    n_mismatch = n_mismatch + 1;
                    if (n_mismatch < 5)
                        $display("  FAIL @%0t: traffic read addr %0d data %h expected %h",
                                 $time, q_addr[q_rd], rd_data, q_data[q_rd]);
                end
                q_rd = (q_rd + 1) % 16;
            end
            // new random user traffic (biased towards the scrub address)
            r = $random;
            rd_en   = r[0];
            rd_addr = (r[3:1] == 0) ? dut.scr_addr : $random;
            wr_en   = (r[6:4] < 3);
            wr_addr = (r[9:7] < 2) ? dut.scr_addr : $random;
            wr_data = $random;
            if (rd_en) begin
                q_addr[q_wr] = rd_addr;
                q_data[q_wr] = model[rd_addr];   // read-first: value before this write
                q_wr = (q_wr + 1) % 16;
                n_issued = n_issued + 1;
            end
            if (wr_en) model[wr_addr] = wr_data;
        end
        rd_en = 1'b0; wr_en = 1'b0;
        repeat (3) begin
            @(negedge clk);
            if (rd_valid) begin
                n_returned = n_returned + 1;
                if (rd_data !== q_data[q_rd]) n_mismatch = n_mismatch + 1;
                q_rd = (q_rd + 1) % 16;
            end
        end
        traffic_on = 1'b0;
        if (n_mismatch != 0) fail("data mismatch under scrub traffic");
        if (n_issued != n_returned) fail("lost user reads");
        if (n_dbe != 0) fail("double error reported under traffic");
        $display("  info: %0d user reads, %0d blocked scrub write-backs, %0d scrub/user collisions, %0d stale reads",
                 n_issued, n_blocked, n_coll, n_stale);
        if (n_blocked == 0 || n_coll == 0) fail("arbitration conflicts were not exercised");
        apb_rd(R_SCORR, r);
        if (r == 0) fail("scrubber made no corrections under traffic");
        apb_rd(R_SPASS, r2);
        wait_pass(r2 + 2);
        c_scrub = 0; c_sor = 0; set_ctrl;
        repeat (10) @(negedge clk);
        if (raw_bad_words(0) != 0) fail("raw memory not clean after traffic + scrub");
        apb_rd(R_STATUS, r);
        if (r[0] !== 1'b0) fail("false hard fault under traffic");
        report("T7  scrubber vs user traffic, interval 0");

        // ================================================================ T8
        apb_wr(R_STATUS, 32'h1);
        // (a) stuck bit found by scrub-on-read
        model[8'h2A] = 32'h1357_9BDF;
        do_write(8'h2A, model[8'h2A]);
        cw = ref_encode(model[8'h2A]);
        apb_wr(R_STUCK, {8'd0, 8'h2A, 8'd13, 6'd0, ~cw[13], 1'b1});
        c_sor = 1; set_ctrl;
        do_read(8'h2A);  check(8'h2A, 1'b1, 1'b0, 13);
        apb_rd(R_STATUS, r);
        if (r[0] !== 1'b0) fail("hard fault raised too early");
        do_read(8'h2A);  check(8'h2A, 1'b1, 1'b0, 13);
        apb_rd(R_STATUS, r);
        if (r[0] !== 1'b1) fail("hard fault not detected (scrub-on-read)");
        apb_rd(R_HFINFO, r);  expect32("HF_INFO (a)", r, {8'd0, 8'd13, 16'h002A});
        apb_wr(R_STUCK, 32'd0);
        c_sor = 0; set_ctrl;
        apb_wr(R_STATUS, 32'h1);
        apb_rd(R_STATUS, r);
        if (r[0] !== 1'b0) fail("hard fault W1C did not clear");
        // (b) stuck bit found by the background scrubber
        model[8'h91] = 32'h0F0F_A5A5;
        do_write(8'h91, model[8'h91]);
        cw = ref_encode(model[8'h91]);
        apb_wr(R_STUCK, {8'd0, 8'h91, 8'd30, 6'd0, ~cw[30], 1'b1});
        apb_rd(R_SPASS, r2);
        c_scrub = 1; set_ctrl;
        wait_pass(r2 + 3);                     // >= 2 visits of every address
        c_scrub = 0; set_ctrl;
        repeat (10) @(negedge clk);
        apb_rd(R_STATUS, r);
        if (r[0] !== 1'b1) fail("hard fault not detected (scrubber)");
        apb_rd(R_HFINFO, r);  expect32("HF_INFO (b)", r, {8'd0, 8'd30, 16'h0091});
        apb_wr(R_STUCK, 32'd0);
        apb_wr(R_STATUS, 32'h1);
        do_read(8'h91);  check(8'h91, 1'b0, 1'b0, -1);   // fault released
        report("T8  stuck-at cell -> hard fault");

        // ================================================================ T9
        apb_wr(R_LCTRL, 32'h2);                // flush
        apb_rd(R_STATUS, r);
        if (r[3] !== 1'b1 || r[1] !== 1'b0 || r[11:8] !== 4'd0) fail("log not empty after flush");
        fi_set(1'b1, 1'b0, 2'b01, 8'd5, 8'd0);  do_read(10);
        fi_set(1'b1, 1'b0, 2'b10, 8'd3, 8'd9);  do_read(11);
        fi_set(1'b1, 1'b0, 2'b01, 8'd0, 8'd0);  do_read(12);
        fi_set(1'b0, 1'b0, 2'b00, 8'd0, 8'd0);
        apb_rd(R_STATUS, r);
        if (r[11:8] !== 4'd3 || r[3] !== 1'b0) fail("log count is not 3");
        apb_rd(R_LINFO, r);  expect32("LOG[0] info", r, 32'h8000_0505);
        apb_rd(R_LADDR, r);  expect32("LOG[0] addr", r, 32'd10);
        apb_wr(R_LCTRL, 32'h1);
        apb_rd(R_LINFO, r);  expect32("LOG[1] info", r, 32'h8001_0AFF);
        apb_rd(R_LADDR, r);  expect32("LOG[1] addr", r, 32'd11);
        apb_wr(R_LCTRL, 32'h1);
        apb_rd(R_LINFO, r);  expect32("LOG[2] info", r, 32'h8000_0000);
        apb_rd(R_LADDR, r);  expect32("LOG[2] addr", r, 32'd12);
        apb_wr(R_LCTRL, 32'h1);
        apb_rd(R_STATUS, r);
        if (r[3] !== 1'b1) fail("log not empty after 3 pops");
        // overflow: 10 errors into a depth-8 log
        for (i = 0; i < 10; i = i + 1) begin
            fi_set(1'b1, 1'b0, 2'b01, i + 1, 8'd0);
            do_read(20 + i);
        end
        fi_set(1'b0, 1'b0, 2'b00, 8'd0, 8'd0);
        apb_rd(R_STATUS, r);
        if (r[4] !== 1'b1 || r[1] !== 1'b1 || r[11:8] !== 4'd8) fail("log full/overflow not set");
        for (i = 0; i < 8; i = i + 1) begin
            apb_rd(R_LINFO, r);
            expect32("LOG overflow entry info", r, {8'h80, 8'h00, 2'b00, i[5:0] + 6'd1, i[7:0] + 8'd1});
            apb_rd(R_LADDR, r);
            expect32("LOG overflow entry addr", r, 20 + i);
            apb_wr(R_LCTRL, 32'h1);
        end
        apb_rd(R_STATUS, r);
        if (r[3] !== 1'b1 || r[1] !== 1'b1) fail("log should be empty with overflow still set");
        apb_wr(R_STATUS, 32'h2);
        apb_rd(R_STATUS, r);
        if (r[1] !== 1'b0) fail("overflow W1C did not clear");
        // entry produced by the scrubber (SRC = 1)
        store_fault1(8'h50, 8'd21);
        cnt_clear;
        apb_wr(R_IVL, 32'd0);
        c_scrub = 1; set_ctrl;
        wait_pass(2);                          // >= 1 full pass
        c_scrub = 0; set_ctrl;
        repeat (10) @(negedge clk);
        apb_rd(R_LINFO, r);  expect32("LOG scrub entry info", r, 32'h8002_1515);
        apb_rd(R_LADDR, r);  expect32("LOG scrub entry addr", r, 32'h50);
        apb_wr(R_LCTRL, 32'h2);
        report("T9  error log contents and overflow");

        // ================================================================ T10
        apb_wr(R_IRQEN, 32'h0);
        apb_wr(R_IRQST, 32'hF);
        apb_rd(R_IRQST, r);  expect32("IRQ_STATUS cleared", r, 32'd0);
        // SBE
        fi_set(1'b1, 1'b0, 2'b01, 8'd7, 8'd0);  do_read(30);
        fi_set(1'b0, 1'b0, 2'b00, 8'd0, 8'd0);
        apb_rd(R_IRQST, r);  expect32("IRQ_STATUS sbe", r, 32'h1);
        if (irq !== 1'b0) fail("irq without enable (sbe)");
        apb_wr(R_IRQEN, 32'hE);
        if (irq !== 1'b0) fail("irq with other sources enabled (sbe)");
        apb_wr(R_IRQEN, 32'h1);
        if (irq !== 1'b1) fail("irq not raised (sbe)");
        apb_wr(R_IRQST, 32'h1);
        apb_rd(R_IRQST, r);  expect32("IRQ_STATUS after W1C sbe", r, 32'h0);
        if (irq !== 1'b0) fail("irq not cleared (sbe)");
        // DBE
        fi_set(1'b1, 1'b0, 2'b10, 8'd1, 8'd2);  do_read(31);
        fi_set(1'b0, 1'b0, 2'b00, 8'd0, 8'd0);
        apb_rd(R_IRQST, r);  expect32("IRQ_STATUS dbe", r, 32'h2);
        if (irq !== 1'b0) fail("irq with only sbe enabled (dbe)");
        apb_wr(R_IRQEN, 32'h2);
        if (irq !== 1'b1) fail("irq not raised (dbe)");
        apb_wr(R_IRQST, 32'h1);              // wrong bit: must not clear
        apb_rd(R_IRQST, r);  expect32("IRQ_STATUS W1C other bit", r, 32'h2);
        apb_wr(R_IRQST, 32'h2);
        if (irq !== 1'b0) fail("irq not cleared (dbe)");
        // SBE count threshold
        cnt_clear;
        apb_wr(R_THRESH, 32'd3);
        apb_wr(R_IRQEN, 32'h4);
        fi_set(1'b1, 1'b0, 2'b01, 8'd9, 8'd0);
        do_read(32);  do_read(33);
        apb_rd(R_IRQST, r);
        if (r[2] !== 1'b0 || irq !== 1'b0) fail("threshold irq too early");
        do_read(34);
        apb_rd(R_IRQST, r);
        if (r[2] !== 1'b1) fail("threshold status not set");
        if (irq !== 1'b1) fail("threshold irq not raised");
        apb_wr(R_IRQST, 32'h4);
        do_read(35);                         // count 4: no new threshold event
        fi_set(1'b0, 1'b0, 2'b00, 8'd0, 8'd0);
        apb_rd(R_IRQST, r);
        if (r[2] !== 1'b0 || irq !== 1'b0) fail("threshold re-triggered");
        apb_rd(R_SBECNT, r);  expect32("SBE_CNT threshold", r, 32'd4);
        apb_wr(R_THRESH, 32'd0);
        // hard fault
        apb_wr(R_IRQST, 32'hF);
        apb_wr(R_IRQEN, 32'h8);
        cw = ref_encode(model[40]);
        apb_wr(R_STUCK, {8'd0, 8'd40, 8'd2, 6'd0, ~cw[2], 1'b1});
        c_sor = 1; set_ctrl;
        do_read(40);
        if (irq !== 1'b0) fail("hard-fault irq too early");
        do_read(40);
        apb_rd(R_IRQST, r);
        if (r[3] !== 1'b1) fail("hard-fault status not set");
        if (irq !== 1'b1) fail("hard-fault irq not raised");
        apb_wr(R_STUCK, 32'd0);
        c_sor = 0; set_ctrl;
        apb_wr(R_IRQST, 32'hF);
        apb_wr(R_STATUS, 32'h1);
        if (irq !== 1'b0) fail("hard-fault irq not cleared");
        apb_wr(R_IRQEN, 32'h0);
        apb_wr(R_LCTRL, 32'h2);
        report("T10 interrupts: status, enable, W1C");

        // ================================================================ T11
        cnt_clear;
        c_fi = 1; c_pers = 0; c_mode = 2'b11; set_ctrl;
        for (n = 0; n < 5000; n = n + 1) begin
            a = $random & (DEPTH - 1);
            do_read(a);
            if (popcount(dbg_inj_mask) == 1)
                check(a, 1'b1, 1'b0, lowest_bit(dbg_inj_mask));
            else if (popcount(dbg_inj_mask) == 2)
                check(a, 1'b0, 1'b1, -1);
            else
                fail("random mask is not 1 or 2 bits");
        end
        fi_set(1'b0, 1'b0, 2'b00, 8'd0, 8'd0);
        report("T11 random fault campaign, 5000 reads");

        // ================================================================ T12
        apb_rd(R_SBECNT, r);  expect32("SBE_CNT", r, exp_sbe);
        apb_rd(R_DBECNT, r);  expect32("DBE_CNT", r, exp_dbe);
        if (exp_sbe == 0 || exp_dbe == 0) fail("campaign produced no single or no double faults");
        $display("  info: campaign corrected %0d, detected-uncorrectable %0d", exp_sbe, exp_dbe);
        cnt_clear;
        apb_rd(R_SBECNT, r);  expect32("SBE_CNT after clear", r, 32'd0);
        apb_rd(R_DBECNT, r);  expect32("DBE_CNT after clear", r, 32'd0);
        apb_rd(R_SPASS, r);   expect32("SCRUB_PASS after clear", r, 32'd0);
        apb_rd(R_SCORR, r);   expect32("SCRUB_CORR after clear", r, 32'd0);
        report("T12 error counters + clear");

        $display("------------------------------------------------------------");
        $display("checks: %0d", checks);
        if (errors == 0) $display("ALL TESTS PASSED");
        else             $display("TEST FAILED with %0d error(s)", errors);
        $finish;
    end
endmodule
