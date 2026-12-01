# SEC-DED ECC Memory Protection Engine with Fault Injection, v2

![ecc-memory-engine technical overview](docs/figure.jpg)

32-bit data words protected by a (39,32) extended Hamming code (single-error
correction, double-error detection), with a 256-word RAM, a background
scrubber, an error log, stuck-bit (hard-fault) detection, a fault injector and
an AMBA APB3 register interface with one interrupt output.

Plain, synthesizable Verilog-2005. One clock domain (`clk`, also used as APB
`PCLK`), active-low asynchronous reset `rst_n` (also APB `PRESETn`).
Simulated with Icarus Verilog 12. Written for Vivado xsim compatibility too,
but not run in Vivado here.

## Architecture

```
            +------------------- APB3 (PSEL/PENABLE/PWRITE/PADDR/PWDATA) ------------------+
            |                                                                              |
            v                                                                              |
     +-------------+ ctrl  +----------------+                                              |
     | ecc_csr_apb |------>| fault_injector |--- flip mask ---+------------+               |
     |  registers  |       |  single/double |                 |            |               |
     |  IRQ logic  |       |  random (LFSR) |--- stuck mask --|---------+  |               |
     +-------------+       +----------------+                 |         |  |               |
        ^   |  irq                                            v         |  v               |
        |   |            wr_data -> ecc_encoder -> XOR(persistent) -> +-------+            |
        |   |                                                         |  RAM  | 256 x 39   |
        |   |   user rd_en/rd_addr ---+--> read-port mux ------------>| ecc_  |            |
        |   |   scrubber read --------+    (user first)               |memory |            |
        |   |                                                         +-------+            |
        |   |                                                             | (1 clk)        |
        |   |                                  XOR(transient) + stuck-at force             |
        |   |                                                             v                |
        |   |                                                       ecc_decoder  stage 1   |
        |   |                     corrected word write-back <------- sbe/dbe/syndrome/pos  |
        |   |                     (scrubber, or scrub-on-read)            |                |
        |   |                                                             +--> ecc_err_log |
        |   |                                                             +--> ecc_hard_fault
        |   |                                                             +--> ecc_scrubber|
        |   |                                                             v                |
        |   |                                                       stage 2 registers      |
        |   |                                      rd_valid, rd_data, err_single, err_double
        +---+-------------------- status, counters, events ------------------------------+
```

* **Read latency** is 2 clocks from `rd_en` to `rd_valid`, unchanged from v1.
  Cycle 0: RAM read. Cycle 1: decode, write-back of a corrected word.
  Cycle 2: `rd_valid`, `rd_data`, `err_single`, `err_double`, `err_syndrome`, `err_pos`.
* **Same-cycle read and write of one address** returns the old word (read-first RAM), as in v1.
* **Write-back path**, shared by both sources: the corrected codeword is written back
  after a single-bit error found by a background scrubber read (always), or by a user
  read when `CTRL.SOR_EN = 1` (scrub-on-read).
* **Arbitration.** User accesses are never stalled, delayed or dropped, so the user
  port has no ready/busy signal.
  * The scrubber reads only in cycles with no user read (`rd_en = 0`). Otherwise it waits.
  * A write-back happens only in a cycle with no user write, and only if the user did
    not write the same address in the cycle of the read. If a scrubber write-back is
    blocked, the scrubber reads the same address again instead of moving on, so a
    stale corrected word never overwrites newer user data.
  * Under continuous user writes the scrubber waits; the user always has priority.
* **Background scrubber** (`ecc_scrubber.v`). FSM states are IDLE, WAIT, RD and CHK. It
  walks addresses 0..255 and wraps around. Without user traffic it scrubs one address
  every `SCRUB_IVL + 2` clocks. The testbench measured exactly 1280 clocks per pass
  with `SCRUB_IVL = 3`.
* **Error log** (`ecc_err_log.v`). An 8-deep FIFO. Every detected error (user or scrubber
  read) pushes {address, type, source, syndrome, bit}. When the log is full, new
  entries are dropped and the sticky `LOG_OVF` flag is set.
* **Hard-fault detector** (`ecc_hard_fault.v`). It remembers the last write-back
  (address and bit). If the next read of that address shows a single-bit error at the
  same bit, it sets the sticky `HARD_FAULT` flag and stores the address and bit.
  * Any other result on that next read, or a user write to that address, stops the
    tracking.
  * A read issued in the same cycle as the write-back returns the old word. Such
    reads are ignored, so they cannot cause a false hard fault.
  * The tracker holds only one entry.
* **Fault injector** (`fault_injector.v`):
  * Modes: none, single bit (`BIT_A`), double bit (`BIT_A`, `BIT_B`), and random. Random
    mode uses an LFSR to pick 1 or 2 distinct bits.
  * Persistent injection (`FI_PERSIST = 1`) corrupts the word as it is written.
    Transient injection (`FI_PERSIST = 0`) corrupts only the word being read.
  * Only user reads and writes are injected. Scrubber reads and write-backs are not.
  * Stuck-at emulation: while `STUCK_EN = 1`, every read of `STUCK_ADDR` (user or
    scrubber) returns codeword bit `STUCK_BIT` forced to `STUCK_VAL`.

## Files

| File | Type | Purpose |
|------|------|---------|
| `ecc_encoder.v`    | design | 32-bit data to 39-bit codeword (from v1) |
| `ecc_decoder.v`    | design | syndrome, single-bit correction, double-bit detection (from v1) |
| `ecc_memory.v`     | design | simple dual-port synchronous RAM, read-first, 1-clock read (from v1, default depth 256) |
| `fault_injector.v` | design | bit-flip masks (single/double/LFSR random) and stuck-at mask |
| `ecc_scrubber.v`   | design | background scrubber FSM and its counters |
| `ecc_err_log.v`    | design | 8-entry error log FIFO with overflow flag |
| `ecc_hard_fault.v` | design | hard-fault (stuck bit) detector |
| `ecc_csr_apb.v`    | design | APB3 register block and interrupt logic |
| `ecc_engine_top.v` | design | top level (**top module `ecc_engine_top`**) |
| `tb_ecc_engine.v`  | simulation | self-checking testbench (**top module `tb_ecc_engine`**) |
| `run.sh`           | script | compile and run with Icarus, writes `sim_log.txt` |
| `synth.ys`         | script | Yosys generic synthesis check |
| `sim_log.txt`      | result | simulation output |
| `synth_report.txt` | result | Yosys log, including the cell statistics |

## Top-level ports (`ecc_engine_top`, parameters DATA_W=32, PAR_W=6, ADDR_W=8)

| Port | Dir | Width | Description |
|------|-----|-------|-------------|
| `clk`, `rst_n` | in | 1 | clock (also PCLK), async active-low reset (also PRESETn) |
| `wr_en`, `wr_addr`, `wr_data` | in | 1, 8, 32 | user write port |
| `rd_en`, `rd_addr` | in | 1, 8 | user read request |
| `rd_valid`, `rd_data` | out | 1, 32 | read result, 2 clocks after `rd_en` |
| `err_single`, `err_double` | out | 1 | corrected / uncorrectable error, aligned with `rd_valid` |
| `err_syndrome`, `err_pos` | out | 6, 8 | syndrome and corrected bit, aligned with `rd_valid` |
| `dbg_inj_mask` | out | 39 | debug: transient mask applied to this read |
| `PSEL`, `PENABLE`, `PWRITE` | in | 1 | APB3 control |
| `PADDR`, `PWDATA` | in | 8, 32 | APB3 address / write data |
| `PRDATA`, `PREADY`, `PSLVERR` | out | 32, 1, 1 | APB3 read data / ready (always 1) / error |
| `irq` | out | 1 | interrupt, `|(IRQ_STATUS & IRQ_EN)` |

## Register map (APB3, byte offsets, 32-bit, zero wait states)

Accessing an unmapped offset returns `PSLVERR = 1`, and a write to it is ignored.
Writes to read-only registers are ignored without an error.

| Offset | Name | Access | Bits |
|--------|------|--------|------|
| 0x00 | CTRL       | RW  | [0] SCRUB_EN, [1] SOR_EN (scrub-on-read), [2] FI_EN, [3] FI_PERSIST, [5:4] FI_MODE (0 none, 1 single, 2 double, 3 random), [8] CNT_CLR (write 1 to clear all counters, self-clearing, reads 0) |
| 0x04 | FI_BITS    | RW  | [7:0] BIT_A, [15:8] BIT_B |
| 0x08 | SCRUB_IVL  | RW  | [15:0] idle clocks between scrub steps |
| 0x0C | STUCK      | RW  | [0] STUCK_EN, [1] STUCK_VAL, [15:8] STUCK_BIT, [31:16] STUCK_ADDR |
| 0x10 | STATUS     | RO / W1C | [0] HARD_FAULT (W1C), [1] LOG_OVF (W1C), [2] SCRUB_BUSY, [3] LOG_EMPTY, [4] LOG_FULL, [11:8] LOG_COUNT |
| 0x14 | HF_INFO    | RO  | [15:0] hard-fault address, [23:16] hard-fault bit |
| 0x18 | SBE_CNT    | RO  | [15:0] corrected errors on user reads (saturating) |
| 0x1C | DBE_CNT    | RO  | [15:0] uncorrectable errors on user reads (saturating) |
| 0x20 | SBE_THRESH | RW  | [15:0] IRQ bit 2 fires when SBE_CNT reaches this value (0 = off) |
| 0x24 | SCRUB_PASS | RO  | [15:0] completed scrub passes |
| 0x28 | SCRUB_ADDR | RO  | [7:0] current scrub address |
| 0x2C | SCRUB_CORR | RO  | [15:0] words corrected and written back by the scrubber |
| 0x30 | SCRUB_DBE  | RO  | [15:0] uncorrectable words found by the scrubber |
| 0x34 | LOG_INFO   | RO  | oldest log entry: [7:0] BIT (0xFF for a double error), [13:8] SYNDROME, [16] TYPE (1 = double), [17] SRC (1 = scrubber), [31] VALID (0 = log empty, all bits 0) |
| 0x38 | LOG_ADDR   | RO  | oldest log entry: [7:0] address |
| 0x3C | LOG_CTRL   | WO  | [0] POP (drop the oldest entry), [1] FLUSH (empty the log and clear overflow); reads 0 |
| 0x40 | IRQ_EN     | RW  | [0] SBE, [1] DBE, [2] SBE_THRESH, [3] HARD_FAULT |
| 0x44 | IRQ_STATUS | W1C | same bits. Set by the event and cleared by writing 1. A new event in the same cycle wins over the clear. |
| 0x48 | ID         | RO  | 0xECC5_0002 |
| 0x4C | CONFIG     | RO  | [7:0] DATA_W, [15:8] PAR_W, [23:16] ADDR_W |

The interrupt events fire as follows:
* **SBE:** a single-bit error is found by any read, user or scrubber.
* **DBE:** an uncorrectable error is found by any read, user or scrubber.
* **SBE_THRESH:** SBE_CNT increments to the value in `SBE_THRESH`.
* **HARD_FAULT:** a hard fault is detected.

## How to run

### Icarus Verilog
```
./run.sh          # compiles with iverilog -g2005 -Wall, runs vvp, writes sim_log.txt
./run.sh +vcd     # same, and dumps ecc_engine.vcd (about 20 MB)
```
Compilation with `-Wall` gives no warnings, because every file has a `` `timescale ``.

### Xilinx Vivado
* **Design sources:** `ecc_encoder.v`, `ecc_decoder.v`, `ecc_memory.v`, `fault_injector.v`,
  `ecc_scrubber.v`, `ecc_err_log.v`, `ecc_hard_fault.v`, `ecc_csr_apb.v`, `ecc_engine_top.v`.
  The top module is `ecc_engine_top`.
* **Simulation source:** `tb_ecc_engine.v`. The simulation top is `tb_ecc_engine`.
* **Steps:**
  1. Create a project and add the files above with file type Verilog, not SystemVerilog.
  2. Set the top modules.
  3. Run Behavioral Simulation and run until `$finish`. In the Tcl console, type `run all`.
* **Simulation time:** the full test runs for about 347 us of simulated time.
* **VCD dump:** add `-testplusarg vcd` to the xsim options (`xsim.simulate.xsim.more_options`).
* **Hierarchical references:** the testbench reads some internal signals through
  hierarchical references, for checking only. These are `dut.u_mem.mem[]`,
  `dut.scr_addr`, `dut.s_vld_q`, `dut.dec_sbe`, `dut.wb_do` and similar. They are
  plain Verilog and supported by xsim.
* **Not yet tried in Vivado:** this flow has not been run in Vivado here. Vivado is
  expected to infer block RAM for `ecc_memory`, but that is not confirmed.

## Tests (self-checking, results from `sim_log.txt`)

| Test | What is checked | Result |
|------|-----------------|--------|
| T1  | APB read-back of RW registers, reset values, ID/CONFIG, PSLVERR on unmapped read/write, PREADY | PASS |
| T2  | clean write/read of all 256 words; raw RAM equals an independent reference encoder | PASS |
| T3  | transient single-bit fault in each of the 39 codeword bits: data correct, `err_pos` correct | PASS |
| T4  | transient double-bit fault in all 741 bit pairs: always detected, never silently accepted | PASS |
| T5  | persistent single fault repaired by scrub-on-read (raw RAM checked), no false hard fault; persistent double fault and rewrite | PASS |
| T6  | 64 persistent faults; scrubber (interval 3) runs 2 passes; RAM clean, SCRUB_CORR = 64, SCRUB_DBE = 0, pass length = 256 x 5 clocks, all reads clean | PASS |
| T7  | 6000 cycles of random user reads/writes, biased to the scrub address, with scrubber interval 0 and scrub-on-read on: no data mismatch, no lost reads, blocked write-backs and collisions really occur, RAM clean after the run, no false hard fault | PASS |
| T8  | stuck-at cell detected as a hard fault through scrub-on-read and through the background scrubber; HF_INFO address and bit correct; W1C clears it | PASS |
| T9  | error log: 3 known entries (single/double/single), overflow with 10 errors into 8 entries, W1C of overflow, scrubber entry with SRC = 1 | PASS |
| T10 | each IRQ source sets its status bit; `irq` only when that bit is enabled; W1C clears only the written bit; threshold fires once at the programmed count | PASS |
| T11 | 5000 reads with random (LFSR) transient faults, checked against the injected mask popcount (1 bit: corrected at the right position, 2 bits: detected) | PASS |
| T12 | SBE_CNT and DBE_CNT equal the scoreboard counts; CNT_CLR clears all counters | PASS |

The testbench also runs an arbitration monitor the whole time. It checks that:
* the scrubber never uses the RAM read port in a user-read cycle,
* every user write reaches the RAM,
* after a single-bit error the scrubber either writes the word back or reads the same
  address again, and never skips a word,
* SCRUB_CORR counts only write-backs that really reached the RAM.

Final summary line: `ALL TESTS PASSED` (6301 scoreboard checks).

The tests were checked against deliberately broken versions of the design. Each of
these bugs makes at least one test fail:
* removing the collision guard,
* removing the user-write guard,
* removing the scrubber retry,
* removing the stale-read guard of the hard-fault detector,
* letting the scrubber read in a user-read cycle,
* removing W1C,
* letting the log write into a full FIFO.

## Synthesis check (Yosys 0.33, generic `synth -flatten -top ecc_engine_top`)
Run with `yosys -s synth.ys`. The full log is in `synth_report.txt`.
* Results: no latches (checked with `select -assert-none` on latch cells after
  `proc`), and `check -assert` reports 0 problems.
* Total: 25,246 generic cells.
  * 10,603 flip-flops: `$_DFFE_PP_` 10,207, `$_DFFE_PN0P_` 355, `$_DFF_PN0_` 24, `$_DFF_PN1_` 17.
  * 10,536 `$_MUX_`.
  * The rest is simple gates.
* Generic synthesis has no block-RAM library, so the 256 x 39 RAM is built from flip-flops
  (9,984 of them). This dominates the count and is not representative of an FPGA result.
* No timing, area or power figures were measured.

## Limitations
* **Field widths:** `ADDR_W` must be at most 16 and `CODE_W` at most 255. The CSR
  fields `STUCK_ADDR`, `HF_INFO` and `LOG_ADDR` and the 8-bit bit index set these
  limits.
* **One hard-fault entry:** the hard-fault tracker remembers only the most recent
  write-back.
* **Retry log entries:** a scrubber retry after a blocked write-back logs the same error
  again.
* **Scrubber can wait indefinitely:** with continuous user writes it makes no progress.
  This is because the user always has priority.
* **Random fault bits:** random mode uses `% 39` on LFSR bits, so the bit positions are
  not perfectly uniform.

## Author
Varad Bhoir, E&TC, Vishwakarma Institute of Technology, Pune
