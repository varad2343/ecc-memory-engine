#!/bin/sh
# Compile and run the v2 ECC engine testbench with Icarus Verilog.
#   ./run.sh          run the simulation, log to sim_log.txt
#   ./run.sh +vcd     also dump ecc_engine.vcd
set -e
cd "$(dirname "$0")"
SRC="ecc_encoder.v ecc_decoder.v ecc_memory.v fault_injector.v ecc_scrubber.v \
ecc_err_log.v ecc_hard_fault.v ecc_csr_apb.v ecc_engine_top.v"
OUT="${TMPDIR:-/tmp}/ecc_v2_sim.vvp"
iverilog -g2005 -Wall -o "$OUT" -s tb_ecc_engine tb_ecc_engine.v $SRC
vvp -n "$OUT" "$@" | tee sim_log.txt
