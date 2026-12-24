#!/bin/sh
# FlatSlaveFifo32 against the pin-level FX3 slave-FIFO model (bench/fx3_model.v) in the acceptance bench
# (bench/gpif_tb.v), under Icarus Verilog. Three runs in parallel: default FIFO sizes with fifo_clk = gpif_clk, 14/14/5/5
# with a faster stream clock, default sizes with a slower stream clock. All with +strict.
# usage: sh bench/sim-slavefifo.sh [seed]     (needs iverilog/vvp on PATH and python with amaranth; SIM_DIR, PYTHON;
# PIN_REGS=1 builds the block with pin_regs)
set -e
B=$(cd "$(dirname "$0")" && pwd); P=$(cd "$B/.." && pwd)
W=${SIM_DIR:-$(mktemp -d)}; mkdir -p "$W"
SEED=${1:-1}
PY=${PYTHON:-python3}
(cd "$P" && PYTHONPATH="$P/src${PYTHONPATH:+:$PYTHONPATH}" "$PY" -m amaranth_fx3.slavefifo "$W/fx3_slave_fifo32.v" \
   --variant 12,12,5,5 --variant 14,14,5,5 $([ "${PIN_REGS:-0}" = 1 ] && echo --pin-regs))
cd "$W"
build() {  # name DRX DTX   (-g2005: Yosys's time-zero idiom for always @* wants Verilog-2005 initialiser events)
  iverilog -g2005 -o "$1" -s gpif_tb -P gpif_tb.DRX="$2" -P gpif_tb.DTX="$3" fx3_slave_fifo32.v "$B/fx3_model.v" \
    "$B/gpif_tb.v" > "$1.iverilog.log" 2>&1 || { cat "$1.iverilog.log"; exit 1; }
}
build tb12 12 12
build tb14 14 14
vvp -n tb12 +strict +sameclk +seed=$SEED > a.log 2>&1 &
vvp -n tb14 +strict +fhalf=3.7 +seed=$((SEED + 1)) > b.log 2>&1 &
vvp -n tb12 +strict +fhalf=7.1 +seed=$((SEED + 2)) > c.log 2>&1 &
wait
ok=0
for f in a b c; do
  echo "== run $f"; grep -v "^VCD" $f.log | tail -12
  grep -q "gpif_tb: PASS" $f.log && ok=$((ok + 1))
done
[ $ok = 3 ] && echo "sim-slavefifo: PASS" || { echo "sim-slavefifo: FAIL"; exit 1; }
