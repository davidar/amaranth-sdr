#!/bin/sh
# Throughput of FlatSlaveFifo32's data IN thread against fx3_model.v's USB drain model (bench/rate_tb.v), under Icarus.
# usage: sh bench/sim-rate.sh [plusargs...]     env NBUF (FX3 IN DMA buffers, 2), USB_LAT (353), USB_CPW256 (282),
# SIM_DIR, PYTHON. Prints the RATE / STATES / LATENCY lines. Example: NBUF=4 sh bench/sim-rate.sh +T=6 +TP=5000
set -e
B=$(cd "$(dirname "$0")" && pwd); P=$(cd "$B/.." && pwd)
W=${SIM_DIR:-$(mktemp -d)}; mkdir -p "$W"
PY=${PYTHON:-python3}
(cd "$P" && PYTHONPATH="$P/src${PYTHONPATH:+:$PYTHONPATH}" "$PY" -m amaranth_fx3.slavefifo "$W/fx3_slave_fifo32.v" \
   --variant 14,14,5,5)
cd "$W"
iverilog -g2005 -o rate -s rate_tb -P rate_tb.NBUF=${NBUF:-2} -P rate_tb.USB_LAT=${USB_LAT:-353} \
  -P rate_tb.USB_CPW256=${USB_CPW256:-282} fx3_slave_fifo32.v "$B/fx3_model.v" "$B/rate_tb.v" > rate.iverilog.log 2>&1 \
  || { cat rate.iverilog.log; exit 1; }
vvp -n rate "$@" | grep -E "^(RATE|STATES|LATENCY)|ASSERT"
