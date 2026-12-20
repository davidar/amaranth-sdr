#!/bin/sh
# Bounded sequential equivalence of two netlists of a core (CmosCore or LvdsCore) with Yosys's SAT engine: a miter of
# GOLD and GATE with shared inputs asserts equal outputs on every cycle, checked from the registers' initial values
# over DEPTH cycles (default 40) for ALL input sequences; prints a counterexample otherwise. Every register steps once
# per cycle whatever its clock and edge. The cores' only long-lived state is 32-bit counters; everything else is a
# pipeline or a small state machine a few cycles deep, so the bound covers every behaviour short of counter
# wrap-around. Plain temporal induction does not converge (unpaired internal state between implementations).
# usage: [DEPTH=n] [WORK=dir] sh tests/equiv.sh GOLD.v GOLD_MODULE GATE.v GATE_MODULE
set -e
G=${1:?usage: equiv.sh GOLD.v GOLD_MODULE GATE.v GATE_MODULE}; GM=${2:?}; T=${3:?}; TM=${4:?}
W=${WORK:-$(mktemp -d)}; mkdir -p "$W"
D=${DEPTH:-40}
cat > "$W/eq.ys" <<EOS
read_verilog -sv $G
rename $GM gold
read_verilog -sv $T
rename $TM gate
proc
opt_clean
async2sync
miter -equiv -flatten -make_assert gold gate miter
hierarchy -top miter
flatten
opt -fast
sat -verify -prove-asserts -dump_vcd $W/cex.vcd -show-inputs -show-outputs -seq $D miter
EOS
if yosys -q -l "$W/yosys.log" -s "$W/eq.ys" > /dev/null 2>&1; then
  echo "equiv: EQUIVALENT over $D cycles from init, all inputs"; exit 0
fi
grep -A40 "failed\|FAIL\|Time Signal" "$W/yosys.log" | grep -v "^\s*$" | head -60
echo "equiv: NOT EQUIVALENT (log $W/yosys.log, trace $W/cex.vcd)"; exit 1
