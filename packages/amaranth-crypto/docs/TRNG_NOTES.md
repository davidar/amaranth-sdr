# RingOscTrng: design, health-test parameters, and a measurement

## 1. Design

```
N rings (3, 5, ..., 2N+1 stages) -> 2-flop sync each -> XOR -> raw bit every 2^dec clocks
                                                          |-> raw words (32 bits)
                                                          |-> von Neumann -> vn_bit / vn_stb
                                                          |-> RCT + APT health tests (sticky)
                                                          '-> ones in each 65536 raw bits (bias meter)
```

* **Rings.** Ring g has L = 3 + 2g stages: a NAND with the enable, then L - 1 inverters (8 rings: 80 LUTs on
  Xilinx). The odd lengths give N different natural frequencies, so no two rings start out locked. `xilinx_ring`
  builds them from LUT2 / LUT1 primitives with DONT_TOUCH on every cell and net and ALLOW_COMBINATORIAL_LOOPS on the
  nets, which Vivado's LUTLP-1 DRC needs. Vivado may add a LUT1 buffer on the last net of each ring (seen in one
  build); it keeps the inversion count odd, so the ring still oscillates, one LUT delay slower.
* **Sampling.** Each ring goes through a two-flop synchroniser (ASYNC_REG) on the `sync` clock; the samples are
  XORed into one raw bit per clock, and `dec` keeps one bit per 2^dec clocks, so jitter accumulates longer per bit.
* **Restart.** With `en` low each NAND holds its output high, so every ring parks in one fixed state. The enable goes
  through the same two flops as the samples, the first sample instant is a full decimation period after the enable,
  and `settle` instants are dropped before the first kept bit. After a restart the raw bits begin from the same
  state every time and only jitter separates one restart from another: the SP 800-90B 3.1.4 restart test measures
  how fast that happens (section 3: about 1.75 us when sampling every clock at 120 MHz).
* **Von Neumann.** Pairs of raw bits map (0,1) to 0 and (1,0) to 1; equal pairs are dropped (about one bit per four
  raw bits). It removes bias, not correlation, so it is not a conditioner in the 800-90B sense: feed a DRBG.
* **Health tests.** SP 800-90B 4.4 on the raw bits, sticky until `clear` (section 2).
* **Bias meter.** Ones in the last completed block of 65536 raw bits.
* **Frequency counter.** One ring at a time (`fsel`, `fen`) clocks a five-stage ripple divider (/32, so a 700 MHz
  ring gives 22 MHz); the divider's top bit is synchronised and its rising edges counted over 2^(10 + fwin) clocks.
  The divider has no defined clock on purpose (its rate is what it measures): Vivado's check_timing lists its flops
  as no_clock, and the crossing into `sync` needs a false path, for example
  `set_false_path -to [get_cells -hier -filter {NAME =~ */f1_reg}]` (adjust to the instance path).
* **Simulation.** `model_ring()` makes each ring a clocked toggle with a pseudo-random half period of 1 to 13
  clocks. It exercises the data path and whatever bus sits around the block; it has no entropy and runs while
  disabled.

## 2. Health-test parameters

Both tests assume a minimum entropy per raw bit, H, and a false-alarm probability per test, alpha. The defaults use
H = 0.5 and alpha = 2^-30 (800-90B recommends 2^-20 to 2^-40).

* **Repetition count, 4.4.1.** C = 1 + ceil(-log2(alpha) / H) = 1 + ceil(30 / 0.5) = **61**.
* **Adaptive proportion, 4.4.2.** Binary data uses a window of W = 1024 and C = 1 + CRITBINOM(W, 2^-H, 1 - alpha):
  the smallest C with P(B >= C) <= alpha for B ~ Binomial(1024, 0.7071). The exact tail gives P(B >= 809) =
  1.10e-9 > 2^-30 = 9.31e-10 and P(B >= 810) = 6.98e-10, so C = **810**. The window's first bit counts toward B.

`sp80090b.rct_cutoff(h)` and `sp80090b.apt_cutoff(h, window)` give the cutoffs for another H. For alpha 2^-30 and
W = 1024:

| H per raw bit | RCT cutoff | APT cutoff |
|---|---|---|
| 0.5 | 61 | 810 |
| 0.6 | 51 | 766 |
| 0.7 | 44 | 723 |
| 0.8 | 39 | 683 |
| 0.9 | 35 | 645 |
| 1.0 | 31 | 609 |

The measured H (section 3) is about 0.88 per raw bit, so the H = 0.5 defaults are conservative: they catch a total
failure (stuck or locked rings) and leave a wide margin against false alarms.

## 3. A measurement on a Kintex-7

The block (as the equivalent Verilog it was ported from, bit-exact in simulation) ran in a soft-CPU SoC on an
XC7K325T with a 120 MHz `sync` clock, 8 rings, Vivado 2026.1. Firmware streamed raw words and restart bursts to a
host, which ran the `sp80090b` estimators and NIST's SP800-90B_EntropyAssessment (commit 87c104d, 1-bit symbols,
about 9 to 11 M raw bits per file, restart matrices 1000 x 1000).

**Ring frequencies** (frequency counter, window 2^10 clocks): 592, 449, 213, 216, 223, 179, 172 and 134 MHz for the
4- to 18-LUT rings (counting Vivado's buffer), i.e. 181 to 293 ps per LUT stage. Die temperature 45.6-46.4 C.

**Single rings** at dec 0 (one bit per clock, mask one ring at a time): every ring alone fails bias and periodicity;
Markov min-entropy per bit 0.21, 0.94, 0.85, 0.74, 0.48, 0.05, 0.20 and 0.39 for rings 0-7. The XOR of eight does the
work; the per-ring mask is the instrument for watching one ring age or lock.

**The XOR, own estimators** (`sp80090b`):

| setting | raw bits | MCV/Markov H per bit | worst lag r (lags 1-32) | spectrum peak | restart start state | verdict |
|---|---|---|---|---|---|---|
| dec 6, settle 128 | 9.2 M | 0.9983 | -0.0013 (lag 3) | 1.05x | 0 bits | pass |
| dec 8, settle 128 | 7.5 M | 0.9976 | -0.0009 (lag 22) | 1.05x | 0 bits | pass |
| dec 6, settle 0 | 9.2 M | 0.9973 | -0.0019 (lag 1; bound 0.0015) | 1.04x | 0 bits | fails lag 1 only |
| dec 4 | 8.5 M | 0.9984 | -0.0017 (lag 4) | 1.05x | 3 bits | fails |
| dec 0, settle 0 | 2 M | 0.9987 | -0.0078 (lag 18) | 1.22x at 5.07 bits | 209 bits (1.75 us) | fails (expected) |

Sampling every clock (dec 0) shows the rings' beat (spectral lines, correlation to about lag 64 = 500 ns) and a
start state visible for 1.75 us after an enable: the physics of sampling a ring every 8.3 ns, not a logic fault. An
earlier version took its first sample at the enable, so the first sample after every restart was the parked state;
the enable delay and `settle` of section 1 are the fix, and the restart columns at dec 6 / 8 carry no start state.

**NIST SP800-90B_EntropyAssessment:**

| setting | non-IID H_original (bit/bit) | restart: sanity / H_r / H_c | IID track |
|---|---|---|---|
| dec 6, settle 128 | 0.909 (compression estimator) | pass / 0.829 / 0.848 | H 0.9988; chi-square + LRS pass; permutation test fails on numRunsMedian only (lag-1 anticorrelation) |
| dec 8, settle 128 | 0.905 | pass / 0.866 / 0.895 | H 0.9976; all pass (chi-square, LRS, 11 permutation statistics) |
| dec 6, settle 0 | 0.903 | pass / 0.839 / 0.884 | permutation fails on numRunsMedian |
| dec 4 | 0.880 | pass / 0.840 / 0.895 | not run |
| dec 0 | 0.888 | sanity fails (X_max 981 > cutoff 609) | not run (start state, as predicted) |

Reading: the assessed min-entropy of the raw ring bits is about 0.88 to 0.91 bit per bit on the non-IID track (the
binding estimator is compression), 0.83 to 0.90 on the restart matrices. dec 6 and dec 8 pass the restart sanity
check; dec 0 fails it exactly as the start-state measurement predicts. dec 8 earns the IID label; dec 6 misses it on
one statistic, the lag-1 anticorrelation the von Neumann stage removes. With H >= 0.88 per raw bit, a conservative
claim is 0.88 x the raw bits consumed per output. Rates at 120 MHz: dec 6 = 1.875 Mbit/s raw, about 58 kB/s after
von Neumann; dec 8 a quarter of that.

What this does not show: behaviour across temperature and voltage (the runs spanned under a degree), across parts or
placements (the rings and their synchronisers shared a few slices; if rings lock, spreading them with Pblocks is
the first thing to try), or ageing. A product would repeat the assessment on its own build and add a conditioner.

## 4. Tests

`tests/test_trng.py` drives the ring outputs from the testbench (`ring=` takes any builder), so every docstring
claim is checked against a known pattern: the restart timing for four (dec, settle) pairs and two restarts, raw words
and von Neumann pairs across restarts, both health tests against `sp80090b.health_tests` at the exact raw bit, `clear`,
the bias meter, and the frequency counter on a square wave; plus model_ring with the default cutoffs, the Xilinx
netlist (cell counts and attributes) and the ring choice by platform. `tests/test_sp80090b.py` checks the cutoffs
against the binomial and the estimators on sources of known entropy. The port was also co-simulated against the
Verilog it came from (Icarus, 400k clocks of random stimulus, every output at every clock, both with the default
cutoffs and with small ones that make both flags fire): 0 mismatches.
