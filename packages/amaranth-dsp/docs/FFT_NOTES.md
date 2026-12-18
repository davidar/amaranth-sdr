# Streaming FFT (`amaranth_dsp.fft`)

The FFT that follows the polyphase filter banks: `Fft(n, width)` takes one complex sample per strobe
and gives one bin per strobe, in natural order, with constant latency and no scaling. It was built for
n = 12 and n = 30 (the two banks of a 60 MS/s polyphase channeliser), both at 120 MHz with the strobe high on every clock. The design also accepts any
other n that is a product of 2, 3, 4 and 5, and the tests run 8, 20 and a reordered 30 as well.

## Architecture

**Index mapping: prime factor (Good-Thomas) where it applies, twiddles where it does not.** Both sizes factor into coprime parts
(12 = 3 x 4, 30 = 5 x 3 x 2), so the Ruritanian input map `n = (L*n2 + r*n1) mod N` and the
Chinese-remainder output map remove every twiddle multiply between stages. The cost is an input
permutation: a ping-pong RAM of 2N entries and N more clocks of latency. The planner (`plan()`)
picks Good-Thomas at each level where the radix is coprime with the rest. Otherwise it falls back
to a twiddled mixed-radix level followed by a 4-multiplier complex multiply with a small ROM. That
fallback covers sizes such as 8 = 4 x 2 and 16 = 4 x 4, and `pfa=False` forces it for comparison.
Measured with Yosys synth_xilinx (table below), Good-Thomas wins at both sizes on multipliers
(2 against 6 and 10 against 18) and slightly on LUTs. It is also a little more accurate, because
it has fewer rounding points. It is the default.

**Stages.** Each radix is a single-delay-feedforward stage working on sub-blocks of r*L samples:
- an input delay line of (r-1)L registers with taps L apart. During the last L samples of each
  sub-block, the current sample and the r-1 taps feed one fully parallel r-point butterfly;
- a pipelined butterfly (register after every adder level and after every multiply);
- an output delay line of (r-1)L registers. Butterfly output k is written at the position from
  which it leaves k*L clocks after output 0, and output 0 goes straight to the stage's output
  register. Every output slot is filled by exactly one butterfly result, so the stream stays one
  per clock.

This form was chosen over the classic single-delay-feedback form because feedback with a pipelined
butterfly collides with the next frame's data at sub-block boundaries. Feedforward costs twice the
delay storage, which here is 2(N-1) entries per transform in total, mostly SRL16s.

The default radix order is 5s, then 3s, then 4s, then a single 2 if needed: 12 = [3, 4] and
30 = [5, 3, 2]. Radix 5 goes first so its eight multipliers see the narrowest data.

**Butterflies.**
- Radix 2 and radix 4 have no multiplies (the twiddles are +-1 and +-j).
- Radix 3 is `Y1,2 = a0 - s/2 -+ j(sqrt3/2)d` with s = a1 + a2 and d = a1 - a2: two real
  constant multiplies.
- Radix 5 is Winograd's form: eight real constant multiplies, using (c1 + c2)/2 = -1/4 exactly,
  (c1 - c2)/2, sin1, sin1 + sin2 and sin1 - sin2.

Pipeline depths are 1, 3, 2 and 5 levels for radix 2, 3, 4 and 5.

**Reorder.** `_Reorder` is a ping-pong frame buffer. It writes frame f into one bank at
`wperm[position]` while reading frame f-1 from the other bank at `rperm[position]`. The input
permutation and the output map to natural order are both instances. The banks are LUTRAM (RAM32M
or RAM64M); n = 30 rounds each bank up to 32 entries (64 in all).

**Clock enable.** The whole datapath sits under an `EnableInserter` driven by `stb_in`, so every
register, SRL and RAM port advances only on a strobe. A pause anywhere, mid-frame included, just
freezes the pipeline. `stb_out` is `stb_in` delayed one clock, gated by `live`. `sof_out` comes
from the output buffer's frame start.

## Arithmetic, rounding and bit growth

- Constants: F = 16 fraction bits, rounded half up. All fit the DSP48E1 18-bit port (the largest is
  sin1 + sin2 = 1.539, which is 100850).
- Guard bits: the input is shifted left by GUARD = 2 on entry. Rounding to the output LSB (half up)
  and saturating to `width + ceil(log2 n)` bits happen once, just before the output buffer.
- Each radix-3 and radix-5 output is computed as one exact integer at 2^-16 resolution, with the
  exact -s/2 and -t5/4 parts folded in as shifts, and rounded once (add 2^15, arithmetic shift).
  The twiddle multiplier (fallback mode only) rounds the same way.
- Internal widths come from a magnitude bound (inputs anywhere in the square, times r per stage,
  plus rounding). The model asserts every intermediate value fits. For width 16 the widths are
  18, 21, 23 (and 24 for n = 30), so every multiplier is at most 22 x 18 and maps to one DSP48E1.
  Above roughly width 19 the radix-3 multiplies at n = 30 would need two DSPs each.
- Error against a float FFT (random full-range frames): 0.40 LSB rms for n = 12 and 0.85 for n = 30,
  with worst cases of 1.1 and 2.8 LSB. That is the output rounding plus the 2^-17 relative error of
  the constants at large signals. Without guard bits it is 0.68 and 1.23 LSB rms.
- Overflow: only inputs near the corners of the complex square can exceed `width + ceil(log2 n)`,
  because |X| can reach n*sqrt2*2^(w-1). At n = 12 even the worst case fits, since there are no
  45-degree twiddles; the test checks this. At n = 30 a worst-case corner input exceeds the range,
  and both the hardware and the model saturate. Signals inside the unit circle never saturate.

**Bit-exact model.** `fft_golden(frame, width=16)` runs the same butterfly and twiddle functions
on Python ints that the hardware elaborates on Amaranth values; a `reg` hook inserts the pipeline
registers. Bit-exactness between the two is therefore partly by construction. The independent check
that the arithmetic is a DFT is `test_model_matches_numpy` (model against `np.fft.fft`, eight
configurations), together with the tone and impulse tests.

## Interface behaviour

- Ports: `i_in`, `q_in` signed(width); `stb_in`; `sof_in`, which is only looked at while `stb_in`
  is high. Outputs `i_out`, `q_out` signed(width + ceil(log2 n)): 20 bits for n = 12 and 21 for
  n = 30 at width 16. Also `stb_out` and `sof_out`.
- Latency, from the clock where sof_in is taken to the clock where sof_out shows (the same count
  for every sample to its bin):
  **n = 12: 46 clocks** (input reg 1 + input permutation 13 + radix-3 stage 12 + radix-4 stage 6
  + round 1 + output buffer 13); **n = 30: 105 clocks** (1 + 31 + 30 + 8 + 3 + 1 + 31). With stb_in
  gapped these are counts of strobes. `Fft(n).latency` gives the number.
- Reset: control registers (counters, banks, valid and sof pipelines) reset; data registers and RAM
  contents do not. `stb_out` stays low after reset until the first frame that began with a sof_in
  has come out, which is exactly `latency` strobes after that sof_in. From then on `stb_out` is
  high one clock after every strobe.
- sof_in is needed once. Frames then repeat every n strobes on their own, and repeating sof_in on
  every frame is harmless. A sof_in off the n-grid (early, or "late", which is the same thing
  because the internal frame wraps at n) restarts the frame grid there. The short frame and the two
  frames before it come out as garbage, because the ping-pong buffers' readout is cut short: one
  output frame is shorter than n, and sof_out marks the cut. Every frame from that sof_in on is
  exact. `test_misplaced_sof_recovers` covers this.
- There is no back-pressure, no flush and no overflow flag.

## Resources (Yosys 0.72 `synth_xilinx -family xc7`, width 16; Vivado will differ)

| | DSP48E1 | LUT (logic) | LUTRAM | SRL16E | FF | CARRY4 | RAM bits |
|---|---|---|---|---|---|---|---|
| n = 12, Good-Thomas (default) | 2 | 901 | 13 RAM32M | 156 | 1259 | 187 | 2432 |
| n = 12, twiddled | 6 | 973 | 7 RAM32M | 156 | 1266 | 203 | 1280 |
| n = 30, Good-Thomas (default) | 10 | 1560 | 26 RAM64M | 396 | 1746 | 338 | 4992 |
| n = 30, twiddled | 18 | 1752 | 14 RAM64M | 396 | 1805 | 371 | 2688 |

RAM bits are the reorder banks: 2 banks x 2^ceil(log2 n) x 2 x (data bits). The delay lines are
in the SRL and FF columns. Most of the LUT2s and CARRY4s are the wide adders around the constant
multiplies: those sums carry 16 fraction bits until their single rounding.

## Tests (`tests/test_fft.py`, 31 tests, about 11 s)

- The model against numpy (n = 12, 30, 8, 20, 60 and 16, Good-Thomas and twiddled), and checks that
  the index maps are permutations.
- n = 12 and 30 in hardware, each compared bit-exact to the model:
  - 40 random full-range frames back to back, with `stb_out` checked continuous, `sof_out` every n,
    and the sof-to-sof latency equal to `latency` on every frame;
  - 20 frames under random strobe gaps (40% off, plus a 40-clock pause) with junk data and sof on
    the inputs while the strobe is low;
  - an impulse at every position (amplitude and phase in every bin within 2.5 LSB);
  - a tone in every bin (the right bin at n*A within 1e-4, every other bin more than 80 dB down,
    within 4 LSB of the float FFT of the same integer input);
  - the overflow checks (n = 12 cannot overflow; n = 30 saturates identically in hardware and
    model);
  - a misplaced sof.
- The fallback and reordered plans in hardware: 12 twiddled, 8 = 4 x 2 (forced twiddle), 20
  twiddled, and 30 as [2, 3, 5].

## Limitations and open questions

Since these notes were first written, both FFTs, inside a complete channeliser and receiver design, have been
placed and routed by Vivado on an xc7k325t at 120 MHz with positive slack, and run on hardware.

- **Timing.** The design was written without Vivado. Every multiplier has a registered input and a
  registered product, and every adder level is registered, but the widest adders are about 40 bits
  (16 fraction bits plus the data) in fabric after the DSP's M register. That should be around 2 ns on
  a Kintex-7 against an 8.3 ns clock, and closed with positive slack in the one design that used it;
  on another part or clock it is the place to look first.
- **Clock-enable fanout.** `stb_in` drives the CE of about 3000 flip-flops, all the DSPs, SRLs and
  LUTRAM write enables. In the channeliser it was built for the strobe is high on every clock, because both banks
  saturate the clock, so tie `stb_in` to 1 or drive it from a register and let the tools replicate it. Do not
  feed it from a long combinational path.
- **sof alignment.** One misplaced sof spoils three frames silently. The output has no error flag.
- **Shared model code.** The model and the hardware share their butterfly source. The numpy
  comparison is the only independent arithmetic check, so keep it if the butterflies change.
- **Silent saturation.** The output width follows the contract, so n = 30 saturates for
  square-corner inputs. A PFB whose own output can reach the corners at full scale will clip there
  silently. Most likely the PFB's output never gets near that.
