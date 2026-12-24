# Polyphase channeliser front end: notes

These notes cover `premix.py`, `pfb.py` and their tests. The aim is to replace 40 per-channel `Ddc`s with one
pre-mixer and two polyphase filter banks, each followed by an FFT (`fft.py`, see `FFT_NOTES.md`). The notes were
written before the blocks were integrated; a complete design built as described under "Integration" has since
closed timing in Vivado on an xc7k325t and run on hardware. Where integration answered a question, the text says so.

## Frequency plan

With the LO at 2429 MHz and 60 MS/s complex sampling, shifting the window down by 1 MHz puts every 802.15.4
channel from 11 to 21 and every BLE channel inside the window on a bin centre:

| bank | m | bin spacing | D = m/2 | rate per bin | channels after the -1 MHz pre-mix | bin of channel | unused bin |
|---|---|---|---|---|---|---|---|
| 802.15.4 | 12 | 5 MHz | 6 | 10 MS/s | ch 11..21 at 5(ch-11) - 25 MHz | (ch-16) mod 12 | 6 (±30 MHz) |
| BLE | 30 | 2 MHz | 15 | 4 MS/s | RF channel n (2402+2n) at 2n - 28 MHz | (n-14) mod 30 | 15 (±30 MHz) |

`bin_for_offset(offset_from_LO_MHz, m)` in `pfb.py` does the lookup.

A note on signs: the pre-mixer can be described as "step 59 of the same 60-entry oscillator". `Ddc`'s mixer is
the conjugate product (i + jq)(c - js), so in its terms step 59 would shift the spectrum up by 1 MHz. The plan's
numbers need a shift down, so `Premix(shift_mhz=-1)` uses table step 1 with the conjugate product, which is the
same thing as step 59 of a non-conjugated oscillator. The test checks that a tone at +3 MHz comes out at +2 MHz.

The AD9361's DC spur at the LO ends up at -1 MHz after the pre-mix: inside 802.15.4 bin 0 (channel 16) 1 MHz
from its centre, and between BLE bins 0 and 29 (2430 and 2428 MHz). Relative to the channels, that is the same
place it sits with one `Ddc` per channel.

## Pre-mixer (`premix.py`)

What it computes is specified in [`spec/Premix.md`](../spec/Premix.md), and the gateware is formally proved against
that. In the gateware it is stages 0-2 of `Ddc`, unchanged: 4 multipliers, output sample n three clocks after
input sample n, the strobe pattern kept. `premix_model` is the same arithmetic in numpy.

## Polyphase filter bank (`pfb.py`)

### What a frame is

Prototype h has length L = T·m. Every D = m/2 input samples (on samples 0, D, 2D, ... counted from reset), the
bank computes all m branch outputs

    v_r[f] = sum_{p=0}^{T-1} h[p·m + r] · x[f·D - r - p·m]        r = 0 .. m-1

(samples before reset count as zero) and sends them out as one frame of m samples, one per clock, with `sof` on
slot 0:

    slot j of frame f  =  v_{(s_f - j) mod m},     s_f = 0 for even f, m/2 for odd f.

### Rotation convention (done inside, nothing left for the FFT)

With that slot order, a forward m-point DFT of frame f (numpy's `fft`, `X[k] = sum_j x[j] e^{-2πi jk/m}`) gives
exactly

    X_k[f] = y_k[f] = sum_n h[f·D - n] · x[n] · e^{-2πi k n / m}

which is bin k's centre (k·fs/m, read modulo fs, so k >= m/2 is negative) mixed to 0 Hz, filtered by h, and
sampled at n = f·D. The phase is referenced to the absolute input sample count. Why:

- Sum over branches of v_r · e^{+2πi k r/m} = e^{+2πi k f D/m} · y_k[f]. Sending the branches out in reverse
  order (slot j carries branch -j) turns the e^{+} kernel into the forward DFT the FFT computes. With branch r in
  slot r instead, bin k would hold -k·fs/m.
- D = m/2, so e^{2πi k f D/m} = (-1)^{k f}: odd bins flip sign on odd frames. This is the usual 2x-oversampling
  phase rotation. It is removed by circularly shifting odd frames by m/2 slots, since a shift of m/2 multiplies
  DFT bin k by (-1)^k. The shift is just a different starting value for the branch counter (0 or m/2), so it
  costs nothing.

The tests check this directly. A tone at a bin centre gives a constant output, and a tone δ MHz off the centre
gives `amp · gain · e^{iφ} · H(δ) · e^{2πi δ f D/fs}` in every frame. That is the absolute phase and the
per-frame progression, not only the magnitude.

### Datapath, per bank (all one clock domain)

- **Delay line**: T copies of a 32-bit-wide RAM (I and Q at 16 bits). Each copy has one write port (every input
  strobe) and one read port (one read per clock). Depth is the next power of two above T·m + D: 128 for
  802.15.4, 512 for BLE. Copy p is read at `base - r - p·m`. All copies hold the same data. The copies are
  there to give T reads per clock; the alternative is a chain of short delay lines (see below).
- **Coefficients**: T small ROMs of m 18-bit entries, indexed by branch, read in LUTs and registered twice.
- **Pipeline**: the frame trigger is registered, then the branch counter, then `base - r` registered, then the
  RAM address with a constant subtracted for each tap. The RAM data is registered again (BRAM output register or
  DSP A register), along with the coefficient (B register). Then multiply (M register), the product registered
  again (P register), and a pairwise adder tree with a register after every level: 3 levels for T=8, 4 for T=10.
  The last stage rounds (add half, shift) and registers.
- **Latency**: `Pfb.latency` = 8 + tree levels clocks from the strobe of input sample f·D to `sof` of frame f:
  11 for 802.15.4, 12 for BLE. The test checks this for every frame.
- **Framing**: the frame engine restarts on every D-th input strobe. With a strobe exactly every two clocks,
  frames are exactly m clocks apart and the output is one sample per clock with no gaps, sof every m. Frames
  follow the input sample count, not a free-running counter. If strobes came irregularly (they cannot from the
  AD9361 interface at 60 MS/s), a frame would be cut short or followed by a gap, but the next one would still
  start on the right sample.

### Widths and the FFT

- Input: 16-bit (the pre-mixer output).
- Coefficients: 18-bit signed, 17 fraction bits, DSP48E1 B port. Data goes on the 25-bit A port.
- Products are 34 bits; the tree is 34 + ceil(log2 T) bits.
- Output: `out_width` = **16**, round half up, `shift = coef_frac + in_width - out_width = 17`.
- **No saturation logic, by construction.** The prototype is scaled to a DC gain of m/2, so each branch has a DC
  gain of about 1/2. The largest sum of |h| over any branch is 0.694 (802.15.4) and 0.795 (BLE). A full-scale
  16-bit input can therefore never exceed ±26 100 at a branch output. The constructor checks this bound and
  refuses taps that break it.
- **FFT width parameter: 16** (`Fft(12, 16)`, `Fft(30, 16)`), for three reasons. It is the stream
  width of the other blocks (`Ddc`, the receivers). The input carries 12-bit ADC data, already scaled up by 8 in the
  pre-mixer, so another bit at the bottom would add nothing. And the FFT's own growth leaves it at 20 and 21
  bits, which still fit a DSP48E1's 25-bit port inside the FFT. The FFT output cannot overflow its width,
  because |bin| <= m · max|branch|.
- Gain to the FFT output for a tone at a bin centre, in units of the 12-bit input: 7.996 · m/2 = **47.98**
  (802.15.4) and **119.9** (BLE). For the record, `Ddc`'s gains are 10.12 and 6.18. To give the receivers
  roughly the levels they see behind a `Ddc`, take `fft >> 2` for 802.15.4 (gain 12.0, +1.5 dB on the `Ddc`) and
  `fft >> 4` for BLE (gain 7.5, +1.7 dB). Saturate to 16 bits: a pathological full-band input could exceed that range, but a
  full-scale in-band tone does not.
  **Correction (found during integration):** the Ddc's 802.15.4 gain is 5.06 measured, not
  10.12 (its CIC keeps 1296/2048), so use `fft >> 3` for 802.15.4 (gain 6.0, +1.6 dB); `>> 2` ran 7.6 dB hot.

### Prototype filters (`design_prototype`)

These are `scipy.signal.remez` equiripple designs at 60 MS/s. The band edges are the same as `Ddc`'s channel
filters, so the receivers see a similar channel shape. Weight 30 is on the stopband. The taps are scaled to a
sum of m/2 and rounded to 18 bits.

| | 802.15.4 | BLE |
|---|---|---|
| m, T, L | 12, 8, 96 | 30, 10, 300 |
| passband (flat) | 0 - 1.1 MHz, ripple 0.05 dB | 0 - 0.55 MHz, ripple 0.04 dB |
| -3 dB / -6 dB | 1.79 / 2.04 MHz | 0.80 / 0.88 MHz |
| stopband from | 3.4 MHz | 1.35 MHz |
| stopband, quantised taps | -79.3 dB | -82.4 dB |
| at the neighbouring bin centre | -88 dB (5 MHz) | -113 dB (2 MHz) |
| at the half-bin point | -15.5 dB (2.5 MHz) | -12.6 dB (1 MHz) |
| largest tap | 53 606 (17 bits incl. sign) | 58 277 |

The bank is 2x oversampled, so neighbouring bins overlap at the half-bin point and each output rate (10 and
4 MS/s) is twice the bin spacing. Everything from the stopband edge out to fs - stopband edge is at least 79 dB
down before it can alias into the passband. `test_model_rejection_sweep` checks this for tones across the whole
window. Other sizes were tried (T = 6 .. 16): 802.15.4 T=6 reaches about 63 dB, T=10 about 94 dB. BLE T=8
reaches 70 dB, T=12 96 dB. The chosen T is the smallest in the 8-16 range that clears 75 dB, which is well beyond
what a 12-bit ADC delivers.

## Resource estimate

From yosys 0.72 `synth_xilinx -family xc7` (`python -m amaranth_dsp.synth_pfb OUTDIR`). This is not Vivado, so
treat LUT counts as ±30%. DSP and BRAM counts should hold.

| block | DSP48E1 | RAMB18E1 | LUT | FF | CARRY4 |
|---|---|---|---|---|---|
| Premix (shared) | 4 | 0 | 72 (+7 MUXF7) | 57 | 8 |
| Pfb m=12 (802.15.4) | 16 | 8 | ~600 | 526 | 153 |
| Pfb m=30 (BLE) | 20 | 10 | ~755 | 804 | 201 |
| **front end total, before FFTs** | **40** | **18** | **~1 430** | **~1 390** | 362 |
| for comparison: one `Ddc` (zigbee / ble) | 6 / 6 | 0 (12 RAM32M) | ~790 / ~900 | 969 / 1 082 | 176 / 193 |
| 40 Ddcs (one per channel) | 240 | 0 (480 RAM32M) | ~35 000 | ~42 000 | ~7 500 |

Generic `synth -run begin:fine` agrees on the arithmetic: 16 and 20 `$macc` cells and 8 and 10 `$mem` cells,
each 128x32 or 512x32. The FFTs come on top of this. The delay lines could shrink to T short RAMs of depth
m + D, chained so that each one feeds the next with a delay of m samples, all in LUTRAM. Not done: 18 of the
XC7K325T's 890 BRAM18s is not worth the extra control logic.

### Timing (reasoned before any Vivado run)

Every path between registers is one of these:

- a 37-38 bit add (one adder-tree level or the final round), about 10 CARRY4 and one LUT;
- a 9-bit subtract driving the RAM address, with a fan-out of T BRAMs;
- a 5-bit LUT ROM read;
- a DSP48E1 with A/B, M and P registers all in use.

Yosys absorbed the multiplier-side registers into the DSPs: the FF count is the adder tree plus control. Each of
these should sit well under 4 ns on a Kintex-7 -2, against 8.33 ns at 120 MHz. Most of the slack goes to
routing. This was a judgement, not a report; the complete design later closed at 120 MHz in Vivado with
positive slack. The paths worth watching are the write-data fan-out (32 bits to T RAMs) and the read-address
fan-out. If either shows up, register one copy per RAM.

## Tests (`test_premix.py`, `test_pfb.py`)

All of amaranth-dsp's tests run in about 30 s: `python -m pytest -q` in the package directory.

- `test_premix_bit_exact_and_shift`: simulation against the model for random input and full-scale corners, for
  two shifts. A tone moves by the right amount at the right gain.
- `test_design_numbers[zigbee|ble]`: after 18-bit quantisation the passband is within 0.1 dB, the stopband is
  below -75 dB, and the branch bound guarantees no overflow.
- `test_pfb_bit_exact_and_framing[zigbee|ble]`: 3000 random full-scale 16-bit samples (6000 clocks; 500 and 200
  frames). The hardware frames equal `pfb_model` exactly. The output strobe has no gaps from first to last
  sample, every frame is whole, sof falls exactly on every m-th strobe, and the latency is constant and as
  documented.
- `test_every_channel_lands_in_its_bin[zigbee|ble]`: Premix + Pfb in simulation, driven by one tone near every
  real channel centre at once, each with a different offset from its centre (up to ±0.3 / ±0.15 MHz),
  amplitude and phase. The hardware frames equal the model's. After a numpy FFT, every channel's bin matches the
  predicted complex sequence (amplitude, absolute phase, phase step per frame) to within the 12-bit input's own
  rounding noise: under 0.15 input units rms on tones of 40-145 units. The unused bin holds only that noise.
- `test_neighbour_rejected[zigbee|ble]`: a single strong tone in simulation. Its bin has the right level to
  0.05 dB, and every other bin is more than 75 dB below it.
- `test_model_rejection_sweep[zigbee|ble]`: the model, tones swept across the whole window outside the
  stopband edges, at least 75 dB below the bin-centre response everywhere.

The receivers' own tests are not run through this front end in this package; in the complete design they were
(see "Integration").

## Limitations and open questions

- **The FFT's sign convention.** The bank assumes `fft.py` computes the forward DFT (e^{-2πi jk/m}) with bins in
  natural order, as numpy does. If it computed the inverse kernel, bin k would hold -k·fs/m; the fix would be to
  emit branches in slot order r (change `s - j` to `j - s` in the branch counter and the model), or to read bin
  (m-k) mod m. Settled during integration: a one-tone test through Premix, Pfb and Fft put every channel in the
  bin `bin_for_offset` predicts, so the conventions agree.
- **Strobe regularity.** The design assumes the 60 MS/s strobe comes exactly every second clock, as a registered
  strobe from a converter interface gives. If a board wrapper ever inserts a gap,
  the frame in progress is cut short (the next trigger restarts the engine), and one sample of each bin is
  garbled. The FFT has to accept that a frame can be followed by a gap.
- **The receivers' response to the new channel shape.** The passband and stopband edges match `Ddc`, but the
  transition is sharper and there is no CIC droop. The receivers were tuned on `Ddc`'s output. In the complete
  design their tests passed through Premix + Pfb + FFT, and a replay of recorded air decoded the same frames
  through both front ends; on hardware, side-by-side runs under heavy Wi-Fi interference were within a few per
  cent of the `Ddc` front end overall, with some runs lower on the channels inside the interferer's band and
  others higher. The cause of the run-to-run differences was not found.
- **Level.** The integer gains above are exact, but "+1.5 dB on the `Ddc`" assumes the receivers really were tuned
  at the `Ddc`'s levels, not just tolerant of them.

## Integration

1. One `Premix` on the registered input. Both `Pfb`s take its output. Each Pfb feeds its own `Fft(m, 16)`.
2. Demultiplex each FFT output with a bin counter that resets on `sof_out`:
   `rx.stb_in = fft.stb_out & (bin == k)`, with i/q shared from the FFT's registered output scaled as above
   (`>> 3` for 802.15.4, `>> 4` for BLE) and saturated to 16 bits. Receivers that latch i/q only on `stb_in` can
   share the bus. 802.15.4 strobes are then exactly 12 clocks apart (`ZigbeeRx` from amaranth-ieee802154 needs
   >= 4) and BLE strobes exactly 30 apart. The spacing is exact because the output never has gaps, but only while
   the input strobe is regular.
3. Map channels to bins with `bin_for_offset(off, m)` from the channel offsets (from the LO, in MHz).
   802.15.4 bin 6 and BLE bin 15 are unused.

Steps 2 and 3 are `amaranth_dsp.channelbank`: `ChannelBank(kind)` is one Pfb + Fft + this demultiplexer, with the
shifts above as defaults, and `bins_for` is step 3 with a check that no two channels share a bin.

In one complete design (Yosys estimates, xc7k325t, 11 802.15.4 and 29 BLE receivers): 67 DSP / 77 RAMB18 /
~42,600 LUT with this front end against 255 / 59 / ~73,800 with one `Ddc` per channel.
