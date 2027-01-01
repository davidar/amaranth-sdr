# amaranth-dsp

Streaming DSP blocks for [Amaranth HDL](https://amaranth-lang.org/) that split a wideband complex sample stream
(60 MS/s from an AD9361-class transceiver) into narrow channels and measure their power: a per-channel
down-converter, a polyphase channeliser (pre-mixer, 2x oversampled filter bank, prime-factor streaming FFT),
per-bin power and ADC-clip accounting, and a log encoder; on the transmit side an interpolator and a GFSK modulator. Every block has a numpy model that the gateware matches
bit for bit.

| Module | Block | What it does |
|---|---|---|
| `amaranth_dsp.ddc` | `Ddc` | One channel: exact whole-MHz oscillator, order-4 CIC, serial symmetric FIR |
| `amaranth_dsp.tunable_ddc` | `TunableDdc` | One channel tuned at run time: 32-bit NCO (specified in [`spec/Nco.md`](spec/Nco.md), literate Cryptol, against which it is formally proved), order-5 CIC with a run-time ratio, compensating FIR; 16 output rates 7.5 MS/s to 250 kS/s |
| `amaranth_dsp.premix` | `Premix` | Shifts the whole window by a whole number of MHz (the first stages of `Ddc`); specified in [`spec/Premix.md`](spec/Premix.md) (literate Cryptol), against which it is formally proved |
| `amaranth_dsp.interp` | `Interp` | Transmit side: halfband x2 (specified in [`spec/Halfband.md`](spec/Halfband.md), literate Cryptol, against which `Halfband2` is formally proved) then order-4 CIC xR, pulled one DAC sample at a time (`Halfband2`, `CicInterp`) |
| `amaranth_dsp.pfb` | `Pfb` | 2x oversampled polyphase filter bank, m branches, one frame of m samples per m/2 inputs |
| `amaranth_dsp.fft` | `Fft` | Streaming FFT, one sample in and one bin out per clock, n any product of 2, 3, 4 and 5 |
| `amaranth_dsp.channelbank` | `ChannelBank` | One channeliser bank (`Pfb` + `Fft` + scale + demultiplexer): a shared i/q bus and one strobe per bin, ready for one receiver per bin |
| `amaranth_dsp.fold` | `BinState`, `TagDecoder` | Folding: one pipelined datapath serving every bin of a bank in turn, per-bin state in RAM, tagged events back to per-slot strobes |
| `amaranth_dsp.foldsim` | | Verification harness for a folded block: N one-channel references and the fold on one bank bus, event streams compared per bin |
| `amaranth_dsp.slotcount` | `SlotCounters` | Per-slot event counters (acquisitions, good frames, ...) for a bank of receivers: one LUT RAM word per slot, events as per-slot pulses or tags, counts read from a round-robin write-back stream |
| `amaranth_dsp.bandpower` | `BankPower`, `BandMon` | Per-bin power accumulators and an ADC rail counter, reported as tagged 32-bit words |
| `amaranth_dsp.logenc` | `log_encode` | 8-bit log code, 8 codes per octave of power (Amaranth and numpy versions); defined in [`spec/LogEncode.md`](spec/LogEncode.md) (literate Cryptol), against which it is formally proved |
| `amaranth_dsp.nco` | `NcoMix` | Complex multiply by a 32-bit-phase NCO (TunableDdc's quarter-wave table), mixer or derotator, loadable start phase |
| `amaranth_dsp.decimfir` | `DecimFir` | Decimating symmetric FIR for a complex stream, products spread over the strobe period on a few multipliers (e.g. a 67-tap third-band filter, 60 to 20 MS/s) |
| `amaranth_dsp.cordic` | `Cordic` | Pipelined CORDIC, vectoring or rotation chosen per sample, 32-bit phase, optional tag |
| `amaranth_dsp.viterbi` | `Viterbi` | Soft-decision K = 7 (133, 171) Viterbi decoder, sliding-window traceback, 8 butterflies per clock |
| `amaranth_dsp.gfsk` | `GfskMod`, `RawFramer` | 2-FSK / GFSK modulator: bits in, constant-envelope complex baseband out; run-time symbol rate and deviation. `RawFramer`: bytes to its symbols with nothing added but a carrier lead |
| `amaranth_dsp.splice` | `Combiner`, `RailGuard`, `SplicePre`, `FrameMeta` | Two receive chains at different gains joined into one stream (a composite ADC): wherever the high-gain chain is near the rails, the low-gain chain times a tracked complex ratio takes over, per channel-bank bin or on the raw samples. Bit-exact models included. Has run on a two-antenna AD9361 board in an earlier build of a complete receiver; the tests here are simulation |
| `amaranth_dsp.halfdec` | `HalfDec` | One more halving after `TunableDdc`'s slowest ratio: a 39-tap half-band FIR on one multiplier per rail |
| `amaranth_dsp.gfsk_rx` | `GfskRx`, `GfskSync`, `GfskFramer`, `gfsk_front` | GFSK reception that is not one protocol's: demodulator with a search for 8 preamble bits and a sync word of 32 or 16 bits, a framer set by inputs (whitening, bit order, fixed length or a length field), and both behind a `TunableDdc` (any carrier in the band, symbol rate a quarter or half of the DDC's) |
| `amaranth_dsp.ppstime` | `PpsTime`, `StampAnchor` | UTC seconds + sample ticks for every sample, disciplined by a GPS PPS (arm at the next edge, measured samples per second, flywheel in holdover), beside a sample counter that is never stepped; `PpsModel` event model |

`host/ppsclock.py` is the host side of `ppstime`, beside the package rather than in it: `PpsClock` polls the block through three
callables, estimates the radio clock's error in ppm from the PPS edges, sets UTC from a GPS receiver's NMEA RMC sentences (arm the next
edge, check the one after, arm again on a wrong label) and converts between the sample counter, UTC and VITA 49 timestamp fields;
`ModelBlock` stands in for the gateware in tests (`tests/test_host_ppsclock.py`).

Provenance: extracted from a private SDR station project, where these blocks fed 40 receivers at once on an
AD9361-based Kintex-7 FPGA board. Status: tested in simulation, bit-exact against the numpy models; received live
802.15.4 (Thread) and Bluetooth LE traffic on that hardware. Version 0.1.0, not on PyPI.

## Quick start

```sh
git clone https://github.com/davidar/amaranth-sdr && cd amaranth-sdr/packages/amaranth-dsp
pip install -e ".[test]"               # amaranth (with Yosys), numpy, scipy, pytest
python -m pytest -q                    # 173 tests, about two minutes
```

```python
from amaranth.back import verilog
from amaranth_dsp.fft import Fft
from amaranth_dsp.pfb import design_prototype, bin_for_offset

fft = Fft(12)                                  # 12-point streaming FFT: s16 in, s20 out, one bin per clock
print(fft.latency)                             # 46
m, taps = design_prototype("zigbee")           # m = 12 branches, 96 taps: the 802.15.4 bank for Pfb(m, taps)
print(bin_for_offset(2415 - 2429, m))          # 802.15.4 channel 13 with the LO at 2429 MHz -> bin 9
open("fft12.v", "w").write(verilog.convert(fft, name="fft12"))
```

Requires Python 3.11 or newer, Amaranth 0.5, numpy and scipy. Tested locally with Python 3.14, Amaranth 0.5.10,
numpy 2.5 and scipy 1.18; the repository's CI runs the tests on Python 3.12 and 3.13. Verilog export uses the
Yosys bundled with `amaranth[builtin-yosys]`, which is a dependency.

## Interface contract

### Clock and sample rate

Everything assumes one clock domain at twice the sample rate: a 120 MHz clock with the input strobe (`stb_in`)
high on every second clock, so 60 MS/s. The 60 is `FS_MHZ` in `ddc.py`, and the oscillator table, the filter
designs and the PFB's channel arithmetic are all derived from it.

To run at another rate:

- Change `FS_MHZ`. The oscillator table then has `FS_MHZ` entries, so channel offsets must still be whole MHz.
- Redesign the channel filters (`design_taps`, `BANKS` in `pfb.py`); the band edges are in MHz at the new rate.
- `SerialFir` needs `ceil(ntaps / 2)` clocks per output sample, which is easy at the decimated rates.
- `Pfb` emits one frame of m samples for every m/2 input strobes. With a strobe every second clock that is
  exactly one output per clock. A faster strobe would overrun it; a slower one leaves gaps, which the `Fft`
  accepts (it freezes on a low `stb_in`).
- `bin_for_offset` assumes the -1 MHz pre-mix that puts the 802.15.4 and BLE channels on bin centres with
  the LO at 2429 MHz. Another LO needs another pre-mix shift.

None of this has been tried at another rate.

### Blocks

All are `amaranth.lib.wiring.Component`s. Signed widths are written `s16`. "Strobe" means a one-clock pulse
that qualifies the data beside it.

#### `Ddc(offset_mhz, decim, taps, in_bits=12)`

| Port | Dir | Width | |
|---|---|---|---|
| `i_in`, `q_in` | in | s`in_bits` | wideband samples |
| `stb_in` | in | 1 | one strobe per input sample, at most every second clock |
| `i`, `q` | out | s16 | channel samples at 60/`decim` MS/s |
| `stb` | out | 1 | output strobe |

Mixes by `-offset_mhz` (an integer), decimates by `decim` in the CIC and filters with `taps` (symmetric,
signed 16-bit, unity DC gain = 2^15; `design_taps("zigbee")` is 19 taps for 10 MS/s out, `design_taps("ble")`
27 taps for 4 MS/s out). `model_gain(decim)` gives the in-band amplitude gain from the 12-bit input.

#### `TunableDdc(in_bits=12)`

| Port | Dir | Width | |
|---|---|---|---|
| `i_in`, `q_in` | in | s`in_bits` | wideband samples (`in_bits` <= 12) |
| `stb_in` | in | 1 | one strobe per input sample, at most every second clock |
| `inc` | in | 32 | phase increment: the component at `inc / 2^32 * fs` comes out at DC (`inc_for(offset_hz)`) |
| `ratio` | in | 4 | index into `RATIOS` = 8 10 12 16 20 24 30 32 40 48 60 64 80 100 120 240 (`nearest_ratio(rate)`) |
| `gain` | in | 3 | output x 2^gain, saturating |
| `i`, `q` | out | s16 | channel samples at fs / `RATIOS[ratio]`; unity gain = a 12-bit full-scale tone at 2047 x 16 |
| `stb` | out | 1 | output strobe |
| `ratio_active`, `inc_active` | out | 4, 32 | the settings the emitted samples belong to |
| `epoch`, `muted` | out | 1 | a setting changed (one clock); outputs being suppressed after a ratio change |

NCO with a 12-bit phase into a 1024-entry quarter-wave table (spurs <= -72 dBc), complex mix, order-5 CIC decimating
by R/2 (ratio chosen at run time; a change clears it and mutes the first 30 outputs), then a 47-tap symmetric FIR
decimating by 2 whose coefficients are chosen per ratio: they undo that ratio's CIC droop and carry the gain trim the
per-ratio shift leaves, so the gain is the same for every R. Measured on the quantised taps: passband ripple within
0.03 dB up to 80% of the output Nyquist and FIR + CIC stopband below -84 dB for every R; CIC alias bands folding onto
that passband below -60 dB. `model()` is bit-exact. Yosys estimate: ~2,600 LUT + 52 RAM64M / 2,350 FF / 8 DSP / 2 RAMB18.

#### `Premix(shift_mhz=-1, in_bits=12)`

In: `i_in`, `q_in` s`in_bits`, `stb_in`. Out: `i`, `q` s16, `stb`. Moves the spectrum by `shift_mhz`; the
arithmetic is specified in [`spec/Premix.md`](spec/Premix.md). Sample n comes out three clocks after it goes in;
the strobe pattern is kept. `premix_model` is the same arithmetic in numpy.

#### `Pfb(m, taps, oversample=2, in_width=16, out_width=16)`

| Port | Dir | Width | |
|---|---|---|---|
| `i_in`, `q_in` | in | s16 | from `Premix` |
| `stb_in` | in | 1 | every second clock |
| `i`, `q` | out | s16 | branch outputs, one per clock |
| `stb` | out | 1 | continuous while frames flow |
| `sof` | out | 1 | slot 0 of each frame |

`design_prototype("zigbee")` gives m = 12, 96 taps; `design_prototype("ble")` gives m = 30, 300 taps. The
branch order and the odd-frame rotation are done inside, so a plain forward DFT of each frame (`Fft`) gives
bin k centred at k * fs/m. `Pfb.latency` is 11 (m = 12) or 12 (m = 30) clocks. The constructor refuses taps
that could overflow the output. `pfb_model` and `bank_model` are bit-exact.

#### `Fft(n, width=16, radices=None, pfa=True)`

| Port | Dir | Width | |
|---|---|---|---|
| `i_in`, `q_in` | in | s`width` | |
| `stb_in` | in | 1 | advances the whole pipeline; low freezes it |
| `sof_in` | in | 1 | first sample of a frame; needed once, repeats are harmless |
| `i_out`, `q_out` | out | s(`width` + ceil(log2 n)) | bins in natural order, no scaling |
| `stb_out`, `sof_out` | out | 1 | |

Latency 46 strobes for n = 12 and 105 for n = 30 (`Fft(n).latency`). Prime-factor (Good-Thomas) indexing
wherever the radices are coprime, so n = 12 and n = 30 need no twiddle multipliers. No back-pressure and no
overflow flag; only square-corner inputs can saturate at n = 30. `fft_golden` is bit-exact.

#### `BankPower(m, slots, short_log2, log2n, magnitude=False)` and `BandMon(zslots, bslots, ...)`

`BankPower` takes one bank's bin stream (`i_in`, `q_in` s16, `stb_in`, `idx_in` = bin number) and, every
2^`log2n` frames, emits one 24-bit `payload` per slot (`valid`/`ready` handshake): the interval's mean and the
peak of its short-window means, both as log codes. `BandMon` holds an 802.15.4 bank, a BLE bank and an ADC
rail counter and hands out finished 32-bit words on `word`/`valid`/`ready`; a word waits until taken, so it can
fill idle clocks of a shared output. A 32-bit `cmd`/`cmd_stb` port sets the intervals. Port table, word
layout (a constant 6-bit tag in [31:26], kind, slot label, peak and mean codes, rail fraction) and the scale are
in `docs/BANDPOWER_NOTES.md`.

#### Folding: `BinState(layout, depth)`, `SlotState(layout, depth, reads)`, `TagDecoder(slot_bins, lanes, payload)`, `foldsim`

A `ChannelBank` delivers its bins as one time-multiplexed bus, one bin per clock, bin k every m clocks. A receiver
per bin latches one clock in m. A *folded* receiver instead runs one fully pipelined datapath at one (bin, sample)
per clock and keeps what a one-channel receiver holds in registers in RAM, one entry per bin
(`docs/FOLD_NOTES.md`). The helpers are modulation-independent:

- `BinState(layout, depth, init=0)`: per-bin registers in a simple dual-port RAM, fields named by an
  `amaranth.lib.data` layout. `rd_bin` in, `rd` out one clock later; `wr_bin`, `wr`, `wr_en` in. **Rule:** if an
  entry is read (address presented) in clock c and written in clock c + k, the same bin must not be read again before
  c + k + 1; on a bank that means k < m. Then each visit sees its previous visit's write, exactly as a register in a
  one-channel block would. `check_schedule(read_stage, write_stage, period)` asserts it at elaboration.
- `SlotState(layout, depth, reads, init=0, lanes=None)`: per-slot registers for the event-rate blocks behind a fold
  (a header parser fed a slot's bytes, say), in LUT RAM read combinationally: a slot's entry can be read in the clock
  of its event, and by other logic at any time through further named ports (`reads = {port: fields}`, each port its
  own copy of only its fields). `lanes` gives per-lane write enables without reading the old entry. `clear` (one bit
  per slot) stands for a ResetInserter on the one-channel block: writes dropped, the slot reads `init` until written
  again. A slot number >= depth reads 0, as an out-of-range `Array` index does.
- `TagDecoder(slot_bins, lanes, payload, registered=True)`: event records (a tag = the bin, strobes, a shared
  payload) to per-slot strobes `strobe[name][slot]` plus the payload bus, the same shape as the bank's own output.
  A lane is one record stream with its own tag; a block whose events come from different pipeline depths (so two
  bins can report in one clock) uses one lane per depth. `lane_strobe[(lane, name)][slot]` are outputs too, for
  per-slot fixes where lanes share a payload field.
- `foldsim`: `BankBus(m)` (i, q, stb, bin, sel as top-level signals), `run_bank(top, bus, frames, watchers)` plays
  `frames[f][b]` with the bank's schedule, `sample_index(clock, b, m)` gives a per-bin time base, and
  `compare_events(ref, fold, offsets)` checks per-bin event lists for equal kinds and payloads at a constant (or
  given) offset per kind.

`amaranth_ble.fold.BleRxBank` is built this way; `tests/test_fold.py` here shows the pattern on a toy receiver.
`amaranth_zigbee.mac.FrameParseBank` uses `SlotState`.

#### `SlotCounters(n, kinds=("acq", "good"), width=16)`

One `width`-bit counter per slot (n >= 2) and kind, all of a slot's counters in one LUT RAM word. Events arrive as
per-slot vectors `ev[kind]` (attribute `<kind>`, n bits, any number of slots per clock) or tagged, `t_slot` with a
strobe `t_ev[kind]` (attribute `t_<kind>`; one slot per clock), the way a folded receiver bank reports them. Each
event toggles a flop per slot and kind; a scanner visits one slot per clock, reads its word and writes it back the
next clock with one added wherever the toggle differs from a stored seen bit. So one adder per kind serves all slots,
and events of one kind on one slot must be at least n clocks apart (a receiver's acquisition or frame is far longer).
`wb_slot` and `wb_count[kind]` are the slot written back in this clock and its counts: a reader waits up to n clocks
for the slot it wants. Counts wrap at 2^width. RAM, toggles and scanner are reset-less, so a domain reset neither
clears nor adds a count. Yosys 0.72 (`synth_xilinx -family xc7`) for 40 slots and two 16-bit kinds: ~134 LUT +
12 RAM64M, 128 FF.

#### `log_encode(v)` / `log_encode_np(v)`

The code defined in [`spec/LogEncode.md`](spec/LogEncode.md), as an Amaranth expression and as a Python function.

#### `GfskMod(sps=60, *, bt=0.5, h=0.5, acc_bits=20, phase_bits=10, amp=2047, out_width=16, clocks_per_sample=2, rates=((1, 1),), dev_bits=0, dev_unity=64)`

| Port | Dir | Width | |
|---|---|---|---|
| `start` | in | 1 | one clock while `active` is low: a frame begins; `rate` and `dev` are sampled, the phase resets to 0 |
| `bit`, `carrier`, `last` | in | 1 each | the next symbol: its bit (1 = positive frequency), hold the phase for it (unmodulated carrier), it ends the frame |
| `take` | out | 1 | the symbol on `bit`/`carrier`/`last` is consumed this clock (they must be valid then) |
| `rate` | in | ceil(log2 len(`rates`)) | index into `rates`; only with more than one rate |
| `dev` | in | `dev_bits` | deviation scale, `dev_unity` = 1.0, 0 = no deviation; only with `dev_bits` > 0 |
| `i`, `q` | out | s`out_width` | constant envelope, amplitude `amp` |
| `stb` | out | 1 | one sample every `clocks_per_sample` clocks while the frame runs |
| `active`, `done`, `busy` | out | 1 | frame in the engine; one clock at its end; `active` or samples still in the output pipeline |

The symbol engine of a GFSK transmitter. The phase step for every sample is read from a ROM indexed by the previous,
current and next bit and the sample within the symbol: the frequency pulse (a rectangle filtered by a Gaussian of
bandwidth-time product `bt`, truncated to three symbols, or with `bt=None` the plain rectangle of 2-FSK) scaled so a
symbol turns the phase by exactly h·π. A phase accumulator of `acc_bits` addresses a cosine table of 2^`phase_bits`
entries (two read ports). `sps` samples per symbol. The engine pulls symbols: two on the clocks after `start` (it
looks one symbol ahead), then one at the end of each symbol until the one marked `last`. The symbol before the first
is taken as its complement and a 0 follows the last, for the pulse tails.

Run-time options, latched at `start`: `rates` is a tuple of (jstep, hold) pairs; a symbol is `sps / jstep * hold`
samples (the ROM is walked `jstep` entries per sample, each entry held for `hold` samples), so the pulse keeps its
shape relative to the symbol and the peak deviation stays the same in Hz (h scales with the symbol period). `dev`
multiplies every step by `dev / dev_unity` (floor), one multiplier. Without `dev` the ROM read is synchronous and
there is no multiplier; with it the read is asynchronous and the scaled step is the register, same timing.

The defaults are Bluetooth LE 1M at 60 MS/s from a 120 MHz clock; `amaranth_ble`'s `BleTx` is a user (framing,
CRC and whitening in front of a `GfskMod`). `gfsk_model` (or `GfskMod.model`) is bit-exact; `gfsk_float` is the same
pulse in floating point. Yosys 0.72 `synth_xilinx -family xc7`, flattened: about 310 LUT / 77 FF / 1 RAMB18 at the
defaults, about 210 LUT / 91 FF / 1 RAMB18 / 1 DSP48 with four rates and an 8-bit `dev` (estimates).

`RawFramer()` is the plainest framing in front of it: `lead` symbols of unmodulated carrier, then the caller's bytes
LSB first, and nothing else (preamble, sync word, whitening and CRC are the caller's bytes). It has the same two sides
as `amaranth_ble`'s `BleFramer` (a byte stream in; `pending` / `begin` / `done` and the symbol pull towards
`GfskMod`), so one modulator can serve both; it is also the pattern for a framer of one's own.

#### `HalfDec()`

Takes every sample of a complex stream and gives one for every two: a 39-tap half-band FIR (Kaiser window; 21
non-zero taps, Q15, DC gain exactly 1), ripple within 0.01 dB up to 0.2 of the input rate and at least 58 dB down
from 0.3 of it. One multiplier per rail with the taps taken one a clock, so input strobes may come as close as every
12 clocks. For channels narrower than `TunableDdc`'s slowest ratio serves (a 62.5 kHz LoRa channel at 125 kS/s).
`halfdec.model` is bit-exact.

### `PpsTime(nominal, sync_stages=2, win_log2=12)` and `StampAnchor()`

Time-of-day for a sample stream. The 64-bit sample counter (`time`, + 1 per sample) stays free-running; `PpsTime`
keeps a second counter beside it in VITA 49 terms: `utc_sec` (integer seconds, UTC once set) and `utc_ticks`
(samples since that second began), a combinational label for this clock's sample (`stb`). Write the seconds of
the next PPS edge (`arm` + `arm_sec`, as UHD's set_time_next_pps) and that edge becomes tick 0 of that second.
While the PPS is present each second is exactly the sample count between two edges, so `period` / `nominal` - 1
is the sample clock's frequency error against GPS to one sample per second. Edges outside ±P/2^`win_log2` of the
expected time are counted as `glitches` and ignored; with no edge the flywheel keeps counting seconds of the last
measured length (`holdover`, `fly`), and the first edge back records its phase error in `reacq`. `edge_time` /
`edge_sec` (the last accepted edge) and `period` are all a host needs to label any later sample (`label_from`).
`PpsModel` is the same rules as an event model; the tests hold the gateware to it clock by clock.

`StampAnchor` takes the sample counter at the first sample a downstream block counts after its reset, which turns
that block's own short stamp counter (a 24-bit frame time, say) back into the sample counter and so into UTC.
Yosys 0.72 (`synth_xilinx -family xc7`, estimate): `PpsTime` about 350 LUT, 320 FF, 81 CARRY4.

## Headline results

### The frequency plan

With the LO at 2429 MHz and 60 MS/s complex sampling, a fixed -1 MHz pre-mix puts every channel on a bin centre
of two banks at once, so one `Premix` feeds both:

| bank | m | bin spacing | rate per bin | channels after the -1 MHz pre-mix | bin of channel | unused bin |
|---|---|---|---|---|---|---|
| 802.15.4 | 12 | 5 MHz | 10 MS/s | ch 11..21 at 5(ch-11) - 25 MHz | (ch-16) mod 12 | 6 (±30 MHz) |
| BLE | 30 | 2 MHz | 4 MS/s | RF channel n (2402+2n) at 2n - 28 MHz | (n-14) mod 30 | 15 (±30 MHz) |

That covers all eleven 802.15.4 channels 11-21 and 29 BLE channels in one 56 MHz window. The bank's frame
rotation is done inside `Pfb`, so a plain forward DFT of each frame (`Fft`) gives bin k centred at k·fs/m, with
absolute phase referenced to the input sample count. Derivation in `docs/PFB_NOTES.md`.

`ChannelBank(kind)` wires one bank for receivers: `Pfb`, `Fft`, then one register stage that shifts the FFT output
right (3 for the 12-bin bank, 4 for the 30-bin bank: gains 6.0 and 7.5 from a 12-bit input through `Premix`, close
to the matching `Ddc`s' 5.1 and 6.2), saturates to 16 bits and puts every bin on one shared i/q bus with a one-hot
strobe per bin (`sel[k]`, exactly m clocks apart for each bin). A receiver latches the bus on its own strobe, so the
bank needs no per-bin storage. `bins_for(offsets, kind)` maps channel offsets to bins and refuses two channels on
one bin; `channelbank_model` is the bit-exact numpy model. `stb` and `bin` feed a `BankPower`:

```python
from amaranth_dsp.premix import Premix
from amaranth_dsp.channelbank import ChannelBank, bins_for

premix, zb, ble = Premix(-1), ChannelBank("zigbee"), ChannelBank("ble")
# premix.i/q/stb -> zb.i_in/q_in/stb_in and ble.i_in/q_in/stb_in (input strobe every second clock)
zb_bins = bins_for([2405 + 5 * (ch - 11) - 2429 for ch in range(11, 22)], "zigbee")   # LO 2429 MHz
# receiver for channel c: latch zb.i / zb.q when zb.sel[zb_bins[c]] is high
```

### Cost against one down-converter per channel

Yosys 0.72 `synth_xilinx -family xc7`, width 16. These are estimates for an xc7k325t, not Vivado reports:
treat LUT counts as plus or minus 30%; DSP and block RAM counts should hold.

| Block | DSP48E1 | RAMB18 | LUT | FF |
|---|---|---|---|---|
| `Premix` | 4 | 0 | 72 | 57 |
| `Pfb` m = 12 | 16 | 8 | ~600 | 526 |
| `Pfb` m = 30 | 20 | 10 | ~755 | 804 |
| `Fft` n = 12 | 2 | 0 (13 RAM32M) | 901 | 1259 |
| `Fft` n = 30 | 10 | 0 (26 RAM64M) | 1560 | 1746 |
| `Ddc`, 802.15.4 / BLE | 6 / 6 | 0 (12 RAM32M) | ~790 / ~900 | 969 / 1082 |
| `BandMon` (12 + 29 slots) | 6 | 0 (66 RAM32M) | ~1730 | 1284 |

So the whole channeliser (`Premix`, both `Pfb`s, both `Fft`s) is about 52 DSPs and 18 RAMB18s, against 240
DSPs for 40 `Ddc`s. In a complete design with 40 receivers (Yosys estimate for the whole design), the channeliser
front end came to 67 DSP / 77 RAMB18 / ~42,600 LUT against 255 / 59 / ~73,800 with one `Ddc` per channel. Vivado
placed and routed both front ends, each with 40 receivers, at 120 MHz on an xc7k325t with positive slack.

## Design notes

The notes in `docs/` are the full record: why each block looks as it does, the arithmetic, the latencies, the
measured numbers, and a "Limitations and open questions" section each.

- [`docs/PFB_NOTES.md`](docs/PFB_NOTES.md): `Premix` and `Pfb`: frequency plan, rotation convention, datapath,
  prototype filters, widths and gains, integration.
- [`docs/FFT_NOTES.md`](docs/FFT_NOTES.md): `Fft`: prime-factor indexing, feedforward stages, Winograd radix 5,
  rounding and bit growth, latency.
- [`docs/BANDPOWER_NOTES.md`](docs/BANDPOWER_NOTES.md): `BankPower`/`BandMon`: pipeline, word layout, scale
  matched to the receivers' RSSI, cost, use for AGC.
- [`docs/FOLD_NOTES.md`](docs/FOLD_NOTES.md): folding a per-bin receiver onto the bank's bus: schedule rule,
  where state lives, event lanes, verification.

## Tests

```sh
python -m pytest -q        # from this directory, no install needed: 173 tests, about two minutes
```

Every test is fast, so there is no `slow` subset here. The tests are pysim only; there is no Verilator or
formal harness in this package.

## Status and limitations

- Checked in simulation against numpy models, and the models against numpy/scipy references (the FFT against
  `np.fft.fft`, the filters against their design specs). The gateware and the models share some code (the FFT
  butterflies), so the numpy comparison is the independent check.
- Has run on hardware inside a complete receiver design: on an AD9361-based board it received live 802.15.4
  (Thread) and BLE traffic through both front ends. Nothing has been measured against a reference receiver.
- Fixed at 60 MS/s with whole-MHz channel offsets, as above.
- `PpsTime` and `StampAnchor` have run only in simulation (Amaranth's simulator against `PpsModel`, and a
  full-scale Verilator run at 60 MS/s with a sub-ppm offset in the project they came from); not yet on hardware. One sample
  per clock at most (`stb`); the PPS edge is taken to the clock, so its resolution is one sample.
- No back-pressure anywhere. The PFB assumes a regular strobe: a missed input strobe cuts a frame short and
  garbles one sample of every bin, silently. The FFT has no error flag.
- Band power codes are relative (log digital power). Converting to dBm needs a calibration of the whole
  receive chain.
- The BLE half of the band power is scaled to match the RSSI of `BleRx` in amaranth-ble (constants `MAG_SCALE`,
  `EMA_BIAS` in `bandpower.py`); the 802.15.4 half matches `ZigbeeRx` in amaranth-zigbee.
- The notes in `docs/` were written while the blocks were built and still record what was unknown at the time.
  Where integration answered a question, the notes say so.

## Licence

MIT; see [LICENSE](LICENSE).
