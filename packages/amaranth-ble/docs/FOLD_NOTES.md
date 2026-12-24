# BleRxBank: the folded BLE receiver

`amaranth_ble.fold.BleRxBank`; the generic helpers are `amaranth_dsp.fold` (see that package's `docs/FOLD_NOTES.md`).

## Why

Behind a 30-bin `ChannelBank("ble")` at 120 MHz, each bin delivers a sample every 30 clocks. One `BleRx` per bin
spends those 30 clocks on an iterative CORDIC (two clocks per iteration) and a serial correlator, and a design with
29 channels pays for 29 of each. Measured on one `BleRx`, about 89 % of its logic is the detector (CORDIC,
discriminator, sample ring, correlator, sync decision) that runs on every sample whether or not a frame is in
progress, so pooling a few frame engines behind per-channel detectors saves little. Folding saves the detector too:
one datapath runs at one (bin, sample) per clock, which is exactly the bus rate.

## Pipeline

The module docstring has the clock-by-clock list. In short:

- clocks 1-13: the vectoring CORDIC unrolled, the same 12 iterations and rounding as `BleRx`;
- front state per bin (last four phases, magnitude EMA, sample phase) read at 12, written at 14;
- correlator rows: `BleRx` keeps a 256-sample ring and reads 40 samples spaced 4 apart; the fold keeps, per bin and
  sample phase, a 480-bit row of exactly those 40 values, shifted once per visit (read 13, write 15; the same row
  recurs every 4 visits);
- detector arithmetic over all 40 taps in parallel (clocks 14-22);
- link state per bin (candidate, sync, LFSR, CRC, counters, guard) read at 22, written at 24;
- three output lanes (sync, byte, abort) at depths chosen so that every event leaves in the clock a `BleRx` on the
  same bus would raise it.

Every state's read-to-write distance is at most 2 clocks, far inside the 30-clock bank period, so the schedule rule
of `amaranth_dsp.fold` holds with margin (`check_schedule` asserts it).

## The correlator, rewritten exactly

`BleRx` computes, per candidate sample, the preamble sum P, its DC estimate d = P >> 3, the soft access-address
correlation Caa = sum over the 32 taps of +-(t - d) (sign from the AA bit) and a hard error count. Serially that is
cheap; in parallel the 32 subtractions of d are not. The fold uses

    Caa = sum(t XOR m) + zeros(aa) - d * (2 * ones(aa) - 32)

where m is all ones on taps whose AA bit is 0 (two's complement negation = invert + 1, the +1s summed as zeros(aa)).
The per-tap terms become a plain adder tree on inverted inputs and one multiply by a per-AA constant (one DSP). The
error bit (t > d) != aa bit is computed against d directly. These are integer identities, so every decision value
equals `BleRx`'s bit for bit; the bench confirms it on every sample it runs.

## Verification

`tests/test_fold.py` uses `amaranth_dsp.foldsim`: one bank bus, one reference receiver per configured bin listening
to its strobe, and the fold on the whole bus. Every sync (with RSSI), byte and end of frame (with CRC verdict and
abort flags) is compared per bin, clock for clock (offset 0 for every kind of event):

- `BleRx` against `BleRxBank(guard=False)`: overlapping frames on several bins with different access addresses,
  channel indices and CRC inits, plus noise;
- `GuardedBleRx` against `BleRxBank(guard=True)`: the same plus frames that break the type and length rules;
- hold: a bin held mid-run restarts like a fresh receiver;
- slow: random traffic on all 29 bins.

## Formal

`BleRx` is proved against `spec/Link.md` (`formal/`, `blerx_link`). The fold has not been re-proved. The link-stage
update is a function from (state read from RAM, this sample's slice and sync inputs) to (state written, events), so
a proof with the state as a free input against `tick` is possible in principle (one instance, the bin a free
input); it has not been written. What holds today: the link-stage logic follows `BleRx`'s bit machine line by line,
and the bench compares every event of both, clock for clock, on frames, rule-breaking headers and noise.

## Cost

Yosys 0.72 `synth_xilinx -family xc7`, out of context:

| Block | LUT | FF | LUT RAM | Block RAM | DSP |
|---|---|---|---|---|---|
| `BleRx` | ~830 | 790 | 0 | 2 RAMB18 | 0 |
| `GuardedBleRx` | ~890 | 808 | 0 | 2 RAMB18 | 0 |
| `BleRxBank(guard=True)`, 30 bins | ~2,490 | 3,910 | 38 RAM32M | 7 RAMB36 | 1 |

Against 29 `GuardedBleRx` (about 25,900 LUT, 23,400 FF, 58 RAMB18) the bank is about a tenth of the logic. Latency
from the bus is the same as `BleRx`'s by construction.

## Limits

- 30-bin alignment: the output depths match a `BleRx` on a bank whose bins are 30 clocks apart. Other bank sizes
  work (any m >= 3) but the events are then not clock-aligned with a `BleRx` on that bank.
- After a hold the bin's correlator rows read as zeros (a `BleRx` coming out of reset sees whatever its ring held).
- One shared datapath: a fault affects every channel, as a fault in the channel bank already does.
