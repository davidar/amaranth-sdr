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
- link state per bin (candidate, sync, LFSR, CRC, counters, guard; with `aux_ext` the Extended Header Length too,
  `LINK_EXT`) read at 22, written at 24;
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
- the extended-header rule: AUX PDUs cut after octet 1, 2 and 3, ones that pass, a connection bin and an
  advertising bin where it does not apply, then the same streams with `aux_ext=False` on both sides;
- hold: a bin held mid-run restarts like a fresh receiver;
- slow: random traffic on all 29 bins.

## Formal

Three proofs in `formal/` (README there for times and engines) tie the fold to the same specification as `BleRx`,
`spec/Link.md`:

- `blerxbank_link` (k-induction): the bank is cut at clock 22, where the link stage begins, so the detector's
  values, the sliced bit, the sample phase, the valid / bin / hold bits and the configuration are free on every
  clock. The link RAM's read data is cut too, and comes from a one-entry RAM for a bin B chosen by the solver (so
  every bin), driven by the bank's own read and write ports; every other entry reads as anything. The
  specification's `tick` is called once per visit of B, with the bank's sync commit as `start`, a visit outside the
  search at the target sample phase as a bit, and the guard (or a held visit) as `abort`. Claimed every clock: the
  state the bank writes back for B is the specification's (searching exactly when it is not in a packet; LFSR, CRC,
  counters, length, CRC phase, mismatch and the byte so far in a packet), its invariant holds, bytes and ends with
  their CRC verdict appear at the outputs for B exactly when the specification reports them, sof for B comes on the
  first visit after a commit unless that one is held, with the deciding sample's rssi, and the abort lane fires
  exactly when the guard aborted. Proved for `guard=True` and `guard=False`. The search itself (candidate, best
  metric, commit) has no specification, as for `BleRx`; the bench compares it.
- `binstate_entry` (PDR): `BinState` as the bank instantiates it is that one-entry RAM for every entry: a read
  returns the last write before the read's clock, or the initial state.
- `blerxbank_sched` (PDR): on the bank's netlist, with the read data of all three per-bin memories free (so the
  sample phase that picks a correlator row is anything), reads and writes of every entry alternate, read first,
  whenever a bin comes back no sooner than 3 clocks after its last strobe. With the pipeline a chain of registers,
  every read therefore returns what the bin's previous visit wrote: `check_schedule`'s rule, proved on the netlist
  instead of asserted from the stage numbers.

Both schedule-dependent proofs fail when a bin may come back after 2 clocks (the link proof at "a commit only
outside a packet": the bank commits from the state before the previous visit's write). The specification
mutants that `BleRx` must fail, `BleRxBank` fails too, each at the claim it breaks. Not proved: the guard's rules
themselves (shared with `GuardedBleRx` through guard.py, compared by the bench), and the front state and correlator
rows' contents (no specification; the bench compares every sync and its rssi with `BleRx`).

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
