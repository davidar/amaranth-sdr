# Folding a per-bin receiver onto a channel bank's bus

`amaranth_dsp.fold` (`BinState`, `TagDecoder`) and `amaranth_dsp.foldsim`.

## The idea

`ChannelBank` already time-multiplexes its output: one 16-bit i/q bus, one bin per clock, bin k every m clocks, a
one-hot strobe per bin. The obvious consumer is one receiver per bin, each latching one clock in m. When the receiver
was written for a slow sample rate it then spends the other m - 1 clocks idle or iterating (a two-clocks-per-step
CORDIC, a serial correlator), and the design pays for m copies of its arithmetic and of its control.

Folding turns that around. One datapath, fully pipelined, takes one (bin, sample) per clock: exactly the bus's rate.
Every register of the one-channel design that carries information from one sample to the next becomes an entry per
bin in a RAM; the pipeline reads the entry of the bin it is working on, computes, and writes the entry back.
Everything else (the arithmetic, the decision logic, the output formatting) exists once. Nothing is shared over
time, so unlike a pool of engines there is no arbitration and no drop mode: every bin keeps its full receiver.

This is standard in multi-carrier demodulators fed by a channeliser; the FFT inside `ChannelBank` is built the same
way.

## The schedule rule

A per-bin state read in clock c (address presented) and written in clock c + k must not be read again for the same
bin before clock c + k + 1. On a bank that means k < m: the read-to-write distance of every loop-carried state has to
close inside one bank period. Then each visit sees the state its previous visit wrote, so the folded design is the
one-channel design once per bin, with RAM entries standing for registers. `check_schedule(read, write, period)` states
the rule for each `BinState` at elaboration time, so a later pipeline change that breaks it fails loudly.

Corollaries:

- State that recurs on a longer period can use a longer distance (a correlator row per (bin, sample phase) recurs
  every 4m clocks).
- Values that only flow forward (the sample's own intermediate results) travel in pipeline registers, not in RAM.
- A per-bin hold (the folded form of a per-receiver reset) is a bit carried with the sample: a held visit writes the
  reset value.

## Where state lives

`BinState` is a simple dual-port RAM with one sync read port and one write port; Yosys maps small depths to LUT RAM
(RAM32M) and wide or deep ones to block RAM. A layout (`amaranth.lib.data`) names the fields so the pipeline reads and
writes `rd.field` / `wr.field`. Configuration the integrator owns (an access address per channel, say) is better
looked up than copied: a combinational lookup port (address out, data in, sampled in the same clock) lets the
integrator keep it in its own table.

Blocks that sit behind the fold and see events rather than samples (a MAC header parser fed one slot's bytes, an
address filter) fold too: the tagged stream carries one event per clock, so one copy of the logic serves every slot
if the slot's state can be read in the clock of its event. `SlotState` keeps it in LUT RAM with combinational read
ports for that, and lets other logic read a slot's state at any time through ports of its own (each port a copy of
just the fields it names, since LUT RAM read ports are copies anyway). A one-channel block often sits behind a
ResetInserter (a slot enable); `SlotState.clear` reproduces that clock for clock, so the folded version can be
checked against the per-slot copies output for output.

## Events and lanes

A folded receiver emits at most one record per clock from any one pipeline depth: tag (bin), strobes, payload.
`TagDecoder` turns a tag into per-slot strobes and passes the payload through on one bus, which is the interface
consumers of the one-channel receivers already expect (a shared bus is what the bank itself drives). If the block
reports different kinds of event from different depths, two bins can report in the same clock: each depth gets its
own lane (its own tag), the per-slot strobe of a name is the OR over lanes, and the integrator keeps lanes off each
other's payload fields or patches per slot with `lane_strobe`.

A fold can match its one-channel original clock for clock at the outputs by choosing the depth of each lane, which
lets it replace the bank of receivers without moving any downstream timestamp (`amaranth_ble.fold.BleRxBank` does).

## Verification

`foldsim` is the harness: a `BankBus`, `run_bank` playing `frames[f][b]` on the bank's schedule (bin b of frame f in
clock f*m + b), the references listening to `sel[b]` and the fold to the bus, watchers recording events with
`sample_index` or clock numbers, and `compare_events` checking that per bin the kinds and payloads agree one for one
and the time offset per kind is constant (or exactly as given). Frames can come from `channelbank_model` or be built
per bin directly, since the fold only sees the bus.

`amaranth_ieee802154.fold.ZigbeeRxBank` is the second user, and shows the other way to align the outputs: its
symbol evaluator is folded one step per visit, so it decides 48 samples after a symbol end where the one-channel
receiver needs 48 clocks; every event is late by one constant, which its test states per kind of event (`LATENCY`).

`tests/test_fold.py` shows the whole pattern on a toy receiver (an accumulator that reports when its top bits change)
for m = 3 and m = 12.
