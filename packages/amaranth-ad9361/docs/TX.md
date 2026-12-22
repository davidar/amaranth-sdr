# Transmit-side blocks: TxRate, IqGuard, HostWdt

`amaranth_ad9361.tx` holds three blocks that sit on the transmit side of an AD9361-class radio, between the samples a
host sends and the data port's transmit input. None of them touches the data port itself, so they work with either
interface (`amaranth_ad9361.cmos` or `amaranth_ad9361.lvds`) or with another DAC.

| Block | Domain | What it does |
|---|---|---|
| `TxRate` | `domain` parameter (default `radio`) | The host's samples at one of several rates, interpolated to one DAC sample per radio clock |
| `IqGuard` | `sync` (rename to the transmit path's domain) | Cuts a key-down that is too long, a burst that has run out of samples, and more than half of each long window on air |
| `HostWdt` | `sync` (a bus clock that does not depend on the radio) | Trips when the host has sent nothing for a set time; latched until the host re-arms it |

All three are plain `Elaboratable`s whose ports are attributes; the docstrings list every port. The parameters
default to the values of the first board the blocks ran on (an AD9361 at 60 MS/s, a 100 MHz bus clock).

## 1. TxRate

A streamed transmit path at 60 MS/s needs 240 MB/s of sc16 samples, more than many host links carry. `TxRate` takes
the host's samples at a lower rate and interpolates them to the DAC rate. It instantiates one
`amaranth_dsp.interp.Interp` per ratio in `rates` (default `(1, 4, 8, 16, 30, 60)`: at 60 MS/s, host rates of 60,
15, 7.5, 3.75, 2 and 1 MS/s). Even ratios use a halfband x2 followed by a CIC; odd ratios use the CIC alone; ratio 1
bypasses the filters. All the interpolators run all the time. `sel` picks which one drives the output, and the
others are fed zeros, so a later switch finds them flushed once their own tail has passed. Change `sel` only between
bursts.

The source is a player with a sample on `tx_i`/`tx_q`, a strobe `tx_stb`, and a burst level `tx_active`. It moves to
its next sample when `adv` is high:

- **Ratio 1 (raw)**: `adv` is 1 on every clock, `dac = tx[in_bits-out_bits:in_bits]` on the same clock, and `use` is
  `tx_stb`.
- **Ratio r > 1**: `adv` is the interpolator's `take`, so a burst of n samples lasts about n x r clocks. `dac` is the
  interpolator's output, and `use` is `active`. The interpolator has unity gain at DC; its output follows the input
  by the interpolator's fixed latency.

`active` is `tx_active`, or within `tail_clocks` (default 4095) of its fall. Key the transmitter and the TR switch
with it, so that the filters' ring-out is sent and not cut off. Bursts closer together than the tail form one
key-down.

`TxRate` needs the amaranth-dsp package, which is an optional dependency: `pip install -e ".[tx]"`, or install
amaranth-dsp from this repository. The other blocks in this package do not need it.

## 2. IqGuard

A transmitter fed by a host sample stream can stay keyed in two ways that the stream logic itself does not detect:

- a burst that never ends (no end-of-burst mark arrives, or a bug keeps the burst open);
- a burst whose samples stop arriving (the host process died mid-burst). The player then sends zeros and keeps the
  transmitter keyed while it waits.

`IqGuard` watches three input levels and owns one output, `hold`:

| Trip | Condition | Limit |
|---|---|---|
| length | `chain` high (the path keys the transmitter, tail included) | `len_lim` x 2**`len_shift` clocks (`len_lim` = 0: `len_default`) |
| starvation | `busy & starved` high (inside a burst, nothing to play) | `idle_lim` x 2**`idle_shift` clocks (`idle_lim` = 0: `idle_default`) |
| duty | `chain & ~hold` high for half of an aligned window | window 2**`window_log2` clocks |

At the defaults and 60 MHz, the length unit is 1.09 ms (default limit 256 units = 280 ms, field maximum 4095 units =
4.47 s), the starvation unit is 68 us (default 64 units = 4.4 ms, maximum 255 = 17.4 ms), the minimum cut is 2**20
clocks = 17.5 ms, and the duty window is 2**30 clocks = 17.9 s.

**Timing.** A length or starvation trip sets `cut` at the (limit + 1)-th consecutive clock edge at which its
condition is high. `ev_len` or `ev_idle` pulses for one clock with it; when both trip on the same edge, only
`ev_len` pulses. `cut` then stays set for at least `hold_clocks`, and after that until `busy` and `chain` are both
low. A source that keeps its burst open therefore stays cut. The duty count adds one per clock of `chain & ~hold`.
When it reaches half the window, `duty_block` is set (and `ev_duty` pulses) until the window ends. `hold = cut |
duty_block`, combinationally from those registers.

**Wiring.** For `hold` to stop the transmitter, three things must hold:
1. `hold` gates the samples into the DAC and the transmit enable (ATR / TR switch) on the same clock;
2. the sample source stops playing and drops what it holds or receives while `hold` is high, including the rest of
   the cut burst. Otherwise the remainder plays out when the hold ends;
3. the guard runs in the same clock domain as the path it guards, so that a stopped clock stops both.

**What it guarantees.** With that wiring, no key-down of the guarded path lasts longer than the length limit + 1
clocks, and no starved burst lasts longer than the starvation limit + 1 clocks. In each aligned window, the path is
on air for at most half the window plus one clock. There is no off switch: `len_lim` = 0 selects the default limit,
not "unlimited". The guard does not depend on the source's state machine, so a stuck source is cut the same way.

**What it does not guarantee.** It bounds time on air, not power, frequency or content. It cannot stop a path that
`hold` does not gate. Its counters reset with its domain. The duty count restarts at each window boundary, so two
half windows can meet across one; the length limit still applies to each key-down.

## 3. HostWdt

A gateware transmitter that runs by itself (an auto-acknowledging MAC, a timed transmit queue, a streamed burst)
keeps running after the host software that configured it has died. `HostWdt` turns "no message from the host for T"
into a level, `tripped`. The design uses it to force every transmitter off.

- `timeout` = T in units of 2**`unit_log2` clocks (default 2**20: 10.49 ms at 100 MHz; 16 bits, so up to 687 s).
  0 = off: no count, and it never trips. `hostwdt_units(seconds, clk_hz)` computes T and rounds up, so the watchdog
  never trips early.
- `feed`: a one-clock strobe per message from the host. It restarts the count.
- `load`: a one-clock strobe when the host writes the timeout. It restarts the count and clears `tripped`.
- `tripped` is set by the clock edge T x 2**`unit_log2` edges after the edge that took the last `feed` or `load`.
  `ev` pulses with it and `trips` counts it (wrapping). It stays set until the next `load`; a `feed` does not clear
  it, so a new host session finds the trip and has to acknowledge it by re-arming. While tripped, the count stays at
  zero.
- Lowering `timeout` below the units already counted trips at the next unit boundary. Setting it to 0 stops and
  clears the count, but not a trip already latched.

**Wiring.** Run it on a clock that does not depend on the radio (a bus clock), and keep its domain's reset to
power-up: not a reset the host can cause at attach (such as a USB interface reset), or the trip would be lost at
the moment the next host should see it. Feed it from messages the host sends deliberately (any control message, a
keepalive), not from traffic that flows by itself (a receive stream). Gate every transmit path with `tripped`
(synchronised into each path's domain): the TR switch / ATR, every DAC sample source, and the sample player's input,
as `IqGuard`'s `hold` does.

**What it does not guarantee.** It only raises `tripped`; anything not gated by it keeps transmitting. It detects a
silent host, not one that keeps sending while misbehaving. It does not run, or trip, while its clock is stopped.

## 4. How the blocks were wired on the first board

```
host samples --> player (timed bursts, FIFO) --tx_i/tx_q/tx_stb/tx_active--> TxRate --dac/use--> DAC mux --> data port
                     ^ adv <------------------------------------------------'   |  active
                     ^ hold | tripped                                           v
                  IqGuard (busy = player active, starved = player starved, chain = TxRate.active)
                  HostWdt (bus clock; fed by every host control message) --tripped--> ATR, DAC mux, player
```

The DAC mux took the guarded path's sample only while `use & ~hold & ~tripped`, and the ATR keyed the transmitter
only while `active & ~hold & ~tripped`.

## 5. Checks

| check | where | needs |
|---|---|---|
| unit tests: HostWdt trip timing (exact edge), feed and load, latch, off, lowering the timeout, counter wrap, `hostwdt_units`; IqGuard length and starvation cut timing (exact edge), short bursts untouched, starvation only inside a burst, both trips on one edge, minimum hold and hold-until-down, duty ceiling and window restart; TxRate raw path, pacing and interpolation at ratio 16 (gain and frequency), tail length, parameter validation | `tests/test_tx.py` | Python, Amaranth (amaranth-dsp for TxRate) |
| bounded equivalence of IqGuard and HostWdt against their 0.1.0 goldens (small parameters so every behaviour falls inside the bound), depth 40 by default and 80 with `-m slow`, plus a negative control for each | `tests/test_equiv_tx.py`, `tests/equiv.sh` | Yosys |

The goldens use small parameter values (`GUARD_KW`, `WDT_KW` in the test file). The parameters only set constants and
widths, so the logic checked is the same as at the defaults.

**Hardware**, on the board of the interface examples: the three blocks have been in its transmit path since
December 2026. A burst with no end of burst was cut by IqGuard's starvation trip, with the DAC path's sample counter
frozen after the cut and the next burst played normally. With HostWdt armed at 2 s, the host process was killed: the
design refused every transmission while the host was dead, and the next host's attach cleared the trip. TxRate
carried host bursts both raw (ratio 1) and interpolated. That the transmitter actually goes quiet on a cut was checked
in the FPGA's own counters, not with an instrument on air.

**Not covered.** Non-default parameter values are covered by the unit tests only. TxRate has no golden netlist,
because its filters belong to amaranth-dsp and are tested there.
