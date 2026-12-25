# How amaranth-ad9361 was checked

The CMOS interface first, then the LVDS interface, then the transmit-side blocks (last sections).

## Specification

The CMOS interface is implemented from the written specification in docs/SPEC.md, which ships with the package. The
specification fixes latency, reset values and window edges cycle by cycle, and the checks below test the block
against it.

## Checks

1. **Functional benches** (Verilog, with Vivado's unisim primitive models): a two-channel / one-channel loopback bench
   that checks sample order, pairing, frame alternation under a stuck RX_FRAME, and transmit timing (1875 checks),
   and a pin-guard bench (high-impedance after configuration, live comparator, a forced lane named, clear) with 20
   checks. Both pass. They are not shipped because they need Vivado's unisim models, which cannot be redistributed.
2. **Cycle-level unit tests** of the primitive-free core (`tests/test_cmos.py`, shipped) against the rules of
   docs/SPEC.md: receive and transmit latency, two-channel pairing and the radio-clock enable, frame tracking with a
   steady or stuck RX_FRAME, the mode-synchroniser latency, the transmit frame bit at a mode change, the one-channel
   rule during reset, the pin-guard window (exact edge, delay independence, switch-off), and the board parameters of
   section 8 (both channel mappings, all four one-channel transmit sources).
3. **Bounded equivalence** of `CmosCore` against its frozen 0.1.0 netlist (`tests/golden/`), for all inputs: Yosys
   `miter -equiv` plus `sat -seq`, depth 8 by default and 40 with `-m slow`, with a negative control that must fail.
   Any change to the core's cycle behaviour within that depth fails it.
4. **Hardware**: as an example deployment, the block has carried every sample between an AD9361 and a Kintex-7 on a
   B210-class board since 19 Dec 2026 at 60 MS/s, one-channel, with the default parameters; the pin guard's running
   comparator ran 12.4 million clocks there with no false mismatch.

## Checks that travel with the package

| check | where | needs |
|---|---|---|
| unit tests: port list and widths of both generated modules, frame tracking, receive latency and pairing, transmit ordering, both channel mappings and the one-channel source rules, the pin-guard window, Gray outputs, parameter validation, stream component elaboration | `tests/test_cmos.py` | Python, Amaranth |
| bounded equivalence of `CmosCore` against its frozen 0.1.0 netlist (`tests/golden/`): depth 8 by default, depth 40 with `-m slow`, plus a negative control that must fail | `tests/test_equiv.py`, `tests/equiv.sh` | Yosys |

`tests/equiv.sh GOLD.v GOLD_MODULE GATE.v GATE_MODULE` compares any two netlists of the core with the ports of
docs/SPEC.md section 7.

## Not covered

- The Xilinx primitives' behaviour itself (IDDR/ODDR/IOBUF/BUFGCE) is taken from UG471/UG953; the package's Python
  tests model them.
- Two-channel mode has been simulated and checked, but not yet run on hardware.
- Non-default parameter values (docs/SPEC.md section 8) are covered by the unit tests only; the golden netlist and the
  hardware run use the defaults.
- LVDS mode: see below.

## LVDS interface

The LVDS interface is implemented from the AD9361 documentation (UG-570) and an internal behavioural specification
that fixes latencies, reset values, the frame-search timing, the checker rules and the primitive instantiation;
docs/LVDS.md states the same behaviour. Checks:

1. **Pin-level differential bench** (Vivado simulator, with the real ISERDESE2/OSERDESE2/IDELAYE2/ODELAYE2 models,
   which are encrypted and cannot be redistributed, so the bench is not shipped): a behavioural AD9361 at 240 MHz
   DATA_CLK with random per-lane skew, random tap loads, bit-boundary jumps, RX_FRAME glitches, single-bit corruption,
   spells of 1R1T framing, DATA_CLK stops with and without a port reset, asynchronous resets and random control
   writes; two netlists are compared cycle by cycle on every fabric output and on every transmit pin at eight samples
   per bit. The block against an earlier netlist of the same behaviour that had run on hardware: 0 differences over
   three seeds (5.8 million pin samples). The bench's self-test catches three seeded faults (one extra cycle of
   receive latency, the search re-trying one clock early, the frame pattern one bit off).
2. **Bounded equivalence of the core** against that earlier netlist's core, all inputs including arbitrary
   deserialiser bytes, resets and controls: 30 and 40 steps with every register stepping once per step, and 24 steps
   with both clock edges modelled exactly (Yosys `clk2fflogic`), with the frame-search start wait at 4 so that
   alignment, slips, the checker and the counters fall inside the bound. All equivalent.
3. **Structure**: the 52 primitive instances compared one by one (type, parameters, attributes, what drives each pin)
   with that earlier netlist: no differences.
4. **Cycle-level unit tests** of `LvdsCore` with Python models of the ISERDES parallel side (8-bit window, BITSLIP)
   and of the chip's data-port loopback (`tests/test_lvds.py`, shipped): port lists and the primitive count of the
   generated module, alignment from a bit offset, chain order and equal latency on both chains, rail flags, frame
   errors and re-alignment, the loopback checker per chain, the mirror, the receive-PRBS relation, pin test mode,
   the generator's period, and both values of `chain_a_channel` on receive, transmit and checker.
5. **Bounded equivalence against the frozen 0.1.0 golden** (`tests/golden/lvds_core_0.1.0.v`, generated with
   `sync_wait=4`): depth 12 by default, 30 with `-m slow` (about 2 minutes), plus a negative control that must fail.
6. **Hardware**: on the board of the CMOS example, LVDS 2R2T at 60 MS/s with the default parameters: per-start tap
   calibration (receive eye 14 to 15 taps, transmit FB_CLK taps 1 to 4 and data window 18 to 20 taps), loopback and
   PRBS self-tests passing on both channels, both receive chains decoding live traffic.

| check | where | needs |
|---|---|---|
| unit tests of `LvdsCore`, the generated modules and `Ad9361Lvds` | `tests/test_lvds.py` | Python, Amaranth |
| bounded equivalence of `LvdsCore` against its 0.1.0 golden, plus a negative control | `tests/test_equiv_lvds.py`, `tests/equiv.sh` | Yosys |

Not covered for LVDS: the primitives' behaviour itself (taken from UG471; checks 1 to 3 used Xilinx's simulation
models), non-default parameter values beyond the unit tests (the golden and the hardware run use the defaults), and
any mode other than 2R2T.

## Transmit-side blocks (`amaranth_ad9361.tx`)

`TxRate`, `IqGuard` and `HostWdt` are checked by unit tests of the timing docs/TX.md states (to the clock edge) and by
bounded equivalence of `IqGuard` and `HostWdt` against their 0.1.0 goldens, generated with small parameters so that
every behaviour falls inside the bound (depth 40 by default, 80 with `-m slow`, with a negative control each). The
list of checks, the hardware record and what is not covered are in docs/TX.md section 5.

| check | where | needs |
|---|---|---|
| unit tests of `HostWdt`, `IqGuard`, `TxRate` and `hostwdt_units` | `tests/test_tx.py` | Python, Amaranth (amaranth-dsp for `TxRate`) |
| bounded equivalence of `IqGuard` and `HostWdt` against their 0.1.0 goldens, plus negative controls | `tests/test_equiv_tx.py`, `tests/equiv.sh` | Yosys |

## Control-side blocks (`amaranth_ad9361.spi`, `.gpio`, `.rxgain`, `.loseq`)

Simulation only in this package (Amaranth's simulator), against SPI models of the AD9361 (falling-edge sampler,
rising-edge launcher, UG-570) and of a mode-0 device; behaviour as docs/CONTROL.md states it. The blocks have run on
hardware inside a larger design since December 2026; that design's tests are not part of this package.

| check | where | needs |
|---|---|---|
| `SpiMaster`: writes, reads, reply format, wait ops, message order, mode-0 edges, the snoop, the poll (placement, no host-visible effect, the divider floor) | `tests/test_spi.py` | Python, Amaranth |
| `GpioAtr`: every combination of control bits, sources, kill, swap and permits against a model | `tests/test_gpio.py` | Python, Amaranth |
| `RxGainSnoop`/`GainXfer`/`RxGainPath`: the snoop rules on raw op words, both receivers, the crossing between unrelated clocks (no value the sender did not hold), the path fed by a real `SpiMaster` | `tests/test_rxgain.py` | Python, Amaranth |
| `LoSeq` with a real `SpiMaster` and an AD9361 SPI model: gate lead and settle, op order and port bits, events and epochs, every refusal, reply timeout fault, a racing host message kept whole, watchdog, chip reset, foreign write, the FREQ table and shift range, timed starts and their refusals, `epoch_tags=False` | `tests/test_loseq.py` | Python, Amaranth |

`LoSeq`'s gate is only an output: a design that uses it to hold off transmitters should prove that composition in its
own terms (the block's tests check the gate's timing, not what is wired to it).
