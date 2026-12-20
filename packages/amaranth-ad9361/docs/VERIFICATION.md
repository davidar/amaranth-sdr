# How amaranth-ad9361 was checked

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
- LVDS mode is not part of this package.
