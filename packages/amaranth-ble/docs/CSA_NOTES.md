# Data-channel selection: `csa.py`

References are to the Bluetooth Core Specification v5.x, Vol 6 Part B 4.5.8.

## Python references

| Function | Section | |
|---|---|---|
| `csa1(counter, hop, used)` | 4.5.8.2 | unmappedChannel = (counter + 1) · hop mod 37; unused → `used[unmapped mod N]` |
| `csa2_chan_id(aa)` | 4.5.8.3.1 | channelIdentifier = AA[31:16] ⊕ AA[15:0] |
| `csa2_prn_e(counter, chan_id)` | 4.5.8.3.3 | three rounds of PERM (bit-reverse each byte) and MAM (17a + b mod 2¹⁶), ⊕ id |
| `csa2(counter, chan_id, used)` | 4.5.8.3.4 | prn_e mod 37 if used, else `used[⌊N · prn_e / 2¹⁶⌋]` |
| `used_channels(chm)` | | 37-bit map (bit n = data channel n) → sorted list |

`counter` is the connection event counter (0 for the first event). `csa1` starts lastUnmappedChannel at 0, so it
needs no state. Tests: the specification's sample data for algorithm #2 (Vol 6 Part C 3: access address
0x8E89BED6, channel identifier 0x305F, all 37 channels and the nine-channel map; the prn_e values and channels
of both), and hand-computed vectors for algorithm #1.

## `Csa2`: algorithm #2 in gateware

| Port | Dir | Width | |
|---|---|---|---|
| `start` | in | 1 | one-clock pulse; the inputs below are sampled with it |
| `counter` | in | 16 | connection event counter |
| `chan_id` | in | 16 | `csa2_chan_id(aa)` |
| `chm` | in | 37 | channel map, bit n = data channel n used (at least one bit set) |
| `done` | out | 1 | one clock; `channel` is valid from here until the next result |
| `channel` | out | 6 | data channel index 0-36 |
| `busy` | out | 1 | high from the clock after `start` to `done` |

A multi-cycle FSM: load (1 clock), three PERM + MAM rounds (1 clock each: PERM is wiring, 17a + b one adder of three
terms), XOR and popcount of the map (1), prn_e mod 37 by restoring division (11, one compare-subtract per clock),
"used?" (1); then, only if the unmapped channel is unused, the remapping index ⌊N · prn_e / 2¹⁶⌋ (1, one small
product) and a walk along the map to that used channel (up to 37). Measured in simulation from `start` to `done`:
**17 clocks when the unmapped channel is used, at most 56 when remapped** (0.14 / 0.47 µs at 120 MHz), against
120 random cases (ten maps, two of them the sample data's) and the eight sample-data cases, every channel equal
to `csa2`.

Resources (Yosys 0.72 `synth_xilinx -family xc7`, the block alone, ±30 % on LUTs): 260 LUT, 119 FF, 1 DSP48E1
(the remapping product).

Why it exists: a BLE central computes the next event's channel once per connection event. In gateware that is
well inside the time between events (7.5 ms at the shortest interval); `Csa2` was written to measure what it
costs, as part of deciding whether a link layer needs a soft CPU. Algorithm #1 has no gateware block: it is one
add, one mod 37 and the same walk.

## Status

- The references are what the on-air connection following in the parent project used (on the host, from the
  CONNECT_IND): live connections using algorithm #1 and algorithm #2 were followed channel by channel, including
  channel-map updates applied at their instant.
- `Csa2` itself has been simulated only; it has not been built into a design that ran on hardware.
