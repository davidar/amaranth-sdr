# Band power: what every channel in the window is carrying, all the time

`amaranth_dsp.bandpower` (`BankPower`, `BandMon`). It sits behind the polyphase channeliser (Premix -> Pfb -> Fft,
one bank of 12 bins for 802.15.4 and one of 30 for BLE), measures the received power of every 802.15.4 and BLE
channel in a 56 MHz window from the banks' bin streams, and counts ADC samples at the rails. About ten times a
second it reports both as 32-bit words, so the host always knows what the band looks like without stopping to
record raw samples. Uses: a live band view, an energy scan for an 802.15.4 stack, and the input for an AGC loop.

Status: written and checked in simulation (pysim unit tests against a numpy model here, and a Verilator test of a
complete receiver design); since built into an xc7k325t image with Vivado and run on hardware, where it reports
continuously.

## Design

The input is a channeliser bank's output: one bin per clock on a shared 16-bit i/q bus, in natural order, with
`stb` (any bin strobe) and `bin` (which bin) registered with the bus. Feed it the same samples the receivers latch
(after any scaling and 16-bit saturation), so the band power and the frame RSSI are computed from identical numbers.

Per bank (`BankPower`), a 5-stage pipeline at one bin per clock:

1. input register; at bin 0 of each frame the frame counter advances and two frame flags are latched: last frame of
   the interval (`fc[L-1:0]` all ones) and last frame of a short window (`fc[p-1:0]` all ones).
2. i², q² (two DSP48s).
3. x = min((i² + q²) >> 6, 2²⁴ - 1) for 802.15.4 (ZigbeeRx's RSSI input, bit for bit); x = min(i² + q², 2³¹ - 1) for
   BLE (no truncation, so its square root is unbiased at low levels). The accumulator memory is read at this bin.
4. sum += x, short += x.
5. (into the memory write) at a short-window end: candidate = short-window mean (kept in units of i² + q²), peak =
   max(peak, candidate), short = 0. At the interval end: {sum, peak} go to a report memory and sum, peak are cleared.

The accumulator is a distributed-RAM memory of `m` words (sum 46/53 bits, short 32/38, peak 30/31) indexed by the
bin number, not a shift ring, so a frame with a missing or extra strobe cannot rotate bins into each other. The same
bin comes back every m >= 12 clocks and the write lands two clocks after the read, so there is no hazard.

After the interval's last bin is written (`done`), a sequencer walks the receiver slots in order, reads the report
memory and turns each into a word: 802.15.4 mean = sum >> L (saturated to 24 bits), peak >> 6; BLE: two sequential
integer square roots (16 clocks each), times round(4K · 1024) = 6745, >> 10, minus 8 (see the scale). Then
`log_encode` for both and a word with `valid`, held until `ready` takes it. About 5 clocks per 802.15.4 slot
and 40 per BLE slot plus the wait; a report drains in a few thousand clocks of an interval of 12.6 M.

`BandMon` holds both banks, the configuration register and the rail counter, and arbitrates the three word sources
into one held output (rail word first, then 802.15.4, then BLE). The word waits on `valid` until `ready`, so a top
level can take it only on clocks when it has nothing more urgent to send (in the reference design: no receiver
word and no MAC result word), and band words never delay anything else; when the output is saturated the report
simply waits.

Intervals: 802.15.4 2^20 frames x 12 clocks = 0.1049 s (9.5/s); BLE 2^19 x 30 clocks = 0.1311 s (7.6/s). Short
windows: 2^8 frames = 25.6 us (802.15.4), 2^7 = 32 us (BLE): long enough to average a symbol pattern, short enough
that one Wi-Fi frame or one BLE advertisement fills a window, so the peak is the level of the strongest burst rather
than of the whole interval.

## Ports and word format

`BandMon(zslots, bslots, zm=12, bm=30, zcfg=None, bcfg=None)`:

| Port | Dir | Width | |
|---|---|---|---|
| `zi`, `zq`, `zstb`, `zidx` | in | s16, s16, 1, range(zm) | 802.15.4 bank bin stream: i/q, any-bin strobe, bin number |
| `bi`, `bq`, `bstb`, `bidx` | in | s16, s16, 1, range(bm) | BLE bank bin stream |
| `adc_i`, `adc_q`, `adc_stb` | in | s12, s12, 1 | raw ADC samples, for the rail counter |
| `cmd`, `cmd_stb` | in | 32, 1 | configuration write (below) |
| `word`, `valid`, `ready` | out, out, in | 32, 1, 1 | one finished word, held until taken |

`zslots` and `bslots` are lists of `(bin, label)`: which bins to report, in report order, each with a 6-bit label
that is copied into its words. `zcfg`/`bcfg` override `short_log2` and `log2n` per bank (defaults below).

The word layout. The tag in [31:26] is the module constant `SRC_BAND` (56); it is there so the words can share a
tagged output stream with other sources, and a top level that does not want it can ignore those bits:

    [31:26] SRC_BAND (56)   [25:24] kind

    kind 0, one per slot per interval:
      [23:18] the slot's 6-bit label from zslots / bslots
      [17]    cut: the previous report had not drained when this interval ended (its remaining slots carry this
              interval's numbers; only when `ready` stays low for a whole interval)
      [16]    partial: first interval after reset or after L changed (it covered fewer frames)
      [15:8]  peak code: largest short-window mean in the interval
      [7:0]   mean code: mean over the interval

    kind 1, one per 802.15.4 interval, emitted just before its slots:
      [23:19] L of the 802.15.4 interval (log2 frames)
      [18:0]  ADC rail samples (|I| or |Q| >= 2047), scaled so that
              value / 49152 = fraction of the interval's 60 MS/s samples. (The interval holds 6 · 2^L samples; the
              value is (count << 13) >> L, saturated to 19 bits, which is count / (6 · 2^L) · 49152 for any L.)

Configuration: a `cmd_stb` with `cmd[31:24]` equal to the module constant `CMD_BAND` (0x14) loads `[4:0]`
802.15.4 L, `[12:8]` BLE L, `[16]` reports on; other values of `cmd[31:24]` are ignored, so the port can share a
command bus. Each L is clamped to [p, 22] (p = 8 / 7); power-up values 20 / 19, on. Accumulation runs
regardless of `[16]`; only the reports stop. Rates for other L: 802.15.4 (12 << L) / 120 MHz, BLE (30 << L) / 120 MHz; L = 8 gives a report every 26 us / 64 us, a fast
input for a gain loop (and 335 words/s become ~640k words/s: only for short experiments).

Word rate at the defaults, with 11 + 29 slots: 12 words / 0.105 s + 29 / 0.131 s = about 335 words/s.

## Scale: a band code means what a frame RSSI code means on the same channel

802.15.4. ZigbeeRx's RSSI (amaranth_ieee802154.rx) is log_encode(acc >> 6) with acc += x - (acc >> 6), latched after the SFD. For a steady
input that EMA is stable exactly at acc = 64x .. 64x + 63, so acc >> 6 = x; the band mean is sum(x) >> L = x. Same
input, same code. Worked: a tone of amplitude 1000 on the bank bus gives i² + q² = 10⁶, x = 15625, e = 13,
m = (15625 >> 10) & 7 = 7, code (13 - 2) · 8 + 7 = **95 from both**. Measured (against the receiver models) from amplitude 30
to 23000: equal at every level except 30, where the receiver reads 14 and the band 13 (the EMA's floor bias in the
linear zone). For noise both are the mean of x; the RSSI is one EMA sample, the band a 0.1 s mean.

BLE. The BLE receiver this was designed with (BleRx, not published) reports log_encode of an EMA (alpha 1/16) of its CORDIC magnitude: the input is shifted left by 2 and 12
CORDIC iterations multiply by K = 1.64676, so the magnitude is 4K · |z| = 6.587 |z|; the EMA, e += (mag - e) >> 4,
settles 0-15 LSBs under its input, 7.5 on average. The bank reports log_encode(round(4K · 1024) · isqrt(mean(i² + q²))
>> 10 - 8): the rms amplitude scaled the same way, less the EMA's bias. For a constant-envelope signal (GFSK, a
tone) rms amplitude = magnitude. Worked: amplitude 1000: 6745 · 1000 >> 10 = 6586, - 8 = 6578; e = 12,
m = (6578 >> 9) & 7 = 4, code (12 - 2) · 8 + 4 = **84**; the receiver model's EMA sits at 6579, also 84. Measured
from amplitude 7 to 30000: within 1 code everywhere, identical from 14 up. Below that (codes under ~25, the linear
zone) the receiver's EMA dynamics dominate (amplitude 3: receiver 14, band 11); the BLE bins' noise floor is
around code 40 on a real front end, so this never matters on air. For noise the band reads ~1.4 codes (1.05 dB) above the
receiver's mean magnitude: rms against mean of a Rayleigh magnitude, sqrt(pi/4).

A whole-design test (Verilator, channeliser and receivers, not shipped): a short 802.15.4 frame on ch 13 and an
advertisement on ch 38 with L = 10 / 8. Frame RSSI codes 115 and 94; band peak codes **115 and 94**, best interval means 115 and 94;
the neighbour slots read 20 and 49 (the 49 is the BLE bin at -1 MHz, next to the 2 MHz-wide advert, a 2x
oversampled bank's bins overlap). A 600-sample burst with I at the rail afterwards is counted exactly (600) in the
rail words, and lands, as DC does, in the -1 MHz BLE bin (its peak goes from 49 to 95).

Codes are relative (log digital power at the bank output). Converting to dBm needs a per-gain calibration of the
whole receive chain; that lives in the host, not here.

## Costs (Yosys 0.72 `synth_xilinx -family xc7`, estimates on an xc7k325t)

The block alone (full 11 + 29 slots): 6 DSP48E1, 0 RAMB, 66 RAM32M (distributed RAM, 264 LUTs), about 1,730 other
LUTs, 1,284 flip-flops. A complete design (channeliser front end, 40 receivers) with and without it:

| complete design, channeliser | LUT (logic) | LUTRAM (RAM32M) | FF | DSP48E1 | RAMB18 |
|---|---|---|---|---|---|
| without band power (`bandpower=False`) | 46,436 | 13 (+32 RAM64M) | 51,708 | 67 | 77 |
| with band power (default) | 48,154 | 79 (+32 RAM64M) | 53,003 | 73 | 77 |
| delta | **+1,718** | **+66 (264 LUTs)** | **+1,295** | **+6** | **0** |

So about +2,000 LUTs all in (+4%), six DSPs (two squares per bank and two constant multiplies in the BLE
sequencer) and no block RAM. Vivado's LUT counts for the same design came out well below Yosys's; expect the delta to shrink similarly.

Timing: the widest single-clock paths are the 53-bit sum add (stage 4) and the 31-bit compare-and-select into the
memory write (stage 5), both registered on each side; the sequencer's 53-bit variable shift and the log encoders run
at leisure but are still single-cycle paths. The complete design with this block closed timing at 120 MHz in Vivado.

## How it feeds AGC later

What a gain loop needs is here at 10 Hz: the clip rate (rail word) and, per channel, the strongest-burst level (peak)
and the background (mean). Two loops are possible:
- Host: read the rail fraction and the peaks, and step the RX gain to keep rails under a target (say 0.1%) while
  keeping the weakest wanted channel's mean above the noise floor. The report interval is the loop's sample time;
  L = 12-14 makes it 2-30 ms.
- Gateware: the rail counter and the per-bin peaks are already in the fabric; a fast loop (AD9361 gain via SPI or
  the CTRL_IN pins) can use them directly with L near 8. Not built.
What such a loop is up against, measured on one AD9361 board: a strong nearby Wi-Fi access point clipped the ADC a
few % of the time at a gain where weak 802.15.4 frames still decoded, and every dB of gain was a dB of sensitivity.
The band words let that trade be watched continuously instead of in short snapshots.

## Integration

- The banks must provide, registered with their shared i/q bus, `stb` (any bin strobe) and `bin` (which bin).
- `BandMon(zslots, bslots, ...)` takes the slot tables (bin, label) of both banks; `valid`/`ready` hand the held
  word on; `cmd`/`cmd_stb` carry the configuration word.
- If another block also fills idle clocks of the same output, give it priority over `ready`: band words are the
  most deferrable.

## Limitations and open questions

- Codes are relative; dBm needs a calibration of the whole receive chain per gain setting, outside this block.
- The BLE scale is matched to a particular BLE receiver's RSSI (CORDIC gain and EMA bias, constants in
  `bandpower.py`) that is not published with this package. For another BLE receiver, change `MAG_SCALE` and
  `EMA_BIAS` or ignore the match.
- No gain loop is built; the section above is a plan.
