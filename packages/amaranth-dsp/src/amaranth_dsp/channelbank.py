"""ChannelBank: one polyphase channeliser bank, `Pfb` + `Fft` + a demultiplexer, ready to feed one receiver per bin.

    16-bit stream (after Premix) -> Pfb(m) -> Fft(m) -> >> shift, saturate -> shared i/q bus + one strobe per bin

The output is one registered 16-bit i/q bus plus a one-hot strobe per bin (`sel[k]`): bin k's strobe is high for one
clock every m clocks while the bus holds bin k's sample. A receiver latches i/q only on its own strobe, so one bus
serves all m receivers and no per-bin storage is needed. `stb` (any bin) and `bin` (which one) are there for a
per-bin consumer such as `amaranth_dsp.bandpower.BankPower`.

Input requirement (inherited from `Pfb`): one input strobe exactly every second clock. The FFT input is then a
gapless stream with a frame start every m clocks, and every bin strobe is exactly m clocks after the previous strobe
of the same bin (m = 12: 10 MS/s per bin; m = 30: 4 MS/s per bin at 60 MS/s in).

Levels: a bin-centre tone of amplitude A at the bank input comes out at A * m/2 / 2^shift (the prototype's DC gain
is m/2, see `pfb.design_prototype`). The default shifts, 3 for the 12-bin "zigbee" bank and 4 for the 30-bin "ble"
bank, give 6.0 and 7.5 from a 12-bit input through `Premix` (x 8), close to the gains of the matching `Ddc`s
(about 5.1 and 6.2) so receivers designed for the `Ddc` see the same levels. The scaled value is floored (an
arithmetic shift) and saturated to `out_width` bits.

Latency: `latency` clocks from the input strobe of sample f*D (D = m/2) to bin 0 of frame f on the output; bin k
comes k clocks later. `channelbank_model` is a bit-exact numpy model.
"""
import numpy as np

from amaranth import *
from amaranth.lib import wiring
from amaranth.lib.wiring import In, Out

from amaranth_dsp.pfb import Pfb, design_prototype, bin_for_offset, pfb_model
from amaranth_dsp.fft import Fft, fft_golden

SCALE_SHIFT = {"zigbee": 3, "ble": 4}           # default output shift per bank kind (pfb.BANKS)
KIND_M = {"zigbee": 12, "ble": 30}


def bins_for(offsets, kind):
    """Bin of every channel offset (MHz from the LO, before the -1 MHz pre-mix), checking that no two share a bin."""
    m = KIND_M[kind]
    bins = [bin_for_offset(off, m) for off in offsets]
    assert len(set(bins)) == len(bins), f"two {kind} slots map to the same bin: {list(zip(offsets, bins))}"
    return bins


def saturate(x, width):
    hi, lo = (1 << (width - 1)) - 1, -(1 << (width - 1))
    return Mux(x > hi, hi, Mux(x < lo, lo, x))


class ChannelBank(wiring.Component):
    """Pfb + Fft + demux for one channel grid. Input: a 16-bit complex stream, one sample every second clock.

    kind:      "zigbee" (12 bins of 5 MHz) or "ble" (30 bins of 2 MHz): the prototype from `pfb.design_prototype`
               and the default shift. Or give `m` and `taps` for any other prototype (then `shift` is required).
    shift:     right shift from the FFT output to the bus (default SCALE_SHIFT[kind]).
    out_width: width of the i/q bus.
    """

    def __init__(self, kind=None, out_width=16, *, m=None, taps=None, shift=None, stb_max_fanout=None):
        if kind is not None:
            assert m is None and taps is None, "give either kind or m + taps"
            m, taps = design_prototype(kind)
            if shift is None:
                shift = SCALE_SHIFT[kind]
        assert m is not None and taps is not None and shift is not None, "m, taps and shift are needed without kind"
        self.kind = kind
        self.m, self.taps = m, list(taps)
        self.shift = shift
        self.out_width = out_width
        # stb_max_fanout: Pfb's option (MAX_FANOUT on the strobe that clock-enables the whole FFT); None = none
        self.pfb = Pfb(self.m, self.taps, stb_max_fanout=stb_max_fanout)
        self.fft = Fft(self.m, 16)
        # Clocks from the input strobe of sample f*D to the strobe of bin 0 of frame f: Pfb, Fft, then one register
        # (scale/saturate/demux). Add k for bin k.
        self.latency = self.pfb.latency + self.fft.latency + 1
        super().__init__({
            "i_in": In(signed(16)), "q_in": In(signed(16)), "stb_in": In(1),
            "i": Out(signed(out_width)), "q": Out(signed(out_width)), "sel": Out(self.m),
            "stb": Out(1), "bin": Out(range(self.m)),        # any bin strobe, and which bin (for the band power)
        })

    def elaborate(self, platform):
        m = Module()
        mm = self.m
        m.submodules.pfb = pfb = self.pfb
        m.submodules.fft = fft = self.fft
        m.d.comb += [
            pfb.i_in.eq(self.i_in), pfb.q_in.eq(self.q_in), pfb.stb_in.eq(self.stb_in),
            # pfb.stb is a register; with a regular input strobe it is high on every clock once the first
            # frame is out, so the FFT's clock enable is a plain register (Vivado can replicate it, but on a congested
            # design it may leave all of the FFT's loads on one flop: stb_max_fanout asks synthesis to replicate it).
            fft.i_in.eq(pfb.i), fft.q_in.eq(pfb.q), fft.stb_in.eq(pfb.stb), fft.sof_in.eq(pfb.sof),
        ]
        # Bin counter: the bin carried by the FFT output this clock; sof_out forces 0.
        cnt = Signal(range(mm))
        cur = Signal(range(mm))
        m.d.comb += cur.eq(Mux(fft.sof_out, 0, cnt))
        with m.If(fft.stb_out):
            m.d.sync += cnt.eq(Mux(cur == mm - 1, 0, cur + 1))
        # One register stage: scale, saturate, one-hot bin strobe.
        m.d.sync += [
            self.i.eq(saturate(fft.i_out >> self.shift, self.out_width)),
            self.q.eq(saturate(fft.q_out >> self.shift, self.out_width)),
        ]
        for k in range(mm):
            m.d.sync += self.sel[k].eq(fft.stb_out & (cur == k))
        m.d.sync += [self.stb.eq(fft.stb_out), self.bin.eq(cur)]
        return m


def channelbank_model(i16, q16, kind=None, out_width=16, *, m=None, taps=None, shift=None):
    """Bit-exact model of ChannelBank: 16-bit input samples (one per strobe) -> (nframes, m) complex array of the bus
    values, frame f bin k = what the bus carries on bin k's strobe for frame f (the frame whose newest input sample
    is f*m/2, as `pfb_model`)."""
    if kind is not None:
        m, taps = design_prototype(kind)
        shift = SCALE_SHIFT[kind] if shift is None else shift
    lo, hi = -(1 << (out_width - 1)), (1 << (out_width - 1)) - 1
    frames = pfb_model(i16, q16, m, taps)
    out = np.empty(frames.shape, dtype=np.complex128)
    for f, fr in enumerate(frames):
        for k, (bi, bq) in enumerate(fft_golden(list(fr), 16)):
            out[f, k] = complex(min(max(bi >> shift, lo), hi), min(max(bq >> shift, lo), hi))
    return out
