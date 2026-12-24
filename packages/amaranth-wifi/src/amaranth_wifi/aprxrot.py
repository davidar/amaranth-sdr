"""The arithmetic units of WifiApRx(rotator="mult") (APRX_NOTES "Build options"): the pipelined CORDIC replaced by
three smaller units, each doing one of the jobs the CORDIC did for everyone.

  * TableRotator: rotation of the pilots and the 48 data values by a phase, (x + jy) e^{jz}, as a complex multiply
    with a sine/cosine table in block RAM (1024 x 36 bits: one RAMB36) and four DSP products. The table holds
    round(K 2^16 cos), round(K 2^16 sin) with K the CORDIC gain, so the output has the CORDIC's scale and the
    demapper's thresholds (aprx_fixed.C16, C64) stay as they are. The phase is rounded to 10 bits: the largest phase
    error is 2 pi / 2048 (0.18 degrees), an error vector 50 dB below the signal.
  * SerialCordic: angles (coarse CFO, fine CFO, the pilot sum), one CORDIC iteration per clock. Three angles per
    candidate and one per symbol need no pipeline; the result is bit for bit the pipelined CORDIC's (cordic_golden
    vectoring, 20 iterations), in the same 21 clocks.
  * MagApprox: the correlation magnitudes (288 per candidate, one per clock) and, in csi mode, the 52 |H| for the
    report's mean: max(L, L - L/8 + S/2) with L, S the larger and smaller of |x|, |y|. Within -3.0 % / +0.8 % of
    |x + jy| (mean gain 0.9938), shifts and adds only. The magnitudes only pick the argmax of the LTF timing pairs
    and feed a log2 mean, so neither needs the CORDIC's precision.

aprx_fixed.rot_table, aprx_fixed.mag_approx and fx.cordic are the bit-exact models.
"""
import math

from amaranth import *
from amaranth.lib import wiring, memory
from amaranth.lib.wiring import In, Out

from amaranth_dsp.cordic import atan_table, HALF, PHASE

from . import aprx_fixed as ax


class TableRotator(wiring.Component):
    """x_in, y_in signed(in_width), z_in (32-bit phase), stb_in, tag_in -> x, y = K (x + jy) e^{jz} (floor of
    >> 16), stb, tag after `latency` = 3 clocks; one sample per clock. Output width in_width + 3, as Cordic."""

    latency = 3

    def __init__(self, in_width=29, tag_width=7):
        self.in_width, self.tag_width = in_width, tag_width
        self.width = in_width + 3
        super().__init__({
            "x_in": In(signed(in_width)), "y_in": In(signed(in_width)), "z_in": In(PHASE), "stb_in": In(1),
            "tag_in": In(tag_width),
            "x": Out(signed(self.width)), "y": Out(signed(self.width)), "stb": Out(1), "tag": Out(tag_width),
        })

    def elaborate(self, platform):
        m = Module()
        TW = ax.ROT_TW
        init = [(c & ((1 << TW) - 1)) | ((s & ((1 << TW) - 1)) << TW) for c, s in zip(ax.ROT_COS, ax.ROT_SIN)]
        m.submodules.tab = tab = memory.Memory(shape=2 * TW, depth=ax.ROT_N, init=init)
        rd = tab.read_port()
        IW = self.in_width
        idx = (self.z_in + (1 << (PHASE - ax.ROT_BITS - 1)))[PHASE - ax.ROT_BITS:PHASE]
        m.d.comb += rd.addr.eq(idx)
        x1 = Signal(signed(IW)); y1 = Signal(signed(IW)); v1 = Signal(); t1 = Signal(self.tag_width)
        m.d.sync += [x1.eq(self.x_in), y1.eq(self.y_in), v1.eq(self.stb_in), t1.eq(self.tag_in)]
        c = rd.data[:TW].as_signed(); s = rd.data[TW:].as_signed()
        pw = IW + TW
        xc = Signal(signed(pw)); ys = Signal(signed(pw)); xs = Signal(signed(pw)); yc = Signal(signed(pw))
        v2 = Signal(); t2 = Signal(self.tag_width)
        m.d.sync += [xc.eq(x1 * c), ys.eq(y1 * s), xs.eq(x1 * s), yc.eq(y1 * c), v2.eq(v1), t2.eq(t1)]
        xo = Signal(signed(self.width)); yo = Signal(signed(self.width)); v3 = Signal(); t3 = Signal(self.tag_width)
        m.d.sync += [xo.eq((xc - ys) >> ax.ROT_SH), yo.eq((xs + yc) >> ax.ROT_SH), v3.eq(v2), t3.eq(t2)]
        m.d.comb += [self.x.eq(xo), self.y.eq(yo), self.stb.eq(v3), self.tag.eq(t3)]
        return m


class SerialCordic(wiring.Component):
    """Vectoring CORDIC, one iteration per clock: x_in, y_in signed(in_width), z_in, stb_in, tag_in -> x = K |x + jy|,
    y, z = z_in + angle, stb, tag, `iters` + 1 clocks after stb_in, bit-exact to amaranth_dsp Cordic(iters, in_width)
    in vectoring mode. Busy for those clocks: a stb_in while busy is ignored (the caller never issues one)."""

    def __init__(self, iters=20, in_width=31, tag_width=7):
        self.iters, self.in_width, self.tag_width = iters, in_width, tag_width
        self.width = in_width + 3
        super().__init__({
            "x_in": In(signed(in_width)), "y_in": In(signed(in_width)), "z_in": In(PHASE), "stb_in": In(1),
            "tag_in": In(tag_width),
            "x": Out(signed(self.width)), "y": Out(signed(self.width)), "z": Out(PHASE), "stb": Out(1),
            "tag": Out(tag_width), "busy": Out(1),
        })

    def elaborate(self, platform):
        m = Module()
        W = self.width
        x = Signal(signed(W)); y = Signal(signed(W)); z = Signal(PHASE); tag = Signal(self.tag_width)
        i = Signal(range(self.iters + 1)); run = Signal(); done = Signal()
        at = Array(C(a, PHASE) for a in atan_table(self.iters))
        m.d.sync += done.eq(0)
        with m.If(self.stb_in & ~run):
            with m.If(self.x_in < 0):
                m.d.sync += [x.eq(-self.x_in), y.eq(-self.y_in), z.eq(self.z_in + HALF)]
            with m.Else():
                m.d.sync += [x.eq(self.x_in), y.eq(self.y_in), z.eq(self.z_in)]
            m.d.sync += [tag.eq(self.tag_in), i.eq(0), run.eq(1)]
        with m.Elif(run):
            xs = Signal(signed(W)); ys = Signal(signed(W))
            m.d.comb += [xs.eq(x >> i), ys.eq(y >> i)]
            with m.If(y[W - 1]):
                m.d.sync += [x.eq(x - ys), y.eq(y + xs), z.eq(z - at[i])]
            with m.Else():
                m.d.sync += [x.eq(x + ys), y.eq(y - xs), z.eq(z + at[i])]
            m.d.sync += i.eq(i + 1)
            with m.If(i == self.iters - 1):
                m.d.sync += [run.eq(0), done.eq(1)]
        m.d.comb += [self.x.eq(x), self.y.eq(y), self.z.eq(z), self.tag.eq(tag), self.stb.eq(done),
                     self.busy.eq(run)]
        return m


class MagApprox(wiring.Component):
    """x_in, y_in signed(in_width), stb_in, tag_in -> x = max(L, L - (L >> 3) + (S >> 1)) (L, S = larger, smaller
    of |x_in|, |y_in|), stb, tag after 2 clocks; one sample per clock (aprx_fixed.mag_approx)."""

    def __init__(self, in_width=31, tag_width=7, out_width=34):
        self.in_width, self.tag_width = in_width, tag_width
        super().__init__({
            "x_in": In(signed(in_width)), "y_in": In(signed(in_width)), "stb_in": In(1), "tag_in": In(tag_width),
            "x": Out(signed(out_width)), "stb": Out(1), "tag": Out(tag_width),
        })

    def elaborate(self, platform):
        m = Module()
        IW = self.in_width
        ax_ = Mux(self.x_in < 0, -self.x_in, self.x_in)[:IW]
        ay_ = Mux(self.y_in < 0, -self.y_in, self.y_in)[:IW]
        L = Signal(IW); S = Signal(IW); v1 = Signal(); t1 = Signal(self.tag_width)
        m.d.sync += [L.eq(Mux(ax_ > ay_, ax_, ay_)), S.eq(Mux(ax_ > ay_, ay_, ax_)), v1.eq(self.stb_in),
                     t1.eq(self.tag_in)]
        a = Signal(IW + 1)
        m.d.comb += a.eq(L - (L >> 3) + (S >> 1))
        mo = Signal(IW + 1); v2 = Signal(); t2 = Signal(self.tag_width)
        m.d.sync += [mo.eq(Mux(a > L, a, L)), v2.eq(v1), t2.eq(t1)]
        m.d.comb += [self.x.eq(mo), self.stb.eq(v2), self.tag.eq(t2)]
        return m
