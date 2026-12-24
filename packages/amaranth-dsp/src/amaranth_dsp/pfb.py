"""Two-times oversampled polyphase filter bank (the filter and commutator half of a PFB channeliser).

`Pfb(m, taps)` takes one complex sample per strobe (60 MS/s, strobe every second clock at 120 MHz) and
emits, every D = m/2 input samples, a frame of m complex samples, one per clock, back to back, with `sof` on
slot 0.  A forward m-point DFT of each frame (amaranth_dsp.fft, bins in natural order) gives, in bin k,

    y_k[f] = sum_n h[f*D - n] * x[n] * exp(-2j*pi*k*n/m)

i.e. exactly "mix bin k's centre (k*fs/m, taken mod fs) down to 0 Hz, filter with the prototype h, keep every
D-th sample", with the phase referenced to the absolute input sample count since reset.  No rotation or sign
fix is left for the FFT side.  See docs/PFB_NOTES.md for the derivation; in short:

    branch r:  v_r[f] = sum_p h[p*m + r] * x[f*D - r - p*m]          (r = 0..m-1, p = 0..T-1)
    slot j:    frame_f[j] = v_{(s_f - j) mod m},   s_f = 0 for even f, m/2 for odd f

The reversed order (s - j) makes a forward DFT produce +k*fs/m in bin k; the m/2 circular shift on odd frames
is the usual 2x-oversampling correction: it multiplies bin k by (-1)^k, which cancels the (-1)^(k*f) that the
D = m/2 hop otherwise leaves on odd bins.

Arithmetic: T = len(taps)/m real coefficients per branch, one multiplier per tap per rail (2T multipliers);
the delay line is T copies of a block RAM (one read per tap per clock); every multiply and every adder-tree
level is registered.  Output = round(sum / 2**shift), shift = coef_frac + in_width - out_width, and the
constructor proves the result cannot overflow out_width, so there is no saturation logic.

Requirement: input strobes exactly every 2 clocks (m clocks per D samples).  The frame engine restarts on
every D-th sample; a late or early strobe would shorten or stretch one frame, never misalign the next.
"""
import math

import numpy as np
from scipy import signal

from amaranth import *
from amaranth.lib import wiring, memory
from amaranth.lib.wiring import In, Out

from amaranth_dsp.ddc import FS_MHZ

COEF_WIDTH = 18
COEF_FRAC = 17

# kind: (m, taps per branch, passband edge MHz, stopband edge MHz, stopband weight)
BANKS = {
    "zigbee": (12, 8, 1.1, 3.4, 30),     # 5 MHz bins, 10 MS/s out; same band edges as Ddc's 802.15.4 filter
    "ble": (30, 10, 0.55, 1.35, 30),     # 2 MHz bins, 4 MS/s out; same band edges as Ddc's BLE filter
}


def design_prototype(kind):
    """Prototype low-pass for one bank, as signed COEF_WIDTH-bit integers with COEF_FRAC fraction bits.

    Equiripple, length T*m at 60 MS/s.  Scaled so the DC gain is m/2: each polyphase branch then has a DC
    gain of about 1/2, and the worst-case branch gain sum|h_r| stays below 1, so a full-scale 16-bit input
    can never overflow a 16-bit branch output.  The FFT's sum over m branches brings a bin-centre tone back
    to (m/2) times its input amplitude.
    """
    m, t, fp, fs_, wt = BANKS[kind]
    h = signal.remez(t * m, [0, fp, fs_, FS_MHZ / 2], [1, 0], weight=[1, wt], fs=FS_MHZ,
                     maxiter=200, grid_density=32)
    h = h / h.sum() * (m / 2)
    taps = [int(round(x * (1 << COEF_FRAC))) for x in h]
    assert max(abs(c) for c in taps) < 1 << (COEF_WIDTH - 1)
    return m, taps


def bin_for_offset(offset_mhz, m):
    """FFT bin carrying a channel at `offset_mhz` from the LO, after the -1 MHz pre-mix."""
    f = int(offset_mhz) - 1
    spacing = FS_MHZ // m
    assert f % spacing == 0, (offset_mhz, m)
    return (f // spacing) % m


def branch_gain_bound(taps, m):
    """Largest sum_p |h[p*m + r]| over branches r, in coefficient units."""
    t = len(taps) // m
    return int(np.abs(np.array(taps, dtype=np.int64).reshape(t, m)).sum(0).max())


class Pfb(wiring.Component):
    def __init__(self, m, taps, oversample=2, in_width=16, out_width=16, coef_frac=COEF_FRAC, *,
                 stb_max_fanout=None):
        # stb_max_fanout: a MAX_FANOUT synthesis attribute (Vivado) on the output strobe's register. The strobe is
        # what a following Fft uses as its clock enable, one net to every register and DSP of the FFT (2458 loads
        # for the 64-bin bank); with the attribute, synthesis replicates the register. None (default): no attribute.
        assert stb_max_fanout is None or stb_max_fanout >= 1
        self.stb_max_fanout = stb_max_fanout
        assert oversample == 2, "only the 2x-oversampled bank is implemented"
        assert m % 2 == 0 and len(taps) % m == 0
        assert max(abs(c) for c in taps) < 1 << (COEF_WIDTH - 1)
        self.m = m
        self.d = m // oversample
        self.t = len(taps) // m
        self.taps = list(taps)
        self.in_width = in_width
        self.out_width = out_width
        self.shift = coef_frac + in_width - out_width
        assert self.shift >= 1
        # No overflow possible: |x| <= 2^(in-1) on each rail, so |branch| <= bound * 2^(in-1) / 2^coef_frac.
        worst = (branch_gain_bound(taps, m) << (in_width - 1)) + (1 << (self.shift - 1))
        assert worst >> self.shift < (1 << (out_width - 1)), "taps too large for out_width"
        # Delay line: frame f reads x[f*D - (T*m - 1)] .. x[f*D] while D newer samples are written.
        self.depth = 1 << (self.t * m + self.d).bit_length()
        self.tree_levels = math.ceil(math.log2(self.t)) if self.t > 1 else 0
        # Clocks from the strobe of input sample f*D to the output strobe of slot 0 of frame f.
        self.latency = 3 + 5 + self.tree_levels
        super().__init__({
            "i_in": In(signed(in_width)), "q_in": In(signed(in_width)), "stb_in": In(1),
            "i": Out(signed(out_width)), "q": Out(signed(out_width)), "stb": Out(1), "sof": Out(1),
        })

    def elaborate(self, platform):
        mod = Module()
        m, d, t = self.m, self.d, self.t
        iw = self.in_width
        abits = self.depth.bit_length() - 1

        # ---- input side: write pointer and frame trigger on every D-th sample (samples 0, D, 2D, ...) ---
        wptr = Signal(abits)
        phase = Signal(range(d))
        trig = Signal(); base = Signal(abits)
        mod.d.sync += trig.eq(0)
        with mod.If(self.stb_in):
            mod.d.sync += [wptr.eq(wptr + 1), phase.eq(Mux(phase == d - 1, 0, phase + 1))]
            with mod.If(phase == 0):
                mod.d.sync += [trig.eq(1), base.eq(wptr)]

        # ---- frame engine: m clocks per frame; branch counter r runs s, s-1, ... (mod m) -----------------
        # The frame keeps its own copy of the base address: `base` moves on during the frame's last clock.
        r = Signal(range(m)); j = Signal(range(m)); run = Signal(); odd = Signal(init=1); fbase = Signal(abits)
        with mod.If(trig):
            mod.d.sync += [odd.eq(~odd), r.eq(Mux(odd, 0, m // 2)), j.eq(0), run.eq(1), fbase.eq(base)]
        with mod.Elif(run):
            mod.d.sync += [r.eq(Mux(r == 0, m - 1, r - 1)), j.eq(j + 1)]
            with mod.If(j == m - 1):
                mod.d.sync += run.eq(0)

        # Stage A: base - r, registered (the per-tap constant offsets are subtracted at the RAM address).
        va = Signal(); sofa = Signal(); ra = Signal(range(m)); ba = Signal(abits)
        mod.d.sync += [va.eq(run), sofa.eq(run & (j == 0)), ra.eq(r), ba.eq(fbase - r)]

        # Stage B: RAM address and coefficient ROM; RAM data and coefficients appear registered at stage C.
        # Stage C -> D: a second register on the RAM data (BRAM output register) and on the coefficient.
        xs_i, xs_q, cs = [], [], []
        for p in range(t):
            mem = memory.Memory(shape=2 * iw, depth=self.depth, init=[])
            mod.submodules[f"dl{p}"] = mem
            wr = mem.write_port()
            rd = mem.read_port(domain="sync")
            mod.d.comb += [
                wr.addr.eq(wptr), wr.data.eq(Cat(self.i_in, self.q_in)), wr.en.eq(self.stb_in),
                rd.addr.eq(ba - p * m), rd.en.eq(1),
            ]
            rom = Array(Const(self.taps[p * m + k], signed(COEF_WIDTH)) for k in range(m))
            c_b = Signal(signed(COEF_WIDTH), name=f"cb{p}")
            c_c = Signal(signed(COEF_WIDTH), name=f"cc{p}")
            x_i = Signal(signed(iw), name=f"xi{p}"); x_q = Signal(signed(iw), name=f"xq{p}")
            mod.d.sync += [c_b.eq(rom[ra]), c_c.eq(c_b), x_i.eq(rd.data[:iw]), x_q.eq(rd.data[iw:])]
            xs_i.append(x_i); xs_q.append(x_q); cs.append(c_c)

        # Stage E: multiply (DSP M register); stage F: product register again (DSP P register).
        pw = iw + COEF_WIDTH
        prods_i, prods_q = [], []
        for p in range(t):
            pm_i = Signal(signed(pw), name=f"pmi{p}"); pm_q = Signal(signed(pw), name=f"pmq{p}")
            pp_i = Signal(signed(pw), name=f"ppi{p}"); pp_q = Signal(signed(pw), name=f"ppq{p}")
            mod.d.sync += [pm_i.eq(xs_i[p] * cs[p]), pm_q.eq(xs_q[p] * cs[p]), pp_i.eq(pm_i), pp_q.eq(pm_q)]
            prods_i.append(pp_i); prods_q.append(pp_q)

        # Adder tree, one register per level.
        sw = pw + math.ceil(math.log2(t)) if t > 1 else pw

        def tree(xs, tag):
            level = 0
            while len(xs) > 1:
                nxt = []
                for n in range(0, len(xs), 2):
                    s = Signal(signed(sw), name=f"add_{tag}{level}_{n // 2}")
                    mod.d.sync += s.eq(xs[n] + xs[n + 1] if n + 1 < len(xs) else xs[n])
                    nxt.append(s)
                xs = nxt
                level += 1
            return xs[0], level

        acc_i, levels = tree(prods_i, "i")
        acc_q, _ = tree(prods_q, "q")

        # Round to out_width (no overflow possible, see __init__).
        half = 1 << (self.shift - 1)
        mod.d.sync += [self.i.eq((acc_i + half) >> self.shift), self.q.eq((acc_q + half) >> self.shift)]

        # Valid and start-of-frame, delayed to match stage A: RAM read 1, data register 1, multiply 1,
        # product register 1, tree levels, round 1.
        assert levels == self.tree_levels
        v, s = va, sofa
        for n in range(5 + levels):
            attrs = {"max_fanout": self.stb_max_fanout} if self.stb_max_fanout and n == 4 + levels else {}
            v2 = Signal(name=f"v_d{n}", attrs=attrs); s2 = Signal(name=f"sof_d{n}")
            mod.d.sync += [v2.eq(v), s2.eq(s)]
            v, s = v2, s2
        mod.d.comb += [self.stb.eq(v), self.sof.eq(s)]
        return mod


def pfb_model(i, q, m, taps, in_width=16, out_width=16, coef_frac=COEF_FRAC):
    """Bit-exact model of `Pfb`: returns an (nframes, m) complex128 array of integer-valued frames, slot
    order as emitted, one frame for every input sample index f*D < len(i)."""
    i = np.asarray(i, dtype=np.int64); q = np.asarray(q, dtype=np.int64)
    d = m // 2
    t = len(taps) // m
    shift = coef_frac + in_width - out_width
    h = np.array(taps, dtype=np.int64).reshape(t, m)                       # h[p, r] = taps[p*m + r]
    pad = t * m
    xi = np.concatenate([np.zeros(pad, np.int64), i]); xq = np.concatenate([np.zeros(pad, np.int64), q])
    nf = (len(i) - 1) // d + 1
    f = np.arange(nf)[:, None, None]
    rr = np.arange(m)[None, :, None]
    pp = np.arange(t)[None, None, :]
    idx = f * d - rr - pp * m + pad                                         # (nf, m, t)
    half = 1 << (shift - 1)
    vi = (((xi[idx] * h.T[None]).sum(-1)) + half) >> shift                  # h.T[r, p]
    vq = (((xq[idx] * h.T[None]).sum(-1)) + half) >> shift
    s = (np.arange(nf) % 2) * (m // 2)
    slot = (s[:, None] - np.arange(m)[None, :]) % m                         # branch carried by slot j
    vi = np.take_along_axis(vi, slot, 1); vq = np.take_along_axis(vq, slot, 1)
    return vi + 1j * vq


def bank_model(i12, q12, kind):
    """Pre-mix and polyphase-filter 12-bit input for one bank; returns (frames, bins) where bins is the
    numpy FFT of every frame (what an exact FFT block would produce, before any width handling)."""
    from amaranth_dsp.premix import premix_model
    m, taps = design_prototype(kind)
    pi, pq = premix_model(i12, q12)
    frames = pfb_model(pi, pq, m, taps)
    return frames, np.fft.fft(frames, axis=1)
