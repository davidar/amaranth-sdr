"""Two-chain "composite ADC" splice: one receive stream with the range of two chains at different gains.

Chain A runs at high gain (weak signals), chain B 20-30 dB lower (strong ones never clip it). Both share the LO, so
both see the same band. Wherever A is near the rails, the combiner outputs B times a complex ratio k ~ A/B instead
of A; k is tracked from the samples themselves while A is clean.

Two placements, one core:

  after a channeliser (two antennas, no splitter):
      A -> channel bank --\\
                           Combiner(m bins): per bin k = sum(A B*) / sum(|B|^2), held while A is hot
      B -> channel bank --/        -> one set of receivers
      The antennas differ, so A/B varies with frequency, but only on a scale of several MHz: one k per bin
      (2-5 MHz wide) captures it. The rail flag is common to all bins (clipping corrupts every bin): RailGuard
      widens it by the bank's filter span plus a guard for the converter's own filters and delays it to the
      bank's output.

  before it (SplicePre, both chains on one antenna): one k for the whole band, the splice on the raw samples;
      Combiner(nbins=1) with a look-ahead delay on the data for the guard.

Blocks:
  RailGuard  flag widening (lead + trail samples around every hot sample) and the delay to the consumer.
  Combiner   the per-bin ratio tracker (one complex MAC per clock, exponential forgetting, accumulators in
             distributed RAM, a shared sequential divider that refreshes k round-robin) and the selector.
  SplicePre  the wrapper for raw samples (look-ahead delay + RailGuard + Combiner(1)).
  FrameMeta  per receiver: was its frame spliced, and the peak level of its bin on each chain.

`CombinerModel` / `combiner_model`, `railguard_model` and `framemeta_model` are clock-level, bit-exact Python models.
"""
from amaranth import *
from amaranth.lib import wiring, memory
from amaranth.lib.wiring import In, Out
from amaranth.lib.data import ArrayLayout

KINT, KFRAC = 8, 9         # k: signed, |k| < 2^KINT, KFRAC fraction bits -> 18 bits (one DSP48 B port)
KW = KINT + KFRAC + 1
FMAX = 12                  # largest forgetting shift (time constant 2^f samples per bin)
PIPE = 5                   # Combiner: clocks from an input strobe to the output strobe of the same sample
CHIP_GUARD = 40            # default look-ahead: the span of an AD9361's decimation FIRs around a rail hit, in samples
THRESH_DEFAULT = 1450      # |I| or |Q| >= this is hot: -3 dBFS of the 12-bit ADC


def acc_width(in_width, fmax=FMAX):
    """Width of the signed accumulators: products of two in_width numbers summed over 2^fmax samples."""
    return 2 * in_width + 1 + fmax + 1


def _sat(x, width):
    hi, lo = (1 << (width - 1)) - 1, -(1 << (width - 1))
    return Mux(x > hi, hi, Mux(x < lo, lo, x))


def _bits(n):
    return max(1, (n - 1).bit_length())


class RailGuard(wiring.Component):
    """Widened, delayed rail flag for one consumer.

    Inputs at the sample strobe `stb` (every second clock): `hot` = this sample is near the rails. Register `w`
    after sample s is OR(hot[s - N .. s]), N = lead + trail. `flag` = `w` delayed by d = lat - 1 - 2*lead clocks.

    `lat` = clocks from the strobe of a sample s to the clock where the consumer wants the flag for the output
    built from inputs up to s (after a channeliser: its latency, at the bank's bin-0 strobe; lat odd, as the
    strobe comes every second clock). Then that output is flagged iff some hot sample lies in [s - trail,
    s + lead]. lead is clamped to (lat - 1) // 2: the flag can only look ahead as far as the consumer's own
    latency allows.
    """

    def __init__(self, lat, trail_bits=12, lead_bits=8):
        assert lat >= 1
        self.lat = lat
        self.lead_max = (lat - 1) // 2
        self.ndl = lat                             # taps 0 .. lat-1
        super().__init__({
            "stb": In(1), "hot": In(1), "lead": In(lead_bits), "trail": In(trail_bits),
            "flag": Out(1), "w": Out(1), "lead_eff": Out(lead_bits),
        })

    def elaborate(self, platform):
        m = Module()
        lw = len(self.lead)
        m.d.comb += self.lead_eff.eq(Mux(self.lead > self.lead_max, self.lead_max, self.lead))
        n = Signal(len(self.trail) + 1)
        m.d.comb += n.eq(self.lead_eff + self.trail)
        cnt = Signal(len(n))
        with m.If(self.stb):
            with m.If(self.hot):
                m.d.sync += [cnt.eq(n), self.w.eq(1)]
            with m.Elif(cnt != 0):
                m.d.sync += [cnt.eq(cnt - 1), self.w.eq(1)]
            with m.Else():
                m.d.sync += self.w.eq(0)
        dl = Signal(self.ndl - 1)                  # dl[j-1] = w delayed j clocks
        if self.ndl > 1:
            m.d.sync += dl.eq(Cat(self.w, dl[:-1]) if self.ndl > 2 else self.w)
        full = Cat(self.w, dl)
        d = Signal(range(self.ndl))
        m.d.comb += d.eq(self.lat - 1 - 2 * self.lead_eff)
        m.d.comb += self.flag.eq(full.bit_select(d, 1))
        return m


def railguard_model(stb, hot, lat, lead, trail):
    """Clock-level model of RailGuard: per-clock arrays in, per-clock flag out (config held constant)."""
    lead = min(lead, (lat - 1) // 2)
    n = lead + trail
    d = lat - 1 - 2 * lead
    cnt, w = 0, 0
    ws, flag = [], []
    for s, h in zip(stb, hot):
        ws.append(w)                               # value during this clock
        if s:
            if h:
                cnt, w = n, 1
            elif cnt:
                cnt, w = cnt - 1, 1
            else:
                w = 0
    for t in range(len(ws)):
        flag.append(ws[t - d] if t - d >= 0 else 0)
    return flag


class Combiner(wiring.Component):
    """Per-bin ratio tracker and selector on a time-multiplexed bin stream (one bin per strobe).

    Input: chain A and chain B samples of the same bin, `bin`, `stb`, `first` (= bin 0 of a frame: `hot` is
    sampled there and applies to the whole frame; nbins = 1: every sample is a frame). Same-bin strobes must
    be at least 2 clocks apart.

    Tracker, per bin b, on every strobe whose frame is not hot (and not frozen):
        C_b <- C_b - (C_b >>> f) + A B*          E_b <- E_b - (E_b >> f) + |B|^2
    A divider walks the bins round-robin and writes k_b = C_b / E_b (KINT.KFRAC fixed point, saturated to
    |k| < 2^KINT, both components rounded toward zero) whenever E_b != 0, KINT + KFRAC + 3 clocks per bin.
    While a frame is hot nothing is written, so k holds its last clean value.

    Output (PIPE clocks after the input): A (mode 1, or mode 0 when not hot) or sat(round(k_b B)) (mode 2,
    or mode 0 when hot); `o_sel` one-hot per bin when sel_out. Counters (wrapping): frames spliced, splice
    entries, saturated output samples; ratio age = consecutive hot frames (k untouched for that long).
    """

    def __init__(self, nbins, in_width=16, out_width=16, fmax=FMAX, sel_out=False, k_init=1.0, cnt_width=20):
        self.nbins = nbins
        self.nb = max(nbins, 2)                    # address range (a depth-1 memory has no address bits)
        self.in_width = in_width
        self.out_width = out_width
        self.fmax = fmax
        self.sel_out = sel_out
        self.W = acc_width(in_width, fmax)
        self.k_init = (int(round(k_init.real * (1 << KFRAC))) if isinstance(k_init, complex) else int(round(k_init * (1 << KFRAC))),
                       int(round(k_init.imag * (1 << KFRAC))) if isinstance(k_init, complex) else 0)
        self.latency = PIPE
        sig = {
            "a_i": In(signed(in_width)), "a_q": In(signed(in_width)),
            "b_i": In(signed(in_width)), "b_q": In(signed(in_width)),
            "stb": In(1), "bin": In(range(self.nb)), "first": In(1), "hot": In(1),
            # configuration
            "mode": In(2), "freeze": In(1), "host_k_en": In(1),
            "host_k_re": In(signed(KW)), "host_k_im": In(signed(KW)),
            "fshift": In(4), "rb_bin": In(range(self.nb)), "clear_max": In(1), "kmin": In(KW),
            # kmin: a bin whose tracked k has |k_re| + |k_im| < kmin (k LSBs; 0 = off) splices with
            # the host k instead: its tracker saw no signal common to both chains (k of uncorrelated noise ~ 0)
            # output
            "o_i": Out(signed(out_width)), "o_q": Out(signed(out_width)), "o_stb": Out(1), "o_bin": Out(range(self.nb)),
            "o_spliced": Out(1),                   # this output sample came from chain B
            "acc_we": Out(1),                      # tracker accumulator write (for the formal hold property)
            # status
            "n_spliced": Out(cnt_width), "n_entries": Out(cnt_width), "n_sat": Out(cnt_width),
            "age": Out(16), "age_max": Out(16),
            "rb_k_re": Out(signed(KW)), "rb_k_im": Out(signed(KW)), "rb_e": Out(self.W),
        }
        if sel_out:
            sig["o_sel"] = Out(nbins)
        super().__init__(sig)

    def elaborate(self, platform):
        m = Module()
        iw, ow, W, nb = self.in_width, self.out_width, self.W, self.nb
        Q = KINT + KFRAC
        bw = len(self.bin)

        # ---- S0: input registers; the frame's hot flag is sampled at its first bin -------------------------
        held = Signal()
        cur = Signal()
        m.d.comb += cur.eq(Mux(self.first, self.hot, held))
        with m.If(self.stb & self.first):
            m.d.sync += held.eq(self.hot)
        a0i, a0q, b0i, b0q = (Signal(signed(iw), name=n) for n in ("a0i", "a0q", "b0i", "b0q"))
        bin0 = Signal(bw); stb0 = Signal(); hot0 = Signal(); first0 = Signal()
        m.d.sync += [a0i.eq(self.a_i), a0q.eq(self.a_q), b0i.eq(self.b_i), b0q.eq(self.b_q),
                     bin0.eq(self.bin), stb0.eq(self.stb), hot0.eq(cur), first0.eq(self.stb & self.first)]

        # ---- k memory: written by the divider, read asynchronously at S0 -------------------------------------
        m.submodules.kmem = kmem = memory.Memory(shape=2 * KW + 1, depth=nb,
                                                 init=[(self.k_init[0] & ((1 << KW) - 1)) | ((self.k_init[1] & ((1 << KW) - 1)) << KW)] * nb)
        k_wr = kmem.write_port()
        k_rd = kmem.read_port(domain="comb")
        m.d.comb += k_rd.addr.eq(bin0)

        # ---- S1: k, and the tracker's products ----------------------------------------------------------------
        k1r = Signal(signed(KW)); k1i = Signal(signed(KW))
        a1i, a1q, b1i, b1q = (Signal(signed(iw), name=n) for n in ("a1i", "a1q", "b1i", "b1q"))
        bin1 = Signal(bw); stb1 = Signal(); hot1 = Signal()
        use_host = self.host_k_en | k_rd.data[2 * KW]              # [2 KW]: the divider found |k| below kmin
        m.d.sync += [
            k1r.eq(Mux(use_host, self.host_k_re, k_rd.data[:KW].as_signed())),
            k1i.eq(Mux(use_host, self.host_k_im, k_rd.data[KW:2 * KW].as_signed())),
            a1i.eq(a0i), a1q.eq(a0q), b1i.eq(b0i), b1q.eq(b0q), bin1.eq(bin0), stb1.eq(stb0), hot1.eq(hot0),
        ]
        pw = 2 * iw
        pm = {n: Signal(signed(pw), name=f"pm_{n}") for n in ("ii", "qq", "qi", "iq", "bi", "bq")}
        m.d.sync += [pm["ii"].eq(a0i * b0i), pm["qq"].eq(a0q * b0q), pm["qi"].eq(a0q * b0i), pm["iq"].eq(a0i * b0q),
                     pm["bi"].eq(b0i * b0i), pm["bq"].eq(b0q * b0q)]

        # ---- S2: output products; tracker sums -----------------------------------------------------------------
        mw = KW + iw
        mo = {n: Signal(signed(mw), name=f"mo_{n}") for n in ("rr", "ii", "ri", "ir")}
        m.d.sync += [mo["rr"].eq(k1r * b1i), mo["ii"].eq(k1i * b1q), mo["ri"].eq(k1r * b1q), mo["ir"].eq(k1i * b1i)]
        a2i = Signal(signed(iw)); a2q = Signal(signed(iw)); bin2 = Signal(bw); stb2 = Signal(); hot2 = Signal()
        m.d.sync += [a2i.eq(a1i), a2q.eq(a1q), bin2.eq(bin1), stb2.eq(stb1), hot2.eq(hot1)]
        p_re = Signal(signed(pw + 1)); p_im = Signal(signed(pw + 1)); p_e = Signal(pw + 1)
        m.d.sync += [p_re.eq(pm["ii"] + pm["qq"]), p_im.eq(pm["qi"] - pm["iq"]), p_e.eq(pm["bi"] + pm["bq"])]

        # ---- accumulators: read at S2 (comb), registered at S3, written at the end of S3 ------------------------
        m.submodules.acc = acc = memory.Memory(shape=3 * W, depth=nb, init=[])
        a_wr = acc.write_port()
        a_rd = acc.read_port(domain="comb")
        a_rd2 = acc.read_port(domain="comb")       # the divider's snapshot port
        m.d.comb += a_rd.addr.eq(bin2)
        c3r = Signal(signed(W)); c3i = Signal(signed(W)); e3 = Signal(W)
        p3r = Signal(signed(pw + 1)); p3i = Signal(signed(pw + 1)); p3e = Signal(pw + 1)
        m.d.sync += [c3r.eq(a_rd.data[:W].as_signed()), c3i.eq(a_rd.data[W:2 * W].as_signed()), e3.eq(a_rd.data[2 * W:]),
                     p3r.eq(p_re), p3i.eq(p_im), p3e.eq(p_e)]
        f = Signal(4)
        m.d.comb += f.eq(Mux(self.fshift > self.fmax, self.fmax, self.fshift))
        nr = Signal(signed(W)); ni = Signal(signed(W)); ne = Signal(W)
        m.d.comb += [nr.eq(c3r - (c3r >> f) + p3r), ni.eq(c3i - (c3i >> f) + p3i), ne.eq(e3 - (e3 >> f) + p3e)]

        # ---- S3: output sums (round half up at KFRAC) ------------------------------------------------------------
        half = 1 << (KFRAC - 1)
        y_re = Signal(signed(mw + 1)); y_im = Signal(signed(mw + 1))
        m.d.sync += [y_re.eq(mo["rr"] - mo["ii"] + half), y_im.eq(mo["ri"] + mo["ir"] + half)]
        a3i = Signal(signed(iw)); a3q = Signal(signed(iw)); bin3 = Signal(bw); stb3 = Signal(); hot3 = Signal()
        m.d.sync += [a3i.eq(a2i), a3q.eq(a2q), bin3.eq(bin2), stb3.eq(stb2), hot3.eq(hot2)]
        m.d.comb += [a_wr.addr.eq(bin3), a_wr.data.eq(Cat(nr, ni, ne)),
                     a_wr.en.eq(stb3 & ~hot3 & ~self.freeze), self.acc_we.eq(a_wr.en)]

        # ---- S4: select, saturate, outputs -------------------------------------------------------------------------
        ys_re = Signal(signed(mw + 1 - KFRAC)); ys_im = Signal(signed(mw + 1 - KFRAC))
        m.d.comb += [ys_re.eq(y_re >> KFRAC), ys_im.eq(y_im >> KFRAC)]
        hi, lo = (1 << (ow - 1)) - 1, -(1 << (ow - 1))
        over = Signal()
        m.d.comb += over.eq((ys_re > hi) | (ys_re < lo) | (ys_im > hi) | (ys_im < lo))
        use_b = Signal()
        m.d.comb += use_b.eq((self.mode == 2) | ((self.mode == 0) & hot3))
        m.d.sync += [
            self.o_i.eq(Mux(use_b, _sat(ys_re, ow), a3i)), self.o_q.eq(Mux(use_b, _sat(ys_im, ow), a3q)),
            self.o_stb.eq(stb3), self.o_bin.eq(bin3), self.o_spliced.eq(use_b & stb3),
        ]
        if self.sel_out:
            for k in range(self.nbins):
                m.d.sync += self.o_sel[k].eq(stb3 & (bin3 == k))
        with m.If(stb3 & use_b & over):
            m.d.sync += self.n_sat.eq(self.n_sat + 1)

        # ---- frame counters (at S0): spliced frames, splice entries, ratio age ------------------------------------
        fb = Signal()                              # this frame goes out on chain B
        m.d.comb += fb.eq((self.mode == 2) | ((self.mode == 0) & hot0))
        prev_fb = Signal()
        with m.If(first0):
            m.d.sync += prev_fb.eq(fb)
            with m.If(fb):
                m.d.sync += self.n_spliced.eq(self.n_spliced + 1)
                with m.If(~prev_fb):
                    m.d.sync += self.n_entries.eq(self.n_entries + 1)
            with m.If(hot0 | self.freeze):
                with m.If(self.age != 0xFFFF):
                    m.d.sync += self.age.eq(self.age + 1)
            with m.Else():
                m.d.sync += self.age.eq(0)
        with m.If(self.clear_max):
            m.d.sync += self.age_max.eq(self.age)
        with m.Elif(self.age > self.age_max):
            m.d.sync += self.age_max.eq(self.age)

        # ---- divider: k_b = C_b / E_b, round-robin over the bins ---------------------------------------------------
        rr = Signal(bw)
        sr = Signal(signed(W)); si = Signal(signed(W)); se = Signal(W)
        neg_r = Signal(); neg_i = Signal(); ovf_r = Signal(); ovf_i = Signal()
        rem_r = Signal(W); rem_i = Signal(W)
        nl_r = Signal(Q); nl_i = Signal(Q)
        q_r = Signal(Q); q_i = Signal(Q)
        it = Signal(range(Q + 1))
        m.d.comb += a_rd2.addr.eq(rr)
        abs_r = Signal(W); abs_i = Signal(W)
        m.d.comb += [abs_r.eq(Mux(sr < 0, -sr, sr)), abs_i.eq(Mux(si < 0, -si, si))]
        se_k = Signal(W + KINT)
        m.d.comb += se_k.eq(se << KINT)
        t_r = Signal(W + 1); t_i = Signal(W + 1)
        m.d.comb += [t_r.eq(Cat(nl_r[Q - 1], rem_r)), t_i.eq(Cat(nl_i[Q - 1], rem_i))]
        kmax = (1 << Q) - 1
        kr_w = Signal(signed(KW)); ki_w = Signal(signed(KW))
        k_l1 = Signal(Q + 1)                       # |k_re| + |k_im| of the value being written
        m.d.comb += [
            kr_w.eq(Mux(neg_r, -Mux(ovf_r, kmax, q_r), Mux(ovf_r, kmax, q_r))),
            ki_w.eq(Mux(neg_i, -Mux(ovf_i, kmax, q_i), Mux(ovf_i, kmax, q_i))),
            k_l1.eq(Mux(ovf_r, kmax, q_r) + Mux(ovf_i, kmax, q_i)),
            k_wr.addr.eq(rr), k_wr.data.eq(Cat(kr_w, ki_w, k_l1 < self.kmin)),
        ]
        nxt = Mux(rr == self.nbins - 1, 0, rr + 1)
        with m.FSM(name="div"):
            with m.State("SNAP"):
                m.d.sync += [sr.eq(a_rd2.data[:W].as_signed()), si.eq(a_rd2.data[W:2 * W].as_signed()),
                             se.eq(a_rd2.data[2 * W:])]
                m.next = "SETUP"
            with m.State("SETUP"):
                with m.If(se == 0):
                    m.d.sync += rr.eq(nxt)
                    m.next = "SNAP"
                with m.Else():
                    m.d.sync += [
                        neg_r.eq(sr < 0), neg_i.eq(si < 0),
                        ovf_r.eq(abs_r >= se_k), ovf_i.eq(abs_i >= se_k),
                        rem_r.eq(abs_r >> KINT), rem_i.eq(abs_i >> KINT),
                        nl_r.eq(Cat(Const(0, KFRAC), abs_r[:KINT])), nl_i.eq(Cat(Const(0, KFRAC), abs_i[:KINT])),
                        q_r.eq(0), q_i.eq(0), it.eq(Q),
                    ]
                    m.next = "ITER"
            with m.State("ITER"):
                with m.If(t_r >= se):
                    m.d.sync += [rem_r.eq(t_r - se), q_r.eq(Cat(1, q_r[:-1]))]
                with m.Else():
                    m.d.sync += [rem_r.eq(t_r), q_r.eq(Cat(0, q_r[:-1]))]
                with m.If(t_i >= se):
                    m.d.sync += [rem_i.eq(t_i - se), q_i.eq(Cat(1, q_i[:-1]))]
                with m.Else():
                    m.d.sync += [rem_i.eq(t_i), q_i.eq(Cat(0, q_i[:-1]))]
                m.d.sync += [nl_r.eq(nl_r << 1), nl_i.eq(nl_i << 1), it.eq(it - 1)]
                with m.If(it == 1):
                    m.next = "WRITE"
            with m.State("WRITE"):
                m.d.comb += k_wr.en.eq(1)
                with m.If(rr == self.rb_bin):
                    m.d.sync += [self.rb_k_re.eq(kr_w), self.rb_k_im.eq(ki_w), self.rb_e.eq(se)]
                m.d.sync += rr.eq(nxt)
                m.next = "SNAP"
        return m


# ---- clock-level model -----------------------------------------------------------------------------------------------

def _wrap(x, w):
    x &= (1 << w) - 1
    return x - (1 << w) if x >> (w - 1) else x


def _clamp(x, w):
    hi, lo = (1 << (w - 1)) - 1, -(1 << (w - 1))
    return hi if x > hi else lo if x < lo else x


class CombinerModel:
    """Bit-exact, clock-by-clock model of Combiner. Call step(inputs) once per clock with a dict of the input
    ports (missing ports keep their last value; config defaults as the hardware's reset); it returns the outputs
    as they are during that clock (registered outputs: the result of earlier clocks)."""

    def __init__(self, nbins, in_width=16, out_width=16, fmax=FMAX, k_init=1.0):
        self.nbins, self.nb, self.iw, self.ow, self.fmax = nbins, max(nbins, 2), in_width, out_width, fmax
        self.W = acc_width(in_width, fmax)
        kr = int(round((k_init.real if isinstance(k_init, complex) else k_init) * (1 << KFRAC)))
        ki = int(round(k_init.imag * (1 << KFRAC))) if isinstance(k_init, complex) else 0
        self.kmem = [(kr, ki, 0)] * self.nb
        self.acc = [(0, 0, 0)] * self.nb
        self.inp = dict(a_i=0, a_q=0, b_i=0, b_q=0, stb=0, bin=0, first=0, hot=0, mode=0, freeze=0, host_k_en=0,
                        host_k_re=0, host_k_im=0, fshift=0, rb_bin=0, clear_max=0, kmin=0)
        z = dict(a=(0, 0), b=(0, 0), bin=0, stb=0, hot=0)
        self.s0 = dict(z, first=0); self.s1 = dict(z, k=(0, 0)); self.s2 = dict(z); self.s3 = dict(z)
        self.pm = (0,) * 6; self.mo = (0,) * 4; self.p = (0, 0, 0); self.p3 = (0, 0, 0); self.c3 = (0, 0, 0)
        self.y = (0, 0); self.held = 0
        self.out = dict(o_i=0, o_q=0, o_stb=0, o_bin=0, o_spliced=0, n_spliced=0, n_entries=0, n_sat=0, age=0,
                        age_max=0, rb_k_re=0, rb_k_im=0, rb_e=0)
        self.prev_fb = 0
        self.div = dict(state="SNAP", rr=0, s=(0, 0, 0), neg=(0, 0), ovf=(0, 0), rem=[0, 0], nl=[0, 0], q=[0, 0], it=0)

    def step(self, **kw):
        self.inp.update(kw)
        x = self.inp
        out = dict(self.out)                       # outputs during this clock
        Q = KINT + KFRAC
        W, iw, ow = self.W, self.iw, self.ow
        # combinational values from the current registers
        cur = x["hot"] if x["first"] else self.held
        k_rd = self.kmem[self.s0["bin"]]
        a_rd = self.acc[self.s2["bin"]]
        f = min(x["fshift"], self.fmax)
        c3r, c3i, e3 = self.c3
        p3r, p3i, p3e = self.p3
        nr = _wrap(c3r - (c3r >> f) + p3r, W); ni = _wrap(c3i - (c3i >> f) + p3i, W)
        ne = (e3 - (e3 >> f) + p3e) & ((1 << W) - 1)
        acc_we = self.s3["stb"] and not self.s3["hot"] and not x["freeze"]
        ys = (self.y[0] >> KFRAC, self.y[1] >> KFRAC)
        hi, lo = (1 << (ow - 1)) - 1, -(1 << (ow - 1))
        over = any(v > hi or v < lo for v in ys)
        use_b = x["mode"] == 2 or (x["mode"] == 0 and self.s3["hot"])
        fb = x["mode"] == 2 or (x["mode"] == 0 and self.s0["hot"])
        # divider (combinational parts read registers)
        dv = self.div
        kmax = (1 << Q) - 1
        def kval(neg, ovf, q):
            v = kmax if ovf else q
            return _wrap(-v if neg else v, KW)
        k_we = None
        # ---- next state ----
        n = {}
        n_held = x["hot"] if (x["stb"] and x["first"]) else self.held
        s0 = dict(a=(x["a_i"], x["a_q"]), b=(x["b_i"], x["b_q"]), bin=x["bin"], stb=x["stb"], hot=cur,
                  first=int(bool(x["stb"] and x["first"])))
        k1 = (x["host_k_re"], x["host_k_im"]) if x["host_k_en"] or k_rd[2] else k_rd[:2]
        s1 = dict(self.s0, k=k1); s1.pop("first", None)
        a0, b0 = self.s0["a"], self.s0["b"]
        pm = (a0[0] * b0[0], a0[1] * b0[1], a0[1] * b0[0], a0[0] * b0[1], b0[0] * b0[0], b0[1] * b0[1])
        k1r, k1i = self.s1["k"]; b1 = self.s1["b"]
        mo = (k1r * b1[0], k1i * b1[1], k1r * b1[1], k1i * b1[0])
        s2 = {kk: self.s1[kk] for kk in ("a", "b", "bin", "stb", "hot")}
        p = (self.pm[0] + self.pm[1], self.pm[2] - self.pm[3], self.pm[4] + self.pm[5])
        c3 = a_rd; p3 = self.p
        half = 1 << (KFRAC - 1)
        y = (self.mo[0] - self.mo[1] + half, self.mo[2] + self.mo[3] + half)
        s3 = dict(self.s2)
        o = self.out
        no = dict(o)
        no["o_i"] = _clamp(ys[0], ow) if use_b else self.s3["a"][0]
        no["o_q"] = _clamp(ys[1], ow) if use_b else self.s3["a"][1]
        no["o_stb"] = self.s3["stb"]; no["o_bin"] = self.s3["bin"]; no["o_spliced"] = int(bool(use_b and self.s3["stb"]))
        cw = 1 << 20
        if self.s3["stb"] and use_b and over:
            no["n_sat"] = (o["n_sat"] + 1) % cw
        prev_fb = self.prev_fb
        if self.s0["first"]:
            prev_fb = int(bool(fb))
            if fb:
                no["n_spliced"] = (o["n_spliced"] + 1) % cw
                if not self.prev_fb:
                    no["n_entries"] = (o["n_entries"] + 1) % cw
            if self.s0["hot"] or x["freeze"]:
                if o["age"] != 0xFFFF:
                    no["age"] = o["age"] + 1
            else:
                no["age"] = 0
        if x["clear_max"]:
            no["age_max"] = o["age"]
        elif o["age"] > o["age_max"]:
            no["age_max"] = o["age"]
        # divider FSM
        nd = dict(dv); nd["rem"] = list(dv["rem"]); nd["nl"] = list(dv["nl"]); nd["q"] = list(dv["q"])
        nxt = 0 if dv["rr"] == self.nbins - 1 else dv["rr"] + 1
        if dv["state"] == "SNAP":
            nd["s"] = self.acc[dv["rr"]]
            nd["state"] = "SETUP"
        elif dv["state"] == "SETUP":
            sr, si, se = dv["s"]
            if se == 0:
                nd["rr"] = nxt; nd["state"] = "SNAP"
            else:
                ab = (abs(sr), abs(si))
                nd["neg"] = (int(sr < 0), int(si < 0))
                nd["ovf"] = tuple(int(v >= (se << KINT)) for v in ab)
                nd["rem"] = [v >> KINT for v in ab]
                nd["nl"] = [(v & ((1 << KINT) - 1)) << KFRAC for v in ab]
                nd["q"] = [0, 0]; nd["it"] = Q; nd["state"] = "ITER"
        elif dv["state"] == "ITER":
            se = dv["s"][2]
            for c in range(2):
                t = (dv["rem"][c] << 1) | ((dv["nl"][c] >> (Q - 1)) & 1)
                if t >= se:
                    nd["rem"][c] = t - se; nd["q"][c] = ((dv["q"][c] << 1) | 1) & ((1 << Q) - 1)
                else:
                    nd["rem"][c] = t; nd["q"][c] = (dv["q"][c] << 1) & ((1 << Q) - 1)
                nd["nl"][c] = (dv["nl"][c] << 1) & ((1 << Q) - 1)
            nd["it"] = dv["it"] - 1
            if dv["it"] == 1:
                nd["state"] = "WRITE"
        elif dv["state"] == "WRITE":
            kr = kval(dv["neg"][0], dv["ovf"][0], dv["q"][0]); ki = kval(dv["neg"][1], dv["ovf"][1], dv["q"][1])
            l1 = sum(kmax if dv["ovf"][c] else dv["q"][c] for c in range(2))
            k_we = (dv["rr"], (kr, ki, int(l1 < x["kmin"])))
            if dv["rr"] == x["rb_bin"]:
                no["rb_k_re"], no["rb_k_im"], no["rb_e"] = kr, ki, dv["s"][2]
            nd["rr"] = nxt; nd["state"] = "SNAP"
        # ---- commit ----
        if acc_we:
            self.acc = list(self.acc); self.acc[self.s3["bin"]] = (nr, ni, ne)
        if k_we is not None:
            self.kmem = list(self.kmem); self.kmem[k_we[0]] = k_we[1]
        self.held = n_held
        self.s0, self.s1, self.s2, self.s3 = s0, s1, s2, s3
        self.pm, self.mo, self.p, self.p3, self.c3, self.y = pm, mo, p, p3, c3, y
        self.out, self.prev_fb, self.div = no, prev_fb, nd
        return out


def combiner_model(clocks, nbins, **kw):
    """Run CombinerModel over a list of per-clock input dicts; returns the list of per-clock output dicts."""
    mdl = CombinerModel(nbins, **kw)
    return [mdl.step(**c) for c in clocks]


# ---- pre-channeliser placement ------------------------------------------------------------------------------------

class SplicePre(wiring.Component):
    """The splice on the raw samples (both chains on one antenna through a splitter: one k for the whole window).

    a/b: 12-bit chains with a common strobe (every second clock). Hot = |I_A| or |Q_A| >= thresh (or rail_a).
    The data pass a `lead_max`-sample look-ahead delay so the guard can open before the hot sample arrives; the
    output (o_i/o_q, out_width bits: 12 bits of A plus range for B k) appears `latency` clocks after the input
    strobe of the sample lead_max samples later. What follows must take the wider samples.
    """

    def __init__(self, in_width=12, out_width=16, lead_max=CHIP_GUARD, fmax=FMAX, k_init=1.0):
        self.in_width, self.out_width, self.lead_max = in_width, out_width, lead_max
        self.guard = RailGuard(2 * lead_max + 1)
        assert self.guard.lead_max == lead_max
        self.comb = Combiner(1, in_width=in_width, out_width=out_width, fmax=fmax, k_init=k_init)
        self.latency = 1 + PIPE                    # from the strobe of sample s + lead_max to o_stb of sample s
        super().__init__({
            "a_i": In(signed(in_width)), "a_q": In(signed(in_width)), "b_i": In(signed(in_width)),
            "b_q": In(signed(in_width)), "stb": In(1), "rail_a": In(1),
            "thresh": In(12, init=THRESH_DEFAULT), "use_thresh": In(1, init=1), "use_rail": In(1, init=1),
            "lead": In(8, init=CHIP_GUARD), "trail": In(12, init=CHIP_GUARD),
            "mode": In(2), "freeze": In(1), "host_k_en": In(1), "host_k_re": In(signed(KW)), "host_k_im": In(signed(KW)),
            "fshift": In(4, init=6),
            "o_i": Out(signed(out_width)), "o_q": Out(signed(out_width)), "o_stb": Out(1), "o_spliced": Out(1),
            "hot": Out(1),
        })

    def elaborate(self, platform):
        m = Module()
        m.submodules.guard = g = self.guard
        m.submodules.comb = c = self.comb
        hot = Signal()
        m.d.comb += [hot.eq((self.use_thresh & ((abs(self.a_i) >= self.thresh) | (abs(self.a_q) >= self.thresh)))
                            | (self.use_rail & self.rail_a)), self.hot.eq(hot)]
        m.d.comb += [g.stb.eq(self.stb), g.hot.eq(hot), g.lead.eq(self.lead), g.trail.eq(self.trail)]
        # look-ahead delay on the data, shifted on the strobe: out = sample s - lead_max at the clock after s
        iw = self.in_width
        line = [Signal(4 * iw, name=f"la{k}") for k in range(self.lead_max + 1)]     # line[k] = sample s - k
        with m.If(self.stb):
            m.d.sync += line[0].eq(Cat(self.a_i, self.a_q, self.b_i, self.b_q))
            for k in range(1, self.lead_max + 1):
                m.d.sync += line[k].eq(line[k - 1])
        stb_d = Signal()
        m.d.sync += stb_d.eq(self.stb)
        old = line[-1]
        m.d.comb += [
            c.a_i.eq(old[:iw]), c.a_q.eq(old[iw:2 * iw]), c.b_i.eq(old[2 * iw:3 * iw]), c.b_q.eq(old[3 * iw:]),
            c.stb.eq(stb_d), c.bin.eq(0), c.first.eq(1), c.hot.eq(g.flag),
            c.mode.eq(self.mode), c.freeze.eq(self.freeze), c.host_k_en.eq(self.host_k_en),
            c.host_k_re.eq(self.host_k_re), c.host_k_im.eq(self.host_k_im), c.fshift.eq(self.fshift),
            self.o_i.eq(c.o_i), self.o_q.eq(c.o_q), self.o_stb.eq(c.o_stb), self.o_spliced.eq(c.o_spliced),
        ]
        return m


# ---- per-frame metadata: was a receiver's frame spliced, and how strong was each chain ---------------------------

class FrameMeta(wiring.Component):
    """Per receiver: was its bin spliced during the frame, and the peak level of its bin on each chain.

    One per bank. Inputs: the Combiner's inputs (`a_*` primary, `b_*` secondary bank outputs, `stb`, `bin`) and
    outputs (`o_spliced`, `o_stb`, `o_bin`); per receiver n (bin `bins[n]`, fixed at build time) its `sof[n]`/`eof[n]`
    strobes. `delay` (clocks, default 0): receivers whose SOF/EOF come a constant `delay` clocks after the bank samples
    they bracket (a folded receiver bank): the log codes and the Combiner's outputs pass through a
    `delay`-clock delay line (one memory, read and written every clock) before the registers, so the outputs at the late
    EOF are what they would be at the on-time EOF. delay=0: no delay line. Per used bin, registers:
      pa, pb   peak log code (amaranth_dsp.logenc of max(|I|, |Q|), 8 steps per octave) of the primary / secondary bank
               output; cleared to 0 by a SOF of a receiver on the bin, then max over every strobe of the bin
      last     o_spliced of the bin's latest output sample
      any_     at the SOF: last; then set by every spliced output sample of the bin
      at_sof   at the SOF: last
    Outputs per receiver: `spl_any[n]`, `spl_sof[n]`, `peak_a[n]` (primary), `peak_b[n]` (secondary): the bin's
    registers as they stand (comb), for the consumer to latch on the EOF clock. The log codes of a strobe reach the
    registers 2 clocks after it (same-bin strobes are assumed well apart: 12 clocks or more where this was built).
    """

    def __init__(self, nbins, bins, in_width=16, delay=0):
        self.nbins, self.bins, self.in_width = nbins, list(bins), in_width
        assert delay == 0 or delay >= 2, "delay: 0, or >= 2 clocks (one memory, synchronous read)"
        self.delay = delay
        assert all(0 <= b < nbins for b in self.bins)
        self.used = sorted(set(self.bins))
        n = len(self.bins)
        bw = _bits(max(nbins, 2))
        super().__init__({
            "a_i": In(signed(in_width)), "a_q": In(signed(in_width)),
            "b_i": In(signed(in_width)), "b_q": In(signed(in_width)),
            "stb": In(1), "bin": In(bw),
            "o_spliced": In(1), "o_stb": In(1), "o_bin": In(bw),
            "sof": In(max(n, 1)), "eof": In(max(n, 1)),
            "spl_any": Out(max(n, 1)), "spl_sof": Out(max(n, 1)),
            "peak_a": Out(ArrayLayout(8, max(n, 1))), "peak_b": Out(ArrayLayout(8, max(n, 1))),
        })

    def elaborate(self, platform):
        from amaranth_dsp.logenc import log_encode
        m = Module()
        iw = self.in_width

        def mag(i, q):
            ai = Mux(i < 0, -i, i)[:iw]; aq = Mux(q < 0, -q, q)[:iw]
            return Mux(ai > aq, ai, aq)

        # stage 1: magnitudes; stage 2: log codes (with the bin and strobe alongside)
        ma = Signal(iw); mb = Signal(iw); bin1 = Signal(len(self.bin)); stb1 = Signal()
        m.d.sync += [ma.eq(mag(self.a_i, self.a_q)), mb.eq(mag(self.b_i, self.b_q)), bin1.eq(self.bin), stb1.eq(self.stb)]
        la = Signal(8); lb = Signal(8); bin2 = Signal(len(self.bin)); stb2 = Signal()
        m.d.sync += [la.eq(log_encode(ma)), lb.eq(log_encode(mb)), bin2.eq(bin1), stb2.eq(stb1)]
        o_spliced, o_stb, o_bin = self.o_spliced, self.o_stb, self.o_bin
        if self.delay:                      # late receiver events: the registers see the streams `delay` clocks late
            bw = len(self.bin)
            w_in = Cat(la, lb, bin2, stb2, o_spliced, o_stb, o_bin)
            depth = self.delay - 1           # + the read port's register = delay clocks exactly
            m.submodules.delay_mem = mem = memory.Memory(shape=len(w_in), depth=depth, init=[])
            wr = mem.write_port(); rd = mem.read_port(transparent_for=())
            ptr = Signal(range(depth), name="delay_ptr")
            m.d.sync += ptr.eq(Mux(ptr == depth - 1, 0, ptr + 1))
            m.d.comb += [wr.addr.eq(ptr), wr.data.eq(w_in), wr.en.eq(1), rd.addr.eq(ptr)]
            la = Signal(8, name="la_d"); lb = Signal(8, name="lb_d"); bin2 = Signal(bw, name="bin2_d")
            stb2 = Signal(name="stb2_d"); o_spliced = Signal(name="o_spliced_d"); o_stb = Signal(name="o_stb_d")
            o_bin = Signal(bw, name="o_bin_d")
            m.d.comb += Cat(la, lb, bin2, stb2, o_spliced, o_stb, o_bin).eq(rd.data)

        regs = {}
        for k in self.used:
            pa = Signal(8, name=f"pa{k}"); pb = Signal(8, name=f"pb{k}")
            last = Signal(name=f"last{k}"); any_ = Signal(name=f"any{k}"); at_sof = Signal(name=f"atsof{k}")
            regs[k] = (pa, pb, any_, at_sof)
            sof_k = Cat(*(self.sof[n] for n, b in enumerate(self.bins) if b == k)).any()
            with m.If(sof_k):
                m.d.sync += [pa.eq(0), pb.eq(0), any_.eq(last), at_sof.eq(last)]
            with m.Else():
                with m.If(stb2 & (bin2 == k)):
                    m.d.sync += [pa.eq(Mux(la > pa, la, pa)), pb.eq(Mux(lb > pb, lb, pb))]
                with m.If(o_stb & (o_bin == k) & o_spliced):
                    m.d.sync += any_.eq(1)
            with m.If(o_stb & (o_bin == k)):
                m.d.sync += last.eq(o_spliced)
        for n, b in enumerate(self.bins):
            pa, pb, any_, at_sof = regs[b]
            m.d.comb += [self.peak_a[n].eq(pa), self.peak_b[n].eq(pb), self.spl_any[n].eq(any_),
                         self.spl_sof[n].eq(at_sof)]
        return m


def framemeta_model(steps, nbins, bins):
    """Clock-level model of FrameMeta: steps = list of dicts (a_i a_q b_i b_q stb bin o_spliced o_stb o_bin sof eof
    as ints; sof/eof are bit masks over the receivers). Returns per clock the outputs as
    [(spl_any, spl_sof, peak_a, peak_b) per receiver], sampled before the clock edge (as the comb outputs)."""
    from amaranth_dsp.logenc import log_encode_np
    used = sorted(set(bins))
    R = {k: dict(pa=0, pb=0, last=0, any=0, sof=0) for k in used}
    p1 = dict(ma=0, mb=0, bin=0, stb=0); p2 = dict(la=0, lb=0, bin=0, stb=0)
    out = []
    for st in steps:
        out.append([(R[b]["any"], R[b]["sof"], R[b]["pa"], R[b]["pb"]) for b in bins])
        n2 = dict(la=log_encode_np(p1["ma"]), lb=log_encode_np(p1["mb"]), bin=p1["bin"], stb=p1["stb"])
        mg = lambda i, q: max(abs(i) & 0xFFFF, abs(q) & 0xFFFF)              # |x| in 16 bits, as the gateware
        n1 = dict(ma=mg(st.get("a_i", 0), st.get("a_q", 0)), mb=mg(st.get("b_i", 0), st.get("b_q", 0)),
                  bin=st.get("bin", 0), stb=st.get("stb", 0))
        new = {k: dict(v) for k, v in R.items()}
        for k in used:
            r = R[k]; nr = new[k]
            sof_k = any(st.get("sof", 0) >> n & 1 for n, b in enumerate(bins) if b == k)
            o_hit = st.get("o_stb", 0) and st.get("o_bin", 0) == k
            if sof_k:
                nr.update(pa=0, pb=0, any=r["last"], sof=r["last"])
            else:
                if p2["stb"] and p2["bin"] == k:
                    nr.update(pa=max(r["pa"], p2["la"]), pb=max(r["pb"], p2["lb"]))
                if o_hit and st.get("o_spliced", 0):
                    nr["any"] = 1
            if o_hit:
                nr["last"] = st.get("o_spliced", 0)
        R = new; p1 = n1; p2 = n2
    return out
