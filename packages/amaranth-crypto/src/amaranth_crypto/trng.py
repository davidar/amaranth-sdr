"""RingOscTrng: a ring-oscillator true random number generator with NIST SP 800-90B health tests.

N free-running rings of 3, 5, 7, ... inverting stages (odd lengths, so no two rings share a natural frequency), each
with a NAND enable stage. The rings' phase jitter (thermal and shot noise in the logic) is the entropy. Each ring is
sampled through a two-flop synchroniser on the `sync` clock and the samples are XORed into one raw bit per clock.
Downstream, in order:

  raw_bit / raw_stb   the XOR, one per 2^dec clocks while `en` (the measurement tap: the source itself; decimation
                      lets jitter accumulate longer per bit). After `en` rises the first `settle` sample instants are
                      discarded, and the first sample instant is a full decimation period after the enable;
  raw_word            the last 32 raw bits (oldest in bit 31), strobed at every 32nd: a dump path for measurement;
  vn_bit / vn_stb     von Neumann debiasing of raw-bit pairs ((0,1) -> 0, (1,0) -> 1, equal pairs dropped), about one
                      bit per four raw bits: removes bias, not correlation (a DRBG is the conditioner);
  rct_fail / apt_fail SP 800-90B 4.4 continuous health tests on the RAW bits, sticky until `clear`: repetition count
                      (`rct_cutoff` identical bits in a row) and adaptive proportion (in a window of `apt_window`
                      bits, the window's first value occurs >= `apt_cutoff` times). The defaults assume at least 0.5
                      bit of min-entropy per raw bit at a false-alarm rate of 2^-30 per test (`rct_cutoff()` and
                      `apt_cutoff()` in sp80090b.py compute them for another assumption);
  ones_last           ones among the last completed block of 65536 raw bits: the bias meter (saturates at 65535);
  freq_count          one ring at a time, measured: ring `fsel`, gated by `fen`, clocks a 5-stage ripple divider
                      (/32); the divider's top bit is synchronised and its rising edges are counted over windows of
                      2^(10 + fwin) clocks: f_ring = freq_count * 32 * f_clk / 2^(10 + fwin). freq_valid drops on any
                      change of fsel / fen / fwin and returns after the first complete window that follows it.

`mask` enables rings one by one (ANDed with `en`), so XOR subsets and single rings can be measured. A masked ring
parks like a disabled one and adds a constant to the XOR.

Restart: with `en` low every ring's NAND holds its output high, so the rings stop in one fixed state; the decimation
phase, the discard count, the raw-word bit count and the von Neumann pair restart too. After `en` rises the raw bits
start from the same state every time and only jitter makes two restarts differ: that is what the SP 800-90B 3.1.4
restart test measures (sp80090b.restart_test). Timing, with E the first clock edge at which `en` is seen high (and
reset low): sample instant n (n = 1, 2, ...) is the ring state captured at edge E + n * 2^dec - 1; instants 1 to
`settle` are discarded; raw_stb / raw_bit for instant n are set at edge E + n * 2^dec + 1 (the synchroniser and the
output register; `en` is delayed through the same two stages, so strobes and samples stay aligned). A change of `dec`
while running takes effect after the current period and does not restart the discard.

Reset: the domain's reset (synchronous) clears the health flags and counters, the bias meter, the raw-word and von
Neumann state and the frequency counter; the rings, the synchroniser and the decimation phase have no reset (they
restart with `en`). All registers are reset_less and the reset is applied exactly where listed, so the `sync` domain
must have a reset signal.

The rings: `ring=` is a function `ring(m, index, length, enable) -> Value` that adds ring `index` (`length` inverting
stages, NAND enable first) to module m and returns its output. Two are provided:

  xilinx_ring   Xilinx 7-series and later: a LUT2 NAND and LUT1 inverters as primitives, every LUT and net marked
                DONT_TOUCH and the nets ALLOW_COMBINATORIAL_LOOPS (Vivado's LUTLP-1 check then allows the loop).
  model_ring()  for simulation: a clocked toggle with a pseudo-random half period of 1 to `period_max` clocks per
                ring, so the data path, the health tests and any bus around it can be exercised. No entropy.

ring=None picks model_ring() when elaborated without a platform (simulation, plain conversion) and xilinx_ring on a
XilinxPlatform; anything else needs an explicit `ring`. A design converted to Verilog for both a simulator and a
vendor flow passes the function it wants for each.

Known failure modes the tests are there to catch: rings injection-locking to each other or to the clock (the stream
turns periodic; APT and an autocorrelation see it), a ring that stops (RCT), and a tool optimising a ring away (the
attributes forbid it; a measured dump is the proof).
"""
from amaranth import *
from amaranth.lib import wiring
from amaranth.lib.wiring import In, Out

__all__ = ["RingOscTrng", "xilinx_ring", "model_ring"]

RING_ATTRS = {"DONT_TOUCH": "true", "ALLOW_COMBINATORIAL_LOOPS": "true"}


def xilinx_ring(m, index, length, enable):
    """Ring `index` from Xilinx LUT primitives: LUT2 NAND (enable, feedback) then length - 1 LUT1 inverters."""
    n = [Signal(name=f"ring{index}_n{k}", attrs=RING_ATTRS) for k in range(length)]
    m.submodules[f"ring{index}_s0"] = Instance("LUT2", p_INIT=C(0b0111, 4), o_O=n[0], i_I0=n[length - 1],
                                               i_I1=enable, a_DONT_TOUCH="true")
    for k in range(1, length):
        m.submodules[f"ring{index}_s{k}"] = Instance("LUT1", p_INIT=C(0b01, 2), o_O=n[k], i_I0=n[k - 1],
                                                     a_DONT_TOUCH="true")
    return n[length - 1]


def model_ring(period_max=13):
    """A simulation stand-in for ring `index`: toggles every 1..period_max clocks, the half period drawn from a
    32-bit LFSR seeded per ring; free-running (no reset, runs while disabled); output ANDed with the enable."""
    assert 1 <= period_max <= 255

    def ring(m, index, length, enable):
        q = Signal(name=f"ring{index}_q", reset_less=True)
        lf = Signal(32, name=f"ring{index}_lf", init=(0x1234_5679 + index * 0x9E37_79B9) & 0xFFFF_FFFF,
                    reset_less=True)
        cnt = Signal(8, name=f"ring{index}_cnt", reset_less=True)
        per = Signal(8, name=f"ring{index}_per", init=1 + index % period_max, reset_less=True)
        with m.If(cnt + 1 >= per):
            m.d.sync += [cnt.eq(0), q.eq(~q), lf.eq(Cat(lf[31] ^ lf[21] ^ lf[1] ^ lf[0], lf[0:31])),
                         per.eq(1 + lf[0:8] % period_max)]
        with m.Else():
            m.d.sync += cnt.eq(cnt + 1)
        return q & enable
    return ring


def _clog2(n):
    return max(0, (n - 1).bit_length())


class RingOscTrng(wiring.Component):
    """Ring-oscillator TRNG, one `sync` domain (see the module docstring for every port's meaning).

    n_rings:      rings of 3, 5, ..., 2 * n_rings + 1 stages (at most 8: the frequency counter's fsel is 3 bits)
    rct_cutoff, apt_window, apt_cutoff: SP 800-90B 4.4 health-test parameters (defaults: H = 0.5, alpha = 2^-30)
    ring:         ring builder (module docstring); None = by platform
    """

    def __init__(self, n_rings=8, rct_cutoff=61, apt_window=1024, apt_cutoff=810, ring=None):
        assert 1 <= n_rings <= 8
        assert 2 <= rct_cutoff and 2 <= apt_cutoff <= apt_window
        self.n_rings = n_rings
        self.rct_cutoff, self.apt_window, self.apt_cutoff = rct_cutoff, apt_window, apt_cutoff
        self.ring = ring
        super().__init__({
            "en": In(1),            # rings on (and the data path running)
            "dec": In(4),           # log2 raw-bit decimation: one raw bit per 2^dec clocks
            "settle": In(12),       # sample instants discarded after each enable
            "clear": In(1),         # pulse: clear rct_fail / apt_fail and restart both tests
            "mask": In(n_rings),    # per-ring enable (all ones in normal use)
            "fsel": In(3), "fen": In(1), "fwin": In(4),     # frequency counter: ring, on, window 2^(10 + fwin)
            "raw_bit": Out(1), "raw_stb": Out(1),
            "raw_word": Out(32), "raw_word_stb": Out(1),
            "vn_bit": Out(1), "vn_stb": Out(1),
            "rct_fail": Out(1), "apt_fail": Out(1),
            "ones_last": Out(16),
            "settling": Out(1),     # disabled, or still discarding after an enable
            "freq_count": Out(24), "freq_valid": Out(1),
        })

    def elaborate(self, platform):
        N = self.n_rings
        ring = self.ring
        if ring is None:
            if platform is None:
                ring = model_ring()
            else:
                from amaranth.vendor import XilinxPlatform
                if not isinstance(platform, XilinxPlatform):
                    raise NotImplementedError(f"RingOscTrng: no ring builder for {type(platform).__name__}: pass ring=")
                ring = xilinx_ring
        m = Module()
        rst = ResetSignal()
        R = lambda *a, **k: Signal(*a, reset_less=True, **k)     # every register: reset applied explicitly

        ren = Signal(N)
        m.d.comb += ren.eq(self.mask & Mux(self.en, (1 << N) - 1, 0))
        ring_out = Signal(N)
        m.d.comb += ring_out.eq(Cat(*[ring(m, g, 3 + 2 * g, ren[g]) for g in range(N)]))

        # two-flop synchronisers, then the XOR, decimated; en1 / en2 delay the enable through the same two stages
        s1 = R(N, attrs={"ASYNC_REG": "TRUE"}); s2 = R(N, attrs={"ASYNC_REG": "TRUE"})
        en1 = R(); en2 = R()
        ph = R(15); disc = R(12)
        raw_bit = R(); raw_stb = R()
        dmask = Signal(15)
        m.d.comb += dmask.eq(((C(1, 15) << self.dec)[:15] - 1)[:15])
        going = en2
        m.d.sync += [s1.eq(ring_out), s2.eq(s1), en1.eq(self.en & ~rst), en2.eq(en1),
                     raw_bit.eq(s2.xor()), raw_stb.eq(going & (ph == 0) & (disc == 0))]
        with m.If(~going):
            m.d.sync += [ph.eq(dmask), disc.eq(self.settle)]     # the first instant is a full period after the enable
        with m.Elif(ph == 0):
            m.d.sync += ph.eq(dmask)
            with m.If(disc != 0):
                m.d.sync += disc.eq(disc - 1)
        with m.Else():
            m.d.sync += ph.eq(ph - 1)
        m.d.comb += [self.raw_bit.eq(raw_bit), self.raw_stb.eq(raw_stb), self.settling.eq(~going | (disc != 0))]

        # raw words
        wn = R(5); wsh = R(32); raw_word = R(32); raw_word_stb = R()
        m.d.sync += raw_word_stb.eq(0)
        with m.If(rst | ~going):
            m.d.sync += wn.eq(0)                                  # a restart begins a fresh word
        with m.Elif(raw_stb):
            m.d.sync += [wsh.eq(Cat(raw_bit, wsh[0:31])), wn.eq(wn + 1)]
            with m.If(wn == 31):
                m.d.sync += [raw_word.eq(Cat(raw_bit, wsh[0:31])), raw_word_stb.eq(1)]
        m.d.comb += [self.raw_word.eq(raw_word), self.raw_word_stb.eq(raw_word_stb)]

        # von Neumann
        have_prev = R(); prev = R(); vn_bit = R(); vn_stb = R()
        m.d.sync += vn_stb.eq(0)
        with m.If(rst | ~going):
            m.d.sync += have_prev.eq(0)                           # a restart begins a fresh pair
        with m.Elif(raw_stb):
            with m.If(have_prev):
                m.d.sync += have_prev.eq(0)
                with m.If(prev != raw_bit):
                    m.d.sync += [vn_bit.eq(prev), vn_stb.eq(1)]
            with m.Else():
                m.d.sync += [have_prev.eq(1), prev.eq(raw_bit)]
        m.d.comb += [self.vn_bit.eq(vn_bit), self.vn_stb.eq(vn_stb)]

        # frequency counter: gated ring -> /32 ripple divider (stage 0 on the ring's rising edge, each further stage on
        # the previous stage's falling edge) -> 3-flop synchroniser -> rising edges counted per window. The ripple
        # flops are clocked from fabric nets on purpose: nothing is timed across them, only the synchronised top bit
        # is used.
        fclk = Signal()
        m.d.comb += fclk.eq(self.fen & ring_out.bit_select(self.fsel, 1))
        rdiv = [R(name=f"rdiv{k}") for k in range(5)]
        for k in range(5):
            cd = ClockDomain(f"trng_rdiv{k}", local=True, reset_less=True, clk_edge="pos" if k == 0 else "neg")
            m.domains += cd
            m.d.comb += cd.clk.eq(fclk if k == 0 else rdiv[k - 1])
            m.d[f"trng_rdiv{k}"] += rdiv[k].eq(~rdiv[k])
        f1 = R(attrs={"ASYNC_REG": "TRUE"}); f2 = R(attrs={"ASYNC_REG": "TRUE"}); f3 = R()
        fcfg = R(8); fcnt = R(24); wcnt = R(25); farmed = R()
        freq_count = R(24); freq_valid = R()
        cfg_now = Cat(self.fsel, self.fen, self.fwin)
        wlast = Signal(25)
        m.d.comb += wlast.eq(((C(1, 25) << (10 + self.fwin))[:25] - 1)[:25])
        rise = f2 & ~f3
        m.d.sync += [f1.eq(rdiv[4]), f2.eq(f1), f3.eq(f2), fcfg.eq(cfg_now)]
        with m.If(rst | (fcfg != cfg_now) | ~self.fen):
            m.d.sync += [wcnt.eq(0), fcnt.eq(0), farmed.eq(0), freq_valid.eq(0)]
        with m.Elif(wcnt == wlast):
            m.d.sync += [wcnt.eq(0), fcnt.eq(0), farmed.eq(1)]   # the first window after a change is discarded
            with m.If(farmed):
                m.d.sync += [freq_count.eq((fcnt + rise)[:24]), freq_valid.eq(1)]
        with m.Else():
            m.d.sync += wcnt.eq(wcnt + 1)
            with m.If(rise & (fcnt != 0xFF_FFFF)):
                m.d.sync += fcnt.eq(fcnt + 1)
        m.d.comb += [self.freq_count.eq(freq_count), self.freq_valid.eq(freq_valid)]

        # health tests and the bias meter, on the raw bits
        RW = _clog2(self.rct_cutoff + 1); AW = _clog2(self.apt_window + 1)
        run = R(RW); run_val = R(); run_have = R()
        apt_n = R(AW); apt_cnt = R(AW); apt_first = R()
        blk = R(17); ones = R(17)
        rct_fail = R(); apt_fail = R(); ones_last = R(16)
        with m.If(rst):
            m.d.sync += [rct_fail.eq(0), apt_fail.eq(0), run.eq(0), run_have.eq(0), apt_n.eq(0), apt_cnt.eq(0),
                         blk.eq(0), ones.eq(0), ones_last.eq(0)]
        with m.Else():
            with m.If(self.clear):
                m.d.sync += [rct_fail.eq(0), apt_fail.eq(0), run_have.eq(0), apt_n.eq(0)]   # restart both tests
            with m.If(raw_stb & ~self.clear):
                with m.If(run_have & (raw_bit == run_val)):                                # RCT
                    with m.If(run + 1 >= self.rct_cutoff):
                        m.d.sync += rct_fail.eq(1)
                    m.d.sync += run.eq(run + 1)
                with m.Else():
                    m.d.sync += [run.eq(1), run_val.eq(raw_bit), run_have.eq(1)]
                with m.If(apt_n == 0):                                                     # APT
                    m.d.sync += [apt_first.eq(raw_bit), apt_cnt.eq(1), apt_n.eq(1)]
                with m.Else():
                    with m.If(raw_bit == apt_first):
                        with m.If(apt_cnt + 1 >= self.apt_cutoff):
                            m.d.sync += apt_fail.eq(1)
                        m.d.sync += apt_cnt.eq(apt_cnt + 1)
                    m.d.sync += apt_n.eq(Mux(apt_n + 1 >= self.apt_window, 0, apt_n + 1))
                with m.If(blk == 65535):                                                   # bias meter
                    m.d.sync += [ones_last.eq(Mux(ones + raw_bit > 65535, 0xFFFF, ones[0:16] + raw_bit)),
                                 blk.eq(0), ones.eq(0)]
                with m.Else():
                    m.d.sync += [blk.eq(blk + 1), ones.eq(ones + raw_bit)]
        m.d.comb += [self.rct_fail.eq(rct_fail), self.apt_fail.eq(apt_fail), self.ones_last.eq(ones_last)]
        return m
