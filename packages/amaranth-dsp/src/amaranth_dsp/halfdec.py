"""HalfDec: one more halving of a complex sample stream, after TunableDdc's slowest ratio.

TunableDdc stops at 60 MS/s / 240 = 250 kS/s, which is two samples a chip for a 125 kHz LoRa channel. A 62.5 kHz channel
wants 125 kS/s: this block takes every DDC sample and gives one for every two.

A 39-tap half-band FIR (Kaiser window, beta 5.65; 21 non-zero taps, Q15, DC gain exactly 1): measured on the quantised taps,
ripple within 0.01 dB up to 0.2 of the input rate (= 0.8 of the LoRa bandwidth each side, what the DDC's own filter passes) and
at least 58 dB down from 0.3 of the input rate (what would fold onto it). One multiplier per rail, the taps taken one a clock:
an output is ready NZ + 3 clocks after the second sample of its pair, so input strobes may come as close as every 12 clocks
(the DDC's fastest ratio the LoRa receiver can use is one every 24).

`model()` is bit-exact (test_halfdec).
"""
import numpy as np

from amaranth import *
from amaranth.lib import memory

N_TAPS = 39
BETA = 5.65


def taps():
    """The 39 coefficients, Q15 integers, sum 32768."""
    n = np.arange(N_TAPS) - (N_TAPS - 1) / 2
    h = 0.5 * np.sinc(n / 2) * np.kaiser(N_TAPS, BETA)
    h[np.abs(n) % 2 == 0] = 0
    q = np.round(h * 32768).astype(int)
    q[(N_TAPS - 1) // 2] = 16384
    q[(N_TAPS - 1) // 2] += 32768 - int(q.sum())
    return [int(v) for v in q]


TAPS = taps()
NZ = [(k, c) for k, c in enumerate(TAPS) if c]            # (samples back from the newest, coefficient)
DELAY = (N_TAPS - 1) // 2                                 # group delay in input samples


def _sat16(v): return max(-32768, min(32767, v))


def model(i, q):
    """Lists of input samples -> lists of outputs: one for every second input, from the second one on."""
    out_i, out_q = [], []
    for n in range(1, len(i), 2):
        for x, o in ((i, out_i), (q, out_q)):
            acc = sum(c * int(x[n - k]) for k, c in NZ if n - k >= 0)
            o.append(_sat16((acc + (1 << 14)) >> 15))
    return out_i, out_q


class HalfDec(Elaboratable):
    def __init__(self):
        self.i_in = Signal(signed(16)); self.q_in = Signal(signed(16)); self.stb_in = Signal()
        self.i = Signal(signed(16)); self.q = Signal(signed(16)); self.stb = Signal()

    def elaborate(self, platform):
        m = Module()
        m.submodules.mem = mem = memory.Memory(shape=32, depth=64, init=[])
        wr = mem.write_port(); rd = mem.read_port(domain="sync")
        wp = Signal(6); odd = Signal(); base = Signal(6)
        m.d.comb += [wr.addr.eq(wp), wr.data.eq(Cat(self.i_in, self.q_in)), wr.en.eq(self.stb_in)]
        k = Signal(range(len(NZ) + 1), init=len(NZ)); run = Signal()
        offs = Array([Const(o, 6) for o, _ in NZ]); coefs = Array([Const(c, signed(16)) for _, c in NZ])
        v1 = Signal(); v2 = Signal(); last1 = Signal(); last2 = Signal(); done = Signal()
        coef = Signal(signed(16)); p_i = Signal(signed(32)); p_q = Signal(signed(32))
        acc_i = Signal(signed(38)); acc_q = Signal(signed(38))
        m.d.sync += [self.stb.eq(0), v1.eq(0), v2.eq(v1), last1.eq(0), last2.eq(last1), done.eq(last2 & v2)]
        with m.If(self.stb_in):
            m.d.sync += [wp.eq(wp + 1), odd.eq(~odd)]
            with m.If(odd):                                    # the second sample of a pair is going in: its sum starts
                m.d.sync += [base.eq(wp), k.eq(0), acc_i.eq(1 << 14), acc_q.eq(1 << 14)]
        m.d.comb += [run.eq(k != len(NZ)), rd.addr.eq(base - offs[k]), rd.en.eq(1)]
        with m.If(run):                                        # the address of tap k is out; its sample comes next clock
            m.d.sync += [k.eq(k + 1), v1.eq(1), coef.eq(coefs[k]), last1.eq(k == len(NZ) - 1)]
        with m.If(v1):
            m.d.sync += [p_i.eq(rd.data[0:16].as_signed() * coef), p_q.eq(rd.data[16:32].as_signed() * coef)]
        with m.If(v2):
            m.d.sync += [acc_i.eq(acc_i + p_i), acc_q.eq(acc_q + p_q)]
        with m.If(done):
            for o, a in ((self.i, acc_i), (self.q, acc_q)):
                s = a >> 15
                m.d.sync += o.eq(Mux(s > 32767, 32767, Mux(s < -32768, -32768, s)))
            m.d.sync += self.stb.eq(1)
        return m
