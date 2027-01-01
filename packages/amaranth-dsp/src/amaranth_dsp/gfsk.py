"""GfskMod: streaming 2-FSK / GFSK modulator, one bit per symbol in, constant-envelope complex baseband out; and
RawFramer, bytes to its symbols with nothing added but a carrier lead.

Symbol engine (the modulator half of amaranth_ble.tx.BleTx, made generic). The phase step for each output sample
comes from a ROM indexed by (b_prev, b_cur, b_next, j): the frequency pulse (a Gaussian-filtered rectangle of
bandwidth-time product `bt`, or a plain rectangle for `bt=None`, i.e. 2-FSK) truncated to three symbols and scaled so
a symbol advances the phase by exactly h*pi. A phase accumulator of `acc_bits` drives a cosine table of
2**`phase_bits` entries (two read ports, cos and sin) with amplitude `amp`. `sps` samples per symbol, one sample every
`clocks_per_sample` clocks.

Run-time options, latched when a frame starts:
  rate  index into `rates`, a tuple of (jstep, hold) pairs: the ROM is a table of instantaneous frequency against
        time within the symbol, so j walks it `jstep` entries per sample and each entry is held for `hold` samples.
        A symbol then lasts sps / jstep * hold samples; BT stays the same relative to the symbol and the peak
        deviation stays the same in Hz (so h scales with the symbol period). Only present with more than one rate.
  dev   deviation scale, `dev_unity` = 1.0: the step is (ROM step * dev) >> log2(dev_unity), floor. Only present
        when `dev_bits` > 0. 0 gives no deviation at all (a plain carrier).

Interface (a pull stream; the caller always has the next symbol ready):
  start     pulse while `active` is low: begins a frame (rate / dev sampled on this clock, phase reset to 0)
  bit, carrier, last
            the next symbol: its bit, whether it is unmodulated carrier (the phase is held for the symbol; its bit
            still shapes its neighbours' pulses, so give carrier symbols bit 0 as BleTx does), and whether it is the
            frame's last. Read on the clocks `take` is high; they must be valid then.
  take      one clock per symbol consumed: twice on the two clocks after `start` (the engine looks one symbol
            ahead), then once at the end of each symbol, until the symbol marked `last` has been taken
  i, q, stb output samples (signed `out_width`), one strobe every `clocks_per_sample` clocks while the frame runs;
            exactly one symbol period of samples per symbol taken, the first strobe 5 clocks after `start` at
            clocks_per_sample = 2
  active    a frame is in the symbol engine (from the clock after `start`); `done` is one clock at its end
  busy      active, or samples still in the output pipeline

The symbol before the first is taken as the first's complement (the alternation of a preamble continues back in
time), and a 0 follows the last symbol for its pulse tail. `gfsk_model` (also `GfskMod.model`) is this block sample
for sample; `gfsk_float` is the same pulse and edge convention in floating point.
"""
import math

import numpy as np
from amaranth import *
from amaranth.lib import wiring, memory
from amaranth.lib.wiring import In, Out


# ---------------------------------------------------------------------------------------------
# Tables and models (numpy)
# ---------------------------------------------------------------------------------------------

def gauss_pulse(sps, bt=0.5, span=3, osr=32):
    """Gaussian-filtered rectangular frequency pulse, truncated to `span` symbols and normalised to unit area.
    Returned as per-sample areas, length span*sps; the symbol's own interval is the middle third. `bt=None`: the
    plain rectangle (2-FSK), all its area in the symbol's own interval."""
    if bt is None:
        if span != 3:
            raise ValueError("the rectangular pulse is defined for span 3")
        p = np.zeros(span * sps)
        p[sps:2 * sps] = 1.0 / sps
        return p
    n = span * sps * osr
    t = (np.arange(n) + 0.5) / (sps * osr) - span / 2.0          # in symbols, centred on the pulse
    sig = math.sqrt(math.log(2)) / (2 * math.pi * bt)
    # rect(-1/2..1/2) convolved with a Gaussian of std sig: difference of two Gaussian CDFs
    from scipy.special import erf
    g = 0.5 * (erf((t + 0.5) / (sig * math.sqrt(2))) - erf((t - 0.5) / (sig * math.sqrt(2))))
    g = g.reshape(span * sps, osr).sum(axis=1)
    return g / g.sum()


def inc_rom(sps=60, acc_bits=20, bt=0.5, h=0.5):
    """Phase-increment ROM, laid out [pattern][j]: pattern = b_prev | b_cur << 1 | b_next << 2; value = phase step
    (2*pi = 2**acc_bits) at sample j of the current symbol."""
    p = gauss_pulse(sps, bt)
    scale = (1 << acc_bits) * h / 2.0      # h*pi per symbol, in units of 2*pi = 2**acc_bits
    rom = np.zeros((8, sps), dtype=np.int64)
    for pat in range(8):
        a_p = 2 * (pat & 1) - 1
        a_c = 2 * ((pat >> 1) & 1) - 1
        a_n = 2 * ((pat >> 2) & 1) - 1
        for j in range(sps):
            v = a_p * p[j + 2 * sps] + a_c * p[j + sps] + a_n * p[j]
            rom[pat, j] = int(round(scale * v))
    return rom


def cos_table(phase_bits=10, amp=2047):
    n = 1 << phase_bits
    return [int(round(amp * math.cos(2 * math.pi * k / n))) for k in range(n)]


def gfsk_model(bits, carrier=None, *, sps=60, bt=0.5, h=0.5, acc_bits=20, phase_bits=10, amp=2047,
               jstep=1, hold=1, dev=None, dev_unity=64):
    """Bit-exact model of GfskMod: integer I/Q for one frame of `bits` (and per-symbol `carrier` flags), at the rate
    (jstep, hold) and deviation scale `dev` (None: no scaling, as a GfskMod without a `dev` port). Output covers
    len(bits) symbols of sps / jstep * hold samples."""
    bits = [int(b) for b in bits]
    carrier = [0] * len(bits) if carrier is None else [int(c) for c in carrier]
    if len(carrier) != len(bits):
        raise ValueError("carrier needs one flag per symbol")
    if not bits:
        return np.zeros(0, dtype=np.int64), np.zeros(0, dtype=np.int64)
    rom = inc_rom(sps, acc_bits, bt, h)
    cos = cos_table(phase_bits, amp)
    n = 1 << phase_bits
    shift = dev_unity.bit_length() - 1
    seq = [bits[0] ^ 1] + bits + [0]
    acc = 0
    out_i, out_q = [], []
    for k in range(len(bits)):
        pat = seq[k] | (seq[k + 1] << 1) | (seq[k + 2] << 2)
        for j in range(0, sps, jstep):
            step = int(rom[pat, j]) if dev is None else (int(rom[pat, j]) * dev) >> shift
            for _ in range(hold):
                if not carrier[k]:
                    acc = (acc + step) & ((1 << acc_bits) - 1)
                idx = acc >> (acc_bits - phase_bits)
                out_i.append(cos[idx])
                out_q.append(cos[(idx - n // 4) % n])          # sin(x) = cos(x - pi/2)
    return np.array(out_i), np.array(out_q)


def gfsk_float(bits, sps, bt=0.5, h=0.5):
    """Float GFSK baseband (unit amplitude), the same pulse and edge convention as gfsk_model."""
    p = gauss_pulse(sps, bt)
    seq = np.array([bits[0] ^ 1] + list(bits) + [0]) * 2 - 1
    up = np.zeros(len(seq) * sps)
    up[::sps] = seq
    # seq[k] starts at (k-1)*sps; its pulse spans one symbol either side, so output index o of the
    # convolution is time o - 2*sps relative to the first bit.
    f = np.convolve(up, p)[2 * sps:2 * sps + len(bits) * sps]
    ph = np.cumsum(f) * math.pi * h
    return np.exp(1j * ph)


def _swidth(v):
    """Bits of a signed number holding every value of v."""
    return max(int(x).bit_length() for x in np.ravel(v)) + 1


# ---------------------------------------------------------------------------------------------
# Gateware
# ---------------------------------------------------------------------------------------------

class GfskMod(wiring.Component):
    """See the module docstring. Defaults are Bluetooth LE 1M at 60 MS/s from a 120 MHz clock: BT 0.5, h 0.5,
    60 samples per symbol, 20-bit phase, 1024-entry table, 12-bit amplitude on s16 ports."""

    def __init__(self, sps=60, *, bt=0.5, h=0.5, acc_bits=20, phase_bits=10, amp=2047, out_width=16,
                 clocks_per_sample=2, rates=((1, 1),), dev_bits=0, dev_unity=64):
        if not isinstance(sps, int) or sps < 2:
            raise ValueError("sps must be an integer >= 2")
        if bt is not None and not bt > 0:
            raise ValueError("bt must be positive (or None for a rectangular pulse)")
        if not 0 < h < 2:
            raise ValueError("h must be in (0, 2)")
        if not 2 <= phase_bits < acc_bits:
            raise ValueError("need 2 <= phase_bits < acc_bits")
        if not isinstance(amp, int) or not 0 < amp < (1 << (out_width - 1)):
            raise ValueError("amp must be a positive integer that fits signed out_width")
        if not isinstance(clocks_per_sample, int) or clocks_per_sample < 2:
            raise ValueError("clocks_per_sample must be an integer >= 2 (the ROM step is registered)")
        rates = tuple(tuple(r) for r in rates)
        if not rates:
            raise ValueError("rates needs at least one (jstep, hold) pair")
        for js, hd in rates:
            if not (isinstance(js, int) and isinstance(hd, int) and js >= 1 and hd >= 1 and sps % js == 0):
                raise ValueError(f"rate {(js, hd)}: jstep and hold must be positive integers, jstep dividing sps")
        if dev_bits:
            if dev_unity < 1 or dev_unity & (dev_unity - 1) or dev_unity >= (1 << dev_bits):
                raise ValueError("dev_unity must be a power of two below 2**dev_bits")
        self.sps, self.bt, self.h = sps, bt, h
        self.acc_bits, self.phase_bits, self.amp, self.out_width = acc_bits, phase_bits, amp, out_width
        self.clocks_per_sample, self.rates = clocks_per_sample, rates
        self.dev_bits, self.dev_unity = dev_bits, dev_unity
        self.rom = inc_rom(sps, acc_bits, bt, h)
        self.rom_width = _swidth(self.rom)
        maxdev = ((1 << dev_bits) - 1) / dev_unity if dev_bits else 1
        if np.abs(self.rom).max() * maxdev >= (1 << (acc_bits - 1)):
            raise ValueError("a phase step of half a turn or more: raise sps or lower h / the deviation range")
        ports = {
            "start": In(1), "bit": In(1), "carrier": In(1), "last": In(1), "take": Out(1),
            "i": Out(signed(out_width)), "q": Out(signed(out_width)), "stb": Out(1),
            "active": Out(1), "done": Out(1), "busy": Out(1),
        }
        if len(rates) > 1:
            ports["rate"] = In(range(len(rates)))
        if dev_bits:
            ports["dev"] = In(dev_bits, init=dev_unity)
        super().__init__(ports)

    def samples_per_symbol(self, rate=0):
        js, hd = self.rates[rate]
        return self.sps // js * hd

    def model(self, bits, carrier=None, rate=0, dev=None):
        """gfsk_model with this block's parameters; `dev` None = the port's reset value (or no port)."""
        js, hd = self.rates[rate]
        if self.dev_bits and dev is None:
            dev = self.dev_unity
        return gfsk_model(bits, carrier, sps=self.sps, bt=self.bt, h=self.h, acc_bits=self.acc_bits,
                          phase_bits=self.phase_bits, amp=self.amp, jstep=js, hold=hd,
                          dev=dev if self.dev_bits else None, dev_unity=self.dev_unity)

    def elaborate(self, platform):
        m = Module()
        sps, ab, pb = self.sps, self.acc_bits, self.phase_bits
        jbits = (sps - 1).bit_length()
        rom_init = [0] * (8 << jbits)
        for pat in range(8):
            for j in range(sps):
                rom_init[(pat << jbits) | j] = int(self.rom[pat, j])
        m.submodules.inc = inc = memory.Memory(shape=signed(self.rom_width), depth=8 << jbits, init=rom_init)
        tw = _swidth(self.amp)
        m.submodules.lut = lut = memory.Memory(shape=signed(tw), depth=1 << pb, init=cos_table(pb, self.amp))
        cos_rd = lut.read_port(domain="sync")
        sin_rd = lut.read_port(domain="sync")

        S_IDLE, S_START0, S_START1, S_RUN = range(4)
        st = Signal(2)
        bp = Signal(); bc = Signal(); bn = Signal()
        cwc = Signal(); cwn = Signal()             # the current / next symbol is carrier
        vn = Signal(); past = Signal()             # bn is a real symbol; the frame's last symbol has been taken
        j = Signal(jbits); cnt = Signal(range(self.clocks_per_sample)); acc = Signal(ab)
        va = Signal(); vl = Signal()

        # run-time rate and deviation, latched at the start
        nr = len(self.rates)
        rate = Signal(range(nr))
        maxhold = max(hd for _, hd in self.rates)
        hc = Signal(range(maxhold))                # samples spent on this ROM entry
        if nr > 1:
            jsteps = Array(Const(js, jbits + 1) for js, _ in self.rates)
            jlast = Array(Const(sps - js, jbits) for js, _ in self.rates)
            hlast = Array(Const(hd - 1, range(maxhold)) for _, hd in self.rates)
            jstep, j_end, hold_last = jsteps[rate], jlast[rate], hc == hlast[rate]
        else:
            js, hd = self.rates[0]
            jstep, j_end, hold_last = js, sps - js, (hc == hd - 1) if hd > 1 else Const(1)

        if self.dev_bits:
            inc_rd = inc.read_port(domain="comb")     # asynchronous: the scaled step below is the register
            dev = Signal(self.dev_bits, init=self.dev_unity)
            shift = self.dev_unity.bit_length() - 1
            step = Signal(signed(self.rom_width + self.dev_bits + 1))
            m.d.sync += step.eq((inc_rd.data * dev.as_unsigned()) >> shift)
        else:
            inc_rd = inc.read_port(domain="sync")     # the read port's register is the step register
            step = inc_rd.data
        m.d.comb += inc_rd.addr.eq(Cat(j, bp, bc, bn))

        m.d.sync += [va.eq(0), vl.eq(va), self.stb.eq(vl)]
        with m.Switch(st):
            with m.Case(S_IDLE):
                with m.If(self.start):
                    m.d.sync += [st.eq(S_START0), j.eq(0), cnt.eq(0), acc.eq(0), hc.eq(0), past.eq(0)]
                    if nr > 1:
                        m.d.sync += rate.eq(self.rate)
                    if self.dev_bits:
                        m.d.sync += dev.eq(self.dev)
            with m.Case(S_START0):
                m.d.comb += self.take.eq(1)
                m.d.sync += [bc.eq(self.bit), bp.eq(~self.bit), cwc.eq(self.carrier), past.eq(self.last),
                             st.eq(S_START1)]
            with m.Case(S_START1):
                m.d.comb += self.take.eq(~past)
                m.d.sync += [bn.eq(self.bit & ~past), cwn.eq(self.carrier & ~past), vn.eq(~past),
                             past.eq(past | self.last), st.eq(S_RUN)]
            with m.Case(S_RUN):
                m.d.sync += cnt.eq(Mux(cnt == self.clocks_per_sample - 1, 0, cnt + 1))
                with m.If(cnt == self.clocks_per_sample - 1):
                    m.d.sync += [acc.eq(Mux(cwc, acc, acc + step)), va.eq(1)]
                    if maxhold > 1:
                        m.d.sync += hc.eq(hc + 1)
                    with m.If(hold_last):
                        m.d.sync += [hc.eq(0), j.eq(j + jstep)]
                    with m.If(hold_last & (j == j_end)):
                        m.d.sync += j.eq(0)
                        with m.If(~vn):
                            m.d.comb += self.done.eq(1)
                            m.d.sync += st.eq(S_IDLE)
                        with m.Else():
                            m.d.comb += self.take.eq(~past)
                            m.d.sync += [bp.eq(bc), bc.eq(bn), cwc.eq(cwn),
                                         bn.eq(self.bit & ~past), cwn.eq(self.carrier & ~past), vn.eq(~past),
                                         past.eq(past | self.last)]

        # phase -> I/Q (addresses from the registered accumulator, data the clock after)
        idx = acc[ab - pb:ab]
        m.d.comb += [cos_rd.addr.eq(idx), sin_rd.addr.eq(idx - (1 << (pb - 2)))]
        with m.If(vl):
            m.d.sync += [self.i.eq(cos_rd.data), self.q.eq(sin_rd.data)]

        m.d.comb += [self.active.eq(st != S_IDLE), self.busy.eq((st != S_IDLE) | va | vl | self.stb)]
        return m


class RawFramer(wiring.Component):
    """The plainest framing for GfskMod: `lead` symbols of unmodulated carrier, then the bytes exactly as given, LSB
    first. No preamble, sync word, whitening or CRC: the caller's bytes carry them (and are bit-reversed by the caller
    for an MSB-first protocol). For the 2.4 GHz remotes and sensors built on nRF24-class chips, and as the pattern for
    a framer of one's own.

    Bytes come in on data / valid / ready with `last` on the frame's final byte; one byte is buffered. `pending` says a
    first byte waits: pulse `begin` together with GfskMod's `start` and pass its `take` to `sym_take`; give GfskMod's
    `done` to `done`, after which the next frame's first byte is accepted. `lead` (at least 2: the engine takes two
    symbols at the start) is read while the lead is sent. amaranth_ble's BleFramer has the same two sides, so one
    modulator can serve both."""

    def __init__(self):
        super().__init__({
            "data": In(8), "valid": In(1), "ready": Out(1), "last": In(1), "lead": In(8),
            "pending": Out(1), "begin": In(1), "done": In(1),
            "sym_bit": Out(1), "sym_carrier": Out(1), "sym_last": Out(1), "sym_take": In(1),
        })

    def elaborate(self, platform):
        m = Module()
        nbuf = Signal(8); nbuf_v = Signal(); nbuf_last = Signal(); seen_last = Signal()
        m.d.comb += [self.ready.eq(~nbuf_v & ~seen_last), self.pending.eq(nbuf_v)]
        with m.If(self.valid & self.ready):
            m.d.sync += [nbuf.eq(self.data), nbuf_v.eq(1), nbuf_last.eq(self.last), seen_last.eq(self.last)]

        G_CW, G_DATA, G_TAIL = range(3)
        gst = Signal(2, init=G_TAIL); gcnt = Signal(3); cwcnt = Signal(8)
        sh = Signal(8); cur_last = Signal()
        m.d.comb += [self.sym_carrier.eq(gst == G_CW),
                     self.sym_bit.eq((gst == G_DATA) & sh[0]),
                     self.sym_last.eq((gst == G_DATA) & (gcnt == 7) & ~(~cur_last & nbuf_v))]

        def load_byte():
            return [sh.eq(nbuf), cur_last.eq(nbuf_last), nbuf_v.eq(0)]

        with m.If(self.sym_take):
            with m.Switch(gst):
                with m.Case(G_CW):
                    m.d.sync += cwcnt.eq(cwcnt + 1)
                    with m.If(cwcnt == self.lead - 1):
                        m.d.sync += [gst.eq(G_DATA), gcnt.eq(0)] + load_byte()
                with m.Case(G_DATA):
                    m.d.sync += [sh.eq(sh >> 1), gcnt.eq(gcnt + 1)]
                    with m.If(gcnt == 7):
                        with m.If(~cur_last & nbuf_v):
                            m.d.sync += load_byte()
                        with m.Else():
                            m.d.sync += gst.eq(G_TAIL)
        with m.If(self.begin):
            m.d.sync += [gst.eq(G_CW), cwcnt.eq(0)]
        with m.If(self.done):
            m.d.sync += seen_last.eq(0)
        return m
