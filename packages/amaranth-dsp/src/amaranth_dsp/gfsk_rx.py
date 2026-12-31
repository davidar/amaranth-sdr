"""GFSK reception that is not tied to one protocol: a demodulator with a sync-word search (`GfskSync`), a framer whose
rules are inputs (`GfskFramer`), and the two behind a tunable down-converter (`GfskRx`).

`gfsk_front` is the demodulator itself, as statements for a caller's module: amaranth_ble's BleRx is this front end
with BLE's dewhitening, length rule and CRC-24 behind it, and builds it in place, so one description serves both.

The front end (one clock domain; four samples a symbol; at least 27 clocks between input strobes):

  1. Iterative vectoring CORDIC (12 iterations, two clocks each): phase phi[n] (16 bit, pi = 0x8000)
     and magnitude. Amplitude-independent, so no AGC is needed across -30..-3 dBFS.
  2. Symbol-integrated discriminator s[n] = (phi[n] - phi[n-4]) >> 4: the phase advance over one
     symbol (+-pi/2 for h = 0.5 -> +-1024 in s units for a run of equal bits; the alternating
     preamble reaches about +-570 after the Gaussian filter). Carrier offset shows up as a DC level
     (150 kHz at 1 Mbit/s -> 614). Phase wraps cancel in 16-bit arithmetic.
  3. s[n] goes into a 256 x 12 ring RAM. After every sample a serial correlator reads the symbol taps of
     8 preamble bits + the sync word (two read ports; one bubble) at that sample phase:
       P   = sum of the 8 preamble taps          -> DC estimate d = P / 8 (the preamble is balanced)
       Cp  = preamble taps correlated with +-1    (alternation energy)
       Caa = sync taps minus d, correlated with +-1 (soft match)
       err = sync bits mis-sliced against d       (hard match)
     A candidate needs err <= hmax, Cp >= cp_min and Caa >= caa_min. The best Caa + Cp among the
     first qualifying sample and the next two picks the symbol timing (one of four phases) and d.
     The correlator is pipelined so that no stage holds more than one adder plus a small mux.
  4. After sync: one sample in four is sliced against d (no timing or DC tracking within a packet;
     255 bytes at 50 ppm drift 0.4 samples).

The sync word has 32 bits, or 16 (`short`): then the 8 preamble bits are those right before the 16, the soft threshold
is halved and no sync bit may be wrong (16 bits are still found in noise now and then, as by any receiver without a
carrier-sense gate: the reader of the frames has to expect some that are not). The 8 preamble bits alternate; BleRx
asks for BLE's order of them (the first is the sync word's first bit), GfskSync takes either. The thresholds are those
of a modulation index of 0.5.
"""
import math
from types import SimpleNamespace

from amaranth import *
from amaranth.hdl import ResetInserter
from amaranth.lib import wiring, memory
from amaranth.lib.wiring import In, Out

from .logenc import log_encode
from .tunable_ddc import RATIOS, TunableDdc

CORDIC_ITERS = 12
CORDIC_ATAN = [int(round(math.atan(2.0 ** -k) / math.pi * 32768)) for k in range(CORDIC_ITERS)]
HMAX, CP_MIN, CAA_MIN = 4, 1600, 9000
MIN_CLOCKS = 27                              # between input strobes


def gfsk_front(m, *, i_in, q_in, stb_in, aa, a0, sof, rssi, on_commit=(), hmax=HMAX, cp_min=CP_MIN, caa_min=CAA_MIN, short=None):
    """Steps 1 to 4 into m (domain sync). aa: the sync word, a registered 32-bit signal, bit k = the k-th bit on air
    (short: bits 0-15); a0: the first preamble bit; sof, rssi: signals to drive at a sync (sof for one clock);
    on_commit: more statements for that clock; short: None (32 bits always, and the preamble in a0's order only) or a
    signal (high: 16 bits; either order of the preamble then, at both lengths). Returns what the caller
    goes on with: `searching` (to set again when its frame ends; with `cand` cleared too to give one up), and the
    sliced bit `braw` with its strobe `bv` (to be used with ~searching)."""
    if short is None:
        first, first4, last = 156, 152, 20
        cp_ok = lambda Cp: Cp >= cp_min
    else:
        # short: the correlator's window starts 16 symbols later and has 16 fewer
        first, first4, last = Mux(short, 92, 156), Mux(short, 88, 152), Mux(short, 12, 20)
        # any 8 alternating bits will do as the preamble, whichever comes first
        cp_ok = lambda Cp: (Cp >= cp_min) | (Cp <= -cp_min)
        # 16 bits with two errors allowed are found in noise every few hundred samples: none allowed
        hmax, caa_min = Mux(short, 0, hmax), Mux(short, caa_min // 2, caa_min)

    # ---------------------------------------------------------------- 1. CORDIC
    W = 20
    cx = Signal(signed(W)); cy = Signal(signed(W)); cz = Signal(16)
    cit = Signal(range(CORDIC_ITERS)); crun = Signal(); cdone = Signal()
    atan = Array(Const(a, 16) for a in CORDIC_ATAN)
    xi = Signal(signed(W)); yi = Signal(signed(W))
    m.d.comb += [xi.eq(i_in << 2), yi.eq(q_in << 2)]
    xs = Signal(signed(W)); ys = Signal(signed(W)); at = Signal(16); up = Signal(); chalf = Signal()
    m.d.sync += cdone.eq(0)
    with m.If(stb_in):
        neg = i_in[-1]
        m.d.sync += [
            cx.eq(Mux(neg, -xi, xi)), cy.eq(Mux(neg, -yi, yi)), cz.eq(Mux(neg, 0x8000, 0)),
            cit.eq(0), crun.eq(1), chalf.eq(0),
        ]
    with m.Elif(crun):
        # two clocks per iteration: (1) barrel shifts and direction registered, (2) add/sub
        m.d.sync += chalf.eq(~chalf)
        with m.If(~chalf):
            m.d.sync += [xs.eq(cx >> cit), ys.eq(cy >> cit), at.eq(atan[cit]), up.eq(~cy[-1])]
        with m.Else():
            with m.If(up):
                m.d.sync += [cx.eq(cx + ys), cy.eq(cy - xs), cz.eq(cz + at)]
            with m.Else():
                m.d.sync += [cx.eq(cx - ys), cy.eq(cy + xs), cz.eq(cz - at)]
            m.d.sync += cit.eq(cit + 1)
            with m.If(cit == CORDIC_ITERS - 1):
                m.d.sync += [crun.eq(0), cdone.eq(1)]

    # ---------------------------------------------------------------- 2. discriminator, rssi
    hist = [Signal(16, name=f"ph{k}") for k in range(4)]
    s = Signal(signed(12)); swr = Signal()
    f4 = Signal(signed(16))
    m.d.comb += f4.eq((cz - hist[3])[:16])
    ema = Signal(signed(22)); ediff = Signal(signed(22)); swr1 = Signal()      # EMA of the magnitude, alpha 1/16
    m.d.sync += [swr.eq(0), swr1.eq(swr)]
    with m.If(cdone):
        m.d.sync += [hist[0].eq(cz)] + [hist[k].eq(hist[k - 1]) for k in range(1, 4)]
        m.d.sync += [s.eq(f4 >> 4), swr.eq(1), ediff.eq(cx - ema)]
    with m.If(swr):
        m.d.sync += ema.eq(ema + (ediff >> 4))       # current sample included from swr + 1

    # ---------------------------------------------------------------- 3. correlator
    m.submodules.mem = mem = memory.Memory(shape=signed(12), depth=256, init=[])
    wp = mem.write_port()
    rda = mem.read_port(domain="sync")
    rdb = mem.read_port(domain="sync")
    wptr = Signal(8); newest = Signal(8)
    m.d.comb += [wp.addr.eq(wptr), wp.data.eq(s), wp.en.eq(swr)]

    searching = Signal(init=1)        # mode: 1 = looking for a packet, 0 = receiving bits

    k = Signal(range(21)); run = Signal(); valid_run = Signal()
    P = Signal(signed(16)); Cp = Signal(signed(17)); Caa = Signal(signed(19)); err = Signal(6)
    # k = 0..3: preamble taps 2k, 2k+1; k = 4: bubble (lets d = P/8 settle); k = 5..20: AA taps.
    # Read addresses are counters (+8 per read, held across the bubble) and the AA bits come out
    # of a local shift register, so no stage has more than one adder plus a small mux.
    ra = Signal(8); rb = Signal(8); aash = Signal(32)
    sph = Signal(2)                   # sample phase (mod 4) of the sample in s / being written
    rph = Signal(2); ema_run = Signal(signed(22))
    with m.If(swr):
        m.d.sync += [sph.eq(sph + 1), rph.eq(sph)]
    with m.If(swr1):
        m.d.sync += ema_run.eq(ema)
        m.d.sync += [wptr.eq(wptr + 1), newest.eq(wptr), k.eq(0), run.eq(1),
                     ra.eq(wptr - first), rb.eq(wptr - first4), aash.eq(aa),
                     valid_run.eq(searching), P.eq(0), Cp.eq(0), Caa.eq(0), err.eq(0)]
    with m.Elif(run):
        m.d.sync += k.eq(k + 1)
        with m.If(k != 4):
            m.d.sync += [ra.eq(ra + 8), rb.eq(rb + 8)]
        with m.If(k >= 5):
            m.d.sync += aash.eq(aash >> 2)
        with m.If(k == last):
            m.d.sync += run.eq(0)
    m.d.comb += [rda.addr.eq(ra), rdb.addr.eq(rb)]

    # stage 0 -> A: tags travel with the RAM data
    v0 = Signal(); pre0 = Signal(); t0a = Signal(); t0b = Signal()
    m.d.sync += [v0.eq(run & (k != 4)), pre0.eq(k < 4), t0a.eq(aash[0]), t0b.eq(aash[1])]
    vA = Signal(); preA = Signal(); ta = Signal(); tb = Signal()
    sa = Signal(signed(12)); sb = Signal(signed(12))
    m.d.sync += [vA.eq(v0), preA.eq(pre0), ta.eq(t0a), tb.eq(t0b), sa.eq(rda.data), sb.eq(rdb.data)]

    # stage B1: one subtract per term (both signs computed, the template bit picks one)
    d = Signal(signed(13))
    m.d.comb += d.eq(P >> 3)
    vB = Signal(); preB = Signal(); tBa = Signal(); tBb = Signal()
    pre_sum = Signal(signed(14)); pre_cor = Signal(signed(14))
    va = Signal(signed(14)); vb = Signal(signed(14))
    # preamble bit m = a0 ^ (m & 1): even taps (port a) carry a0, odd taps (port b) carry ~a0
    m.d.sync += [
        vB.eq(vA), preB.eq(preA), tBa.eq(ta), tBb.eq(tb),
        pre_sum.eq(sa + sb),
        pre_cor.eq(Mux(a0, sa - sb, sb - sa)),
        va.eq(Mux(ta, sa - d, d - sa)),
        vb.eq(Mux(tb, sb - d, d - sb)),
    ]
    # stage C (preamble): accumulate straight from B1, so d is final before the first AA term
    with m.If(vB & preB):
        m.d.sync += [P.eq(P + pre_sum), Cp.eq(Cp + pre_cor)]

    # stage B2 (AA): pair sum and bit errors. Sliced bit = (s - d > 0); with v = +-(s - d):
    # template 1 errs when v <= 0, template 0 errs when v < 0.
    vB2 = Signal(); aa_cor = Signal(signed(15)); errs = Signal(2)
    ea_bad = Mux(tBa, va <= 0, va < 0)
    eb_bad = Mux(tBb, vb <= 0, vb < 0)
    m.d.sync += [vB2.eq(vB & ~preB), aa_cor.eq(va + vb), errs.eq(ea_bad + eb_bad)]
    # stage C (AA)
    with m.If(vB2):
        m.d.sync += [Caa.eq(Caa + aa_cor), err.eq(err + errs)]

    # addressed in cycle c -> RAM out c+1 -> A c+2 -> B1 c+3 -> B2 c+4 -> accumulated c+5
    lastA = Signal(); lastB = Signal(); lastC = Signal(); lastD = Signal(); lastE = Signal()
    m.d.sync += [lastA.eq(run & (k == last)), lastB.eq(lastA), lastC.eq(lastB), lastD.eq(lastC),
                 lastE.eq(lastD)]
    rph_d = Signal(2); ema_d = Signal(signed(22))
    with m.If(lastE):
        m.d.sync += [rph_d.eq(rph), ema_d.eq(ema_run)]

    # decision: thresholds and metric registered, then the comparison with the best so far
    dec0 = Signal(); ok = Signal(); metric = Signal(signed(20)); dcur = Signal(signed(13))
    m.d.sync += [
        dec0.eq(lastE & valid_run),
        ok.eq((err <= hmax) & cp_ok(Cp) & (Caa >= caa_min)),
        metric.eq(Caa + Cp),
        dcur.eq(d),
    ]
    dec = Signal(); gt = Signal(); ok1 = Signal(); metric1 = Signal(signed(20)); dcur1 = Signal(signed(13))
    best = Signal(signed(20))
    m.d.sync += [dec.eq(dec0), gt.eq(metric > best), ok1.eq(ok), metric1.eq(metric), dcur1.eq(dcur)]

    # ---------------------------------------------------------------- candidate / sync
    cand = Signal(); ccnt = Signal(2)
    bd = Signal(signed(13)); bph = Signal(2)
    dc = Signal(signed(13)); tgt_ph = Signal(2)

    m.d.sync += sof.eq(0)

    with m.If(dec & searching):
        upd = Signal()
        m.d.comb += upd.eq(ok1 & gt)
        with m.If(~cand):
            with m.If(ok1):
                m.d.sync += [cand.eq(1), ccnt.eq(1), best.eq(metric1), bph.eq(rph_d), bd.eq(dcur1)]
        with m.Else():
            with m.If(upd):
                m.d.sync += [best.eq(metric1), bph.eq(rph_d), bd.eq(dcur1)]
            with m.If(ccnt == 2):
                # commit on sample n0+2. The first PDU bit is at n_best + 4 >= n0 + 4, i.e. the
                # next sample with the best one's phase; sample n0+3 never has that phase, so
                # the commit only has to land before sample n0+4 is written.
                m.d.sync += [
                    cand.eq(0), searching.eq(0), sof.eq(1), rssi.eq(log_encode(ema_d.as_unsigned()[:21])),
                    dc.eq(Mux(upd, dcur1, bd)), tgt_ph.eq(Mux(upd, rph_d, bph)),
                    *on_commit,
                ]
            with m.Else():
                m.d.sync += ccnt.eq(ccnt + 1)

    # ---------------------------------------------------------------- 4. bits
    bv = Signal(); braw = Signal()
    m.d.sync += bv.eq(0)
    with m.If(swr & ~searching & (sph == tgt_ph)):
        m.d.sync += [bv.eq(1), braw.eq(s > dc)]
    return SimpleNamespace(searching=searching, cand=cand, bv=bv, braw=braw)


class GfskSync(wiring.Component):
    """The front end alone: complex samples in, the bits after each sync word out (`sof`, then `bit` with `bit_stb`)
    until `end`, which returns it to its search (a framer's `done`)."""
    def __init__(self, hmax=HMAX, cp_min=CP_MIN, caa_min=CAA_MIN):
        self.hmax, self.cp_min, self.caa_min = hmax, cp_min, caa_min
        super().__init__({
            "i_in": In(signed(16)), "q_in": In(signed(16)), "stb_in": In(1),
            "sync": In(32), "short": In(1),
            "sof": Out(1), "bit": Out(1), "bit_stb": Out(1), "rssi": Out(16), "end": In(1),
        })

    def elaborate(self, platform):
        m = Module()
        aa = Signal(32); short = Signal()                      # registered here: they come from far away
        m.d.sync += [aa.eq(self.sync), short.eq(self.short)]
        f = gfsk_front(m, i_in=self.i_in, q_in=self.q_in, stb_in=self.stb_in, aa=aa, a0=aa[0], sof=self.sof, rssi=self.rssi,
                       hmax=self.hmax, cp_min=self.cp_min, caa_min=self.caa_min, short=short)
        m.d.comb += [self.bit.eq(f.braw), self.bit_stb.eq(f.bv & ~f.searching)]
        with m.If(self.end & ~f.searching):
            m.d.sync += [f.searching.eq(1), f.cand.eq(0)]
        return m


# ---------------------------------------------------------------------------------------------------- framer
# What follows the sync word differs per radio family, and GfskFramer covers the common shapes:
#
#   whitening   the data XORed with a maximal-length sequence: a right-shifting Galois LFSR of up to 9 bits,
#               `wh_mask` (0 = no whitening) and `wh_init`; `whitening()` below gives both for BLE and for PN9
#   bit order   `msb_first`: the first bit on air is bit 7 of its byte (else bit 0)
#   length      `len_fixed`: every frame is `len_value` bytes. Otherwise the byte at index `len_off` is a length
#               field: the frame is len_off + 1 + (field & len_mask) + len_add bytes, cut at `len_value` (`over`)
#
# There is no CRC here: polynomial, width, coverage and byte order differ too much to be worth fabric, and a CPU checks
# a frame's CRC in tens of microseconds. `done` pulses with the last byte; wired to GfskSync's `end` it returns the
# receiver to its search. `frame_model` is the block bit for bit; the tests compare the two.

LEN_BITS = 10


def lfsr_bits(n, mask, init):
    """n bits of the whitening sequence (the block's LFSR: out = bit 0; shift right; XOR mask when out was 1)"""
    out, l = [], init
    for _ in range(n):
        o = l & 1
        out.append(o)
        l = (l >> 1) ^ (mask if o else 0)
    return out


def whitening(kind, channel_index=37):
    """(wh_mask, wh_init) for "ble" (x^7 + x^4 + 1, seeded with the channel index) or "pn9" (x^9 + x^5 + 1, all
    ones: the CC1101 / CC2500 family's data whitening)"""
    if kind == "ble":
        return 0x44, 0x40 | (channel_index & 0x3F)
    if kind == "pn9":
        return 0x108, 0x00F          # the Galois form of that Fibonacci register: same bits (tests)
    raise ValueError(kind)


def frame_model(bits, wh_mask=0, wh_init=0, msb_first=False, len_fixed=False, len_value=255, len_off=0,
                len_mask=0xFF, len_add=0):
    """The bits after a sync -> (bytes, over, bits used): what GfskFramer puts out for one frame"""
    w = lfsr_bits(len(bits), wh_mask, wh_init) if wh_mask else [0] * len(bits)
    total = len_value if len_fixed else None
    out = bytearray()
    over = False
    for n in range(0, len(bits) - len(bits) % 8, 8):
        b = [bits[n + k] ^ w[n + k] for k in range(8)]
        byte = sum(v << (7 - k if msb_first else k) for k, v in enumerate(b))
        out.append(byte)
        if total is None and len(out) == len_off + 1:
            total = len_off + 1 + (byte & len_mask) + len_add
            if total > len_value:
                total, over = len_value, True
        if total is not None and len(out) >= total:
            return bytes(out), over, n + 8
    return bytes(out), over, len(bits) - len(bits) % 8


class GfskFramer(wiring.Component):
    def __init__(self):
        super().__init__({
            "start": In(1),                   # a sync was found (GfskSync.sof): the next bit is the frame's first
            "bit": In(1), "bit_stb": In(1),
            "wh_mask": In(9), "wh_init": In(9), "msb_first": In(1),
            "len_fixed": In(1), "len_value": In(LEN_BITS), "len_off": In(4), "len_mask": In(8), "len_add": In(8),
            "data": Out(8), "stb": Out(1), "sof": Out(1), "eof": Out(1), "over": Out(1),
            "done": Out(1),                   # with the last byte: to GfskSync.end
            "busy": Out(1),
        })

    def elaborate(self, platform):
        m = Module()
        lfsr = Signal(9); sr = Signal(8); bitcnt = Signal(3)
        count = Signal(LEN_BITS)              # bytes put out so far
        total = Signal(LEN_BITS); known = Signal(); first = Signal()
        m.d.sync += [self.stb.eq(0), self.sof.eq(0), self.eof.eq(0), self.done.eq(0)]

        db = Signal(); byte = Signal(8)
        m.d.comb += db.eq(self.bit ^ (lfsr[0] & (self.wh_mask != 0)))
        m.d.comb += byte.eq(Mux(self.msb_first, Cat(db, sr[:7]), Cat(sr[1:], db)))
        field = Signal(LEN_BITS + 1)
        m.d.comb += field.eq(self.len_off + 1 + (byte & self.len_mask) + self.len_add)

        with m.If(self.bit_stb & self.busy):
            m.d.sync += lfsr.eq((lfsr >> 1) ^ Mux(lfsr[0], self.wh_mask, 0))
            m.d.sync += [sr.eq(byte), bitcnt.eq(bitcnt + 1)]
            with m.If(bitcnt == 7):
                last = Signal()
                # the length as known after this byte: fixed, already read, or read from this very byte
                here = Signal(LEN_BITS)
                m.d.comb += here.eq(Mux(field > self.len_value, self.len_value, field))
                reads = ~known & (count == self.len_off)
                m.d.comb += last.eq(Mux(known, count + 1 >= total, reads & (count + 1 >= here)))
                m.d.sync += [self.data.eq(byte), self.stb.eq(1), self.sof.eq(first), first.eq(0), count.eq(count + 1)]
                with m.If(reads):
                    m.d.sync += [total.eq(here), known.eq(1), self.over.eq(field > self.len_value)]
                with m.If(last):
                    m.d.sync += [self.eof.eq(1), self.done.eq(1), self.busy.eq(0)]
        # a sync starts a frame; it wins over the end of the one before
        with m.If(self.start):
            m.d.sync += [self.busy.eq(1), lfsr.eq(self.wh_init), bitcnt.eq(0), count.eq(0), first.eq(1),
                         known.eq(self.len_fixed), total.eq(self.len_value), self.over.eq(0)]
        return m


class GfskRx(wiring.Component):
    """TunableDdc -> GfskSync -> GfskFramer: one receiver for a carrier anywhere in the input band, at a symbol rate
    of the DDC's output rate / 4 (`ratio` from 16 up: GfskSync needs MIN_CLOCKS clocks a sample at two clocks an
    input sample), or / 2 with `midpoints`: the mean of every two DDC samples goes in between them (`ratio` from 30
    up), which reaches symbol rates that a quarter of no DDC rate is, such as 1 Mbit/s from 60 MS/s. Everything is in
    reset while `on` is low. The frame comes out as `sof` at the sync, bytes on `data` / `stb`, and `eof` with the
    last byte, when `ok` says that it was not cut at the longest length. `inc`, `ratio`, `gain`: TunableDdc's; the
    others: GfskSync's and GfskFramer's."""
    def __init__(self):
        super().__init__({
            "i_in": In(signed(12)), "q_in": In(signed(12)), "stb_in": In(1),
            "on": In(1), "inc": In(32), "ratio": In(4), "gain": In(3), "midpoints": In(1),
            "sync": In(32), "short": In(1),
            "wh_mask": In(9), "wh_init": In(9), "msb_first": In(1), "len_fixed": In(1), "len_value": In(LEN_BITS),
            "len_off": In(4), "len_mask": In(8), "len_add": In(8),
            "sof": Out(1), "data": Out(8), "stb": Out(1), "eof": Out(1), "ok": Out(1), "rssi": Out(16),
        })

    def elaborate(self, platform):
        m = Module()
        off = Signal()
        m.d.comb += off.eq(~self.on)
        m.submodules.ddc = ddc = ResetInserter(off)(TunableDdc())
        m.submodules.rx = rx = ResetInserter(off)(GfskSync())
        m.submodules.fr = fr = ResetInserter(off)(GfskFramer())
        # the front end's samples: the DDC's, or with midpoints each DDC sample's mean with the one before it at once and the
        # sample itself half a DDC period (the ratio in clocks: the input strobes every second clock) later
        fi = Signal(signed(16)); fq = Signal(signed(16)); fs = Signal()
        pi = Signal(signed(16)); pq = Signal(signed(16)); wait = Signal(range(256)); late = Signal()
        half = Array(Const(r, 8) for r in RATIOS)[self.ratio]
        m.d.sync += fs.eq(0)
        with m.If(off):
            m.d.sync += late.eq(0)
        with m.Elif(ddc.stb):
            m.d.sync += [pi.eq(ddc.i), pq.eq(ddc.q), fs.eq(1)]
            with m.If(self.midpoints):
                m.d.sync += [fi.eq((ddc.i + pi) >> 1), fq.eq((ddc.q + pq) >> 1), late.eq(1), wait.eq(half)]
            with m.Else():
                m.d.sync += [fi.eq(ddc.i), fq.eq(ddc.q)]
        with m.Elif(late):
            m.d.sync += wait.eq(wait - 1)
            with m.If(wait == 1):
                m.d.sync += [fi.eq(pi), fq.eq(pq), fs.eq(1), late.eq(0)]
        m.d.comb += [
            ddc.i_in.eq(self.i_in), ddc.q_in.eq(self.q_in), ddc.stb_in.eq(self.stb_in), ddc.inc.eq(self.inc),
            ddc.ratio.eq(self.ratio), ddc.gain.eq(self.gain),
            rx.i_in.eq(fi), rx.q_in.eq(fq), rx.stb_in.eq(fs), rx.sync.eq(self.sync), rx.short.eq(self.short),
            rx.end.eq(fr.done),
            fr.start.eq(rx.sof), fr.bit.eq(rx.bit), fr.bit_stb.eq(rx.bit_stb),
            fr.wh_mask.eq(self.wh_mask), fr.wh_init.eq(self.wh_init), fr.msb_first.eq(self.msb_first),
            fr.len_fixed.eq(self.len_fixed), fr.len_value.eq(self.len_value), fr.len_off.eq(self.len_off),
            fr.len_mask.eq(self.len_mask), fr.len_add.eq(self.len_add),
            self.sof.eq(rx.sof), self.stb.eq(fr.stb), self.data.eq(fr.data), self.eof.eq(fr.eof), self.ok.eq(~fr.over),
            self.rssi.eq(rx.rssi),
        ]
        return m
