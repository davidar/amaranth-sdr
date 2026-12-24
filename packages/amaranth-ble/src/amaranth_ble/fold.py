"""BleRxBank: one pipelined BLE receiver serving every bin of a channeliser bank in turn (a folded BleRx).

A `ChannelBank("ble")` delivers its 30 bins as one time-multiplexed bus, one bin per clock, each bin every 30
clocks (4 MS/s per bin at 120 MHz). One BleRx per bin latches one clock in 30 and then grinds through about 27 clocks
of iterative CORDIC and serial correlator. BleRxBank turns that around: one fully pipelined datapath takes one
(bin, sample) per clock, and everything a BleRx keeps in registers is kept per bin in RAM (amaranth_dsp.fold).
Per bin, the result is BleRx: the same arithmetic step for step, so the same frames, bytes, CRC verdicts and RSSI,
sample for sample (tests/test_fold.py runs N BleRx and one BleRxBank on the same bins and compares every event).

Pipeline (clock numbers from the input register; one adder level per stage, like BleRx's own pipeline):

   0      input register: i, q, bin, valid, the bin's hold bit
   1-13   vectoring CORDIC, unrolled: negate into the right half plane, then 12 add/subtract stages
   12-14  per-bin front state (BinState "front": last four phases, magnitude EMA, sample phase): read at 12,
          written at 14. s[n] = (phi[n] - phi[n-4]) >> 4 and the EMA update exactly as BleRx.
   13-15  correlator rows: per (bin, sample phase) a 480-bit row holding the 40 same-phase samples the correlator
          reads (n, n-4, ..., n-156). Read at 13, shifted (oldest out, s[n] in) into a register at 14 and written
          back from it at 15. The same row comes back 4 samples = 4m clocks later.
   14-22  detector arithmetic, all 40 taps in parallel:
            P  = sum of the 8 preamble taps, d = P >> 3, Cp = preamble taps against +-1 (the AA's bit 0 picks the
                 preamble polarity)
            Caa = sum over the 32 AA taps of +-(t - d) = sum(+-t) - d * sum(+-1), computed as
                  sum(t XOR m) + zeros(aa) - d * (2 * ones(aa) - 32)   (m = all ones where the AA bit is 0)
            err = number of AA taps with (t > d) != the AA bit
          an exact integer identity for BleRx's per-tap sums, so the decision values are BleRx's.
   22-24  per-bin decision and bit state (BinState "link": candidate, sync, dewhitening LFSR, CRC, byte and length
          counters, header guard): read at 22, updated and written at 24. Every visit is one BleRx sample: a
          search sample (candidate / commit) or a bit sample (slice against the DC estimate, dewhiten, CRC).
   25-28  output registers, three lanes with one event record per clock each: syncs (sof_tag, sof, rssi) at 25,
          bytes and CRC ends (tag, stb / eof, data, crc_ok) at 27, header-guard aborts (abort_tag, aborted,
          aborted_type) at 28, one clock after the byte that broke the rule

Timing: every event leaves in the same clock as a BleRx (GuardedBleRx) listening to that bin's strobe on the same
bus would raise it. Bytes and CRC ends come LATENCY = 28 clocks after the deciding sample was on the bus; a sync
(sof, with its rssi) is reported on the bin's next sample, one sample after the deciding one, as BleRx reports it;
an abort's end comes on the abort lane one clock after the header byte, as GuardedBleRx's. Two of the output
registers are there only for this alignment. Consumers can therefore swap N receivers for the bank without
moving a single timestamp.

The read-to-write distance of every per-bin state is at most 2 clocks (rows: 2 clocks, 4 samples apart), so any
bank with at least 3 bins, or any input in which the same bin never comes back within 3 clocks, is served; the
datapath takes a sample every clock, there is no other rate limit. (BleRx's own alignment above assumes its bins
are 30 clocks apart, as on the 30-bin bank; the per-bin results do not depend on it.)

Configuration is looked up per bin, not held in registers per bin (`aa_bin` / `aa`: combinational lookup, sampled in
the clock it is presented; `cfg_bin` / crc_init, channel_index, adv: the same). An integrator keeps them in a small
table (LUT RAM) written by its own command path, or drives constants. `hold` is one bit per bin: a held bin is a
BleRx in reset (its state is cleared on every visit; its correlator rows are cleared too, see below).

Header guard (`guard=True`, the rules in guard.py): abort at the type or length byte, then back to sync search.

Differences from N separate BleRx, all deliberate:
  - after a hold, the bin's correlator rows are cleared (on four visits, one per sample phase), so the bin starts
    exactly as a BleRx at power-up. BleRx's ring RAM is not reset, so a reset BleRx sees stale samples for its first
    160 samples; the folded bin sees zeros.
  - configuration is read when used (AA at the correlator, CRC init and channel index at sync), as BleRx reads its
    registered copies: a configuration change while a frame is in flight takes effect at the same points.
  - a sync decided in a sample whose next sample finds the bin held is not reported (BleRx's would be cut by its
    reset in the same window).
"""
from amaranth import *
from amaranth.lib import data, memory, wiring
from amaranth.lib.wiring import In, Out

from amaranth_dsp.fold import BinState, check_schedule
from amaranth_dsp.logenc import log_encode

from .model import CORDIC_ITERS, CORDIC_ATAN
from .rx import AA_ADV
from .guard import DATA_MAX_DEFAULT, adv_len_expr, aux_type_expr, ext_hdr_need_expr

FRONT = data.StructLayout({"h0": 16, "h1": 16, "h2": 16, "h3": 16, "ema": signed(22), "sph": 2})
LINK = data.StructLayout({
    "searching": 1, "cand": 1, "ccnt": 2, "best": signed(20), "bph": 2, "bd": signed(13),
    "dc": signed(13), "tgt_ph": 2, "wl": 7, "crc": 24, "sr": 8, "bitcnt": 3, "bytecnt": 9, "length": 8,
    "in_crc": 1, "crc_cnt": 5, "mism": 1, "hdr0": 8, "on_adv": 1, "pend_sof": 1, "rssi": 8,
})
# with the extended-header rule (aux_ext): the Extended Header Length kept from octet 2 to octet 3, at the end so
# every other field keeps its offset
LINK_EXT = data.StructLayout({**{name: f.shape for name, f in LINK}, "ehl": 6})
LATENCY = 28          # clocks from a sample on the bus to its stb / eof on the outputs (sof: one sample later)
TAPS = 40


def _delay(m, sig, n, name):
    """sig delayed by n clocks (a chain of registers)."""
    for k in range(n):
        r = Signal.like(sig, name=f"{name}_d{k + 1}")
        m.d.sync += r.eq(sig)
        sig = r
    return sig


class BleRxBank(wiring.Component):
    """Folded BLE receiver for an m-bin bank.

    m:          bins on the bus (ChannelBank("ble").m = 30)
    hmax, cp_min, caa_min: BleRx's detector thresholds
    guard:      header guard (guard.py) on; off = BleRx exactly (no aborts)
    aux_only:   with guard, the type rule for data channels on the advertising access address
    aux_ext:    with aux_only, the extended-header rule on the same channels (guard.py); None = follow aux_only.
                Off: the netlist this class built before the option existed. On, the link state is LINK_EXT
                (`link_layout`), six bits wider.
    """

    def __init__(self, m=30, hmax=4, cp_min=1600, caa_min=9000, guard=True, aux_only=True, aux_ext=None):
        assert m >= 3, "the per-bin state is read and written 2 clocks apart: a bin may come back after 3 clocks"
        aux_ext = bool(guard and aux_only) if aux_ext is None else bool(aux_ext)
        assert not (aux_ext and not (guard and aux_only)), "aux_ext needs guard and aux_only"
        self.m = m
        self.hmax, self.cp_min, self.caa_min = hmax, cp_min, caa_min
        self.guard, self.aux_only, self.aux_ext = guard, aux_only, aux_ext
        self.link_layout = LINK_EXT if aux_ext else LINK
        self.latency = LATENCY
        super().__init__({
            "i_in": In(signed(16)), "q_in": In(signed(16)), "stb_in": In(1), "bin_in": In(range(m)),
            "hold": In(m),
            "aa_bin": Out(range(m)), "aa": In(32, init=AA_ADV),
            "cfg_bin": Out(range(m)), "crc_init": In(24, init=0x555555), "channel_index": In(6, init=37),
            "adv": In(1, init=1), "max_len": In(8, init=DATA_MAX_DEFAULT),
            # three lanes (tags), because the events come from different depths so two bins can report in one clock:
            "sof_tag": Out(range(m)), "sof": Out(1), "rssi": Out(16),      # syncs
            "tag": Out(range(m)), "valid": Out(1),                         # bytes and CRC ends
            "stb": Out(1), "eof": Out(1), "data": Out(8), "crc_ok": Out(1),
            # header guard aborts: the end of the aborted frame, one clock after its last byte (a second lane)
            "abort_tag": Out(range(m)), "aborted": Out(1), "aborted_type": Out(1),
        })

    def elaborate(self, platform):
        m = Module()
        M = self.m
        # stage registers that travel with every sample: valid, bin, hold (index = clock number)
        v = [Signal(name="v0")]; b = [Signal(range(M), name="b0")]; h = [Signal(name="h0")]
        m.d.sync += [v[0].eq(self.stb_in), b[0].eq(self.bin_in), h[0].eq(self.hold.bit_select(self.bin_in, 1))]
        for k in range(1, LATENCY):
            v.append(Signal(name=f"v{k}")); b.append(Signal(range(M), name=f"b{k}")); h.append(Signal(name=f"h{k}"))
            m.d.sync += [v[k].eq(v[k - 1]), b[k].eq(b[k - 1]), h[k].eq(h[k - 1])]
        i0 = Signal(signed(16)); q0 = Signal(signed(16))
        m.d.sync += [i0.eq(self.i_in), q0.eq(self.q_in)]

        # ---------------------------------------------------------------- 1. CORDIC, unrolled (clocks 1-13)
        W = 20
        xi = Signal(signed(W)); yi = Signal(signed(W))
        m.d.comb += [xi.eq(i0 << 2), yi.eq(q0 << 2)]
        cx = Signal(signed(W), name="cx0"); cy = Signal(signed(W), name="cy0"); cz = Signal(16, name="cz0")
        neg = i0[-1]
        m.d.sync += [cx.eq(Mux(neg, -xi, xi)), cy.eq(Mux(neg, -yi, yi)), cz.eq(Mux(neg, 0x8000, 0))]
        for it in range(CORDIC_ITERS):
            nx = Signal(signed(W), name=f"cx{it + 1}"); ny = Signal(signed(W), name=f"cy{it + 1}")
            nz = Signal(16, name=f"cz{it + 1}")
            up = ~cy[-1]
            m.d.sync += [nx.eq(Mux(up, cx + (cy >> it), cx - (cy >> it))),
                         ny.eq(Mux(up, cy - (cx >> it), cy + (cx >> it))),
                         nz.eq(Mux(up, cz + CORDIC_ATAN[it], cz - CORDIC_ATAN[it]))]
            cx, cy, cz = nx, ny, nz
        # cx, cz: magnitude and phase of the sample now at clock 13

        # ---------------------------------------------------------------- 2. discriminator, EMA (clocks 12-14)
        m.submodules.front = fr = BinState(FRONT, M, name="front")
        check_schedule(12, 14, 3)
        m.d.comb += fr.rd_bin.eq(b[12])
        f = fr.rd                                             # bin b[13]'s front state, during clock 13
        s14 = Signal(signed(12)); ediff = Signal(signed(22)); ema14 = Signal(signed(22)); sph14 = Signal(2)
        hist14 = [Signal(16, name=f"hist14_{k}") for k in range(4)]
        f4 = Signal(signed(16))
        m.d.comb += f4.eq((cz - f.h3)[:16])
        m.d.sync += [s14.eq(f4 >> 4), ediff.eq(cx - f.ema), ema14.eq(f.ema), sph14.eq(f.sph),
                     hist14[0].eq(cz), hist14[1].eq(f.h0), hist14[2].eq(f.h1), hist14[3].eq(f.h2)]
        ema_new = Signal(signed(22))
        m.d.comb += ema_new.eq(ema14 + (ediff >> 4))
        m.d.comb += [fr.wr_bin.eq(b[14]), fr.wr_en.eq(v[14]), fr.wr.sph.eq(sph14 + 1)]
        with m.If(~h[14]):
            m.d.comb += [fr.wr.h0.eq(hist14[0]), fr.wr.h1.eq(hist14[1]), fr.wr.h2.eq(hist14[2]),
                         fr.wr.h3.eq(hist14[3]), fr.wr.ema.eq(ema_new)]
        # held: phases and EMA cleared; the sample phase keeps counting, so the four rows of the bin get cleared

        # ---------------------------------------------------------------- 3. correlator rows (clocks 13-14)
        bb = max(1, (M - 1).bit_length())
        m.submodules.rows = rows = memory.Memory(shape=12 * TAPS, depth=4 << bb, init=[])
        rrd = rows.read_port(domain="sync")
        check_schedule(13, 15, 4 * 3)                         # a row comes back after 4 samples of its bin
        rwr = rows.write_port()
        raddr14 = Signal(bb + 2)
        m.d.comb += rrd.addr.eq(Cat(f.sph, b[13]))
        m.d.sync += raddr14.eq(Cat(f.sph, b[13]))
        old = [rrd.data[12 * k:12 * k + 12].as_signed() for k in range(TAPS)]     # during clock 14
        # the shifted row, registered: these are the taps of sample n (clock 15) and the data written back in
        # clock 15 (a held bin writes zeros: the register's synchronous clear, no multiplexer)
        row15 = Signal(12 * TAPS); raddr15 = Signal(bb + 2)
        m.d.sync += [row15.eq(Cat(*old[1:], s14)), raddr15.eq(raddr14)]
        with m.If(h[14]):
            m.d.sync += row15.eq(0)
        m.d.comb += [rwr.addr.eq(raddr15), rwr.data.eq(row15), rwr.en.eq(v[15])]
        t15 = [row15[12 * k:12 * k + 12].as_signed() for k in range(TAPS)]          # taps of sample n, clock 15
        # preamble taps 0-7 are old[1..8] (they do not include s[n]): their sums start at clock 14
        pe = [Signal(signed(13), name=f"pe{k}") for k in range(4)]
        m.d.sync += [pe[0].eq(old[1] + old[3]), pe[1].eq(old[5] + old[7]),
                     pe[2].eq(old[2] + old[4]), pe[3].eq(old[6] + old[8])]

        # ---------------------------------------------------------------- 4. detector arithmetic (clocks 14-22)
        aa15 = Signal(32)
        m.d.comb += self.aa_bin.eq(b[14])
        m.d.sync += aa15.eq(self.aa)
        # clock 15: E, O; AA-tap sums level 1 (t XOR mask); popcount of the AA by nibbles; on_adv
        E = Signal(signed(14)); O = Signal(signed(14))
        m.d.sync += [E.eq(pe[0] + pe[1]), O.eq(pe[2] + pe[3])]
        u = [Signal(signed(12), name=f"u{j}") for j in range(32)]
        for j in range(32):
            m.d.comb += u[j].eq(t15[8 + j] ^ Mux(aa15[j], 0, -1))
        lvl = [Signal(signed(13), name=f"tl1_{k}") for k in range(16)]
        m.d.sync += [lvl[k].eq(u[2 * k] + u[2 * k + 1]) for k in range(16)]
        nib = [Signal(3, name=f"nib{k}") for k in range(8)]
        m.d.sync += [nib[k].eq(sum(aa15[4 * k + j] for j in range(4))) for k in range(8)]
        a0_16 = Signal(); on_adv16 = Signal(); aa16 = Signal(32)
        m.d.sync += [a0_16.eq(aa15[0]), on_adv16.eq(aa15 == AA_ADV), aa16.eq(aa15)]
        # clock 16: P, E - O; level 2; popcount
        P = Signal(signed(16)); Dd = Signal(signed(16))
        m.d.sync += [P.eq(E + O), Dd.eq(E - O)]
        lvl2 = [Signal(signed(14), name=f"tl2_{k}") for k in range(8)]
        m.d.sync += [lvl2[k].eq(lvl[2 * k] + lvl[2 * k + 1]) for k in range(8)]
        pc = Signal(6)
        m.d.sync += pc.eq(sum(nib))
        t16 = [_delay(m, t15[8 + j], 1, f"ta{j}") for j in range(32)]
        a0_17 = _delay(m, a0_16, 1, "a0"); aa17 = _delay(m, aa16, 1, "aa")
        # clock 17: d = P >> 3 and the AA-tap slicing against it; Cp; level 3
        t17 = [_delay(m, t16[j], 1, f"tb{j}") for j in range(32)]
        d = Signal(signed(13))
        m.d.comb += d.eq(P >> 3)
        errb = Signal(32); Cp = Signal(signed(17)); d18 = Signal(signed(13))
        m.d.sync += [errb[j].eq((t17[j] > d) != aa17[j]) for j in range(32)]
        m.d.sync += [Cp.eq(Mux(a0_17, Dd, -Dd)), d18.eq(d)]
        lvl3 = [Signal(signed(15), name=f"tl3_{k}") for k in range(4)]
        lvl2d = lvl2       # level 2 registered at clock 17 start
        m.d.sync += [lvl3[k].eq(lvl2d[2 * k] + lvl2d[2 * k + 1]) for k in range(4)]
        pc18 = _delay(m, pc, 1, "pc")
        # clock 18: error popcount by nibbles; level 4; d * (2 * ones - 32)
        enib = [Signal(3, name=f"enib{k}") for k in range(8)]
        m.d.sync += [enib[k].eq(sum(errb[4 * k + j] for j in range(4))) for k in range(8)]
        lvl4 = [Signal(signed(16), name=f"tl4_{k}") for k in range(2)]
        m.d.sync += [lvl4[k].eq(lvl3[2 * k] + lvl3[2 * k + 1]) for k in range(2)]
        ksum = Signal(signed(7))
        m.d.comb += ksum.eq((pc18 << 1) - 32)
        prod = Signal(signed(20)); nz19 = Signal(6)
        m.d.sync += [prod.eq(d18 * ksum), nz19.eq(32 - pc18)]
        Cp19 = _delay(m, Cp, 1, "cp")
        # clock 19: error popcount level; T
        e2 = [Signal(5, name=f"e2_{k}") for k in range(2)]
        m.d.sync += [e2[0].eq(sum(enib[0:4])), e2[1].eq(sum(enib[4:8]))]
        T = Signal(signed(20)); prod20 = _delay(m, prod, 1, "prod")
        m.d.sync += T.eq(lvl4[0] + lvl4[1] + nz19)
        Cp20 = _delay(m, Cp19, 1, "cp")
        # clock 20: err; Caa
        err = Signal(6); Caa = Signal(signed(21))
        m.d.sync += [err.eq(e2[0] + e2[1]), Caa.eq(T - prod20)]
        Cp21 = _delay(m, Cp20, 1, "cp")
        # clock 21: thresholds, metric
        ok22 = Signal(); metric22 = Signal(signed(20))
        m.d.sync += [ok22.eq((err <= self.hmax) & (Cp21 >= self.cp_min) & (Caa >= self.caa_min)),
                     metric22.eq(Caa + Cp21)]
        d22 = _delay(m, d18, 4, "dd")
        on_adv22 = _delay(m, on_adv16, 6, "onadv")

        # values of the sample carried to the link stage
        s22 = _delay(m, s14, 8, "s")
        ph22 = _delay(m, sph14, 8, "ph")
        rssi15 = Signal(8)
        m.d.sync += rssi15.eq(log_encode(ema_new.as_unsigned()[:21]))
        rssi22 = _delay(m, rssi15, 7, "rssi")

        # ---------------------------------------------------------------- 5. link state (clocks 22-24)
        L = self.link_layout
        m.submodules.link = lk = BinState(L, M, init={"searching": 1}, name="link")
        check_schedule(22, 24, 3)
        m.d.comb += [lk.rd_bin.eq(b[22]), self.cfg_bin.eq(b[23])]
        c = lk.rd                                             # during clock 23
        # clock 23: the comparisons, registered with the state
        cur = Signal(L)
        gt = Signal(); braw = Signal(); phm = Signal(); lenhit = Signal()
        ok24 = _delay(m, ok22, 2, "ok"); metric24 = _delay(m, metric22, 2, "metric"); d24 = _delay(m, d22, 2, "d")
        s23 = _delay(m, s22, 1, "s"); ph23 = _delay(m, ph22, 1, "ph")
        metric23 = _delay(m, metric22, 1, "metric_c")
        ph24 = _delay(m, ph23, 1, "ph"); rssi24 = _delay(m, rssi22, 2, "rssi"); on_adv24 = _delay(m, on_adv22, 2, "onadv")
        m.d.sync += [cur.eq(c), gt.eq(metric23 > c.best), braw.eq(s23 > c.dc), phm.eq(ph23 == c.tgt_ph),
                     lenhit.eq((c.bytecnt >= 2) & (c.bytecnt == c.length + 1))]
        ci24 = Signal(24); chn24 = Signal(6); adv24 = Signal(); maxl = Signal(8, init=DATA_MAX_DEFAULT)
        m.d.sync += [ci24.eq(self.crc_init), chn24.eq(self.channel_index), adv24.eq(self.adv), maxl.eq(self.max_len)]

        # clock 24: one BleRx sample for bin b[24]
        nxt = Signal(L)
        m.d.comb += nxt.eq(cur)
        o_sof = Signal(); o_stb = Signal(); o_eof = Signal(); o_data = Signal(8); o_ok = Signal()
        o_ab = Signal(); o_abt = Signal()
        with m.If(cur.pend_sof & ~h[24]):                     # the sync of the previous sample, reported now (BleRx
            m.d.comb += [o_sof.eq(1), nxt.pend_sof.eq(0)]     # reports it one sample after the deciding one)
        wl_init = Cat(Const(1, 1), chn24[5], chn24[4], chn24[3], chn24[2], chn24[1], chn24[0])
        crc_init_rev = Cat(*[ci24[23 - n] for n in range(24)])
        with m.If(h[24]):
            m.d.comb += nxt.eq(L.const({"searching": 1}))
        with m.Elif(cur.searching):
            upd = ok24 & gt
            with m.If(~cur.cand):
                with m.If(ok24):
                    m.d.comb += [nxt.cand.eq(1), nxt.ccnt.eq(1), nxt.best.eq(metric24), nxt.bph.eq(ph24),
                                 nxt.bd.eq(d24)]
            with m.Else():
                with m.If(upd):
                    m.d.comb += [nxt.best.eq(metric24), nxt.bph.eq(ph24), nxt.bd.eq(d24)]
                with m.If(cur.ccnt == 2):
                    m.d.comb += [
                        nxt.pend_sof.eq(1), nxt.rssi.eq(rssi24), nxt.cand.eq(0), nxt.searching.eq(0),
                        nxt.dc.eq(Mux(upd, d24, cur.bd)), nxt.tgt_ph.eq(Mux(upd, ph24, cur.bph)),
                        nxt.wl.eq(wl_init), nxt.crc.eq(crc_init_rev), nxt.bitcnt.eq(0), nxt.bytecnt.eq(0),
                        nxt.in_crc.eq(0), nxt.crc_cnt.eq(0), nxt.mism.eq(0), nxt.length.eq(0),
                        nxt.on_adv.eq(on_adv24),
                    ]
                with m.Else():
                    m.d.comb += nxt.ccnt.eq(cur.ccnt + 1)
        with m.Elif(phm):
            wl = cur.wl; crc = cur.crc; sr = cur.sr
            db = braw ^ wl[6]
            m.d.comb += nxt.wl.eq(Cat(wl[6], wl[0], wl[1], wl[2], wl[3] ^ wl[6], wl[4], wl[5]))
            with m.If(~cur.in_crc):
                nb = db ^ crc[0]
                crc_sh = Cat(crc[1:], Const(0, 1))
                m.d.comb += [nxt.crc.eq(Mux(nb, crc_sh ^ 0xDA6000, crc_sh)), nxt.sr.eq(Cat(sr[1:], db)),
                             nxt.bitcnt.eq(cur.bitcnt + 1)]
                with m.If(cur.bitcnt == 7):
                    byte = Cat(sr[1:], db)
                    m.d.comb += [o_data.eq(byte), o_stb.eq(1), nxt.bytecnt.eq(cur.bytecnt + 1)]
                    with m.If(cur.bytecnt == 1):
                        m.d.comb += nxt.length.eq(byte)
                        with m.If(byte == 0):
                            m.d.comb += nxt.in_crc.eq(1)
                    with m.Elif(lenhit):
                        m.d.comb += nxt.in_crc.eq(1)
                    if self.guard:
                        with m.If(cur.bytecnt == 0):
                            m.d.comb += nxt.hdr0.eq(byte)
                        len_ok = Mux(adv24, adv_len_expr(m, cur.hdr0, byte), byte <= maxl)
                        t_bad = Const(0, 1)
                        if self.aux_only:
                            t_bad = (cur.bytecnt == 0) & cur.on_adv & ~adv24 & ~aux_type_expr(m, byte)
                        l_bad = (cur.bytecnt == 1) & ~len_ok
                        if self.aux_ext:
                            # extended-header rule: octet 1 = length, octet 2 = AdvMode | Extended Header Length,
                            # octet 3 = flags (hdr0 and length are already in the state by then)
                            with m.If(cur.bytecnt == 2):
                                m.d.comb += nxt.ehl.eq(byte[0:6])
                            is_ext = cur.on_adv & ~adv24 & ((cur.hdr0[0:4] == 7) | (cur.hdr0[0:4] == 8))
                            e_bad = is_ext & (((cur.bytecnt == 1) & (byte == 0))
                                              | ((cur.bytecnt == 2) & (byte[0:6] > cur.length - 1))
                                              | ((cur.bytecnt == 3) & (cur.ehl != 0)
                                                 & (ext_hdr_need_expr(byte) > cur.ehl)))
                            t_bad = t_bad | e_bad
                        with m.If(t_bad | l_bad):
                            m.d.comb += [nxt.searching.eq(1), nxt.cand.eq(0), o_ab.eq(1), o_abt.eq(t_bad)]
            with m.Else():
                mm = db ^ crc[0]
                m.d.comb += [nxt.crc.eq(crc >> 1), nxt.crc_cnt.eq(cur.crc_cnt + 1), nxt.mism.eq(cur.mism | mm)]
                with m.If(cur.crc_cnt == 23):
                    m.d.comb += [o_eof.eq(1), o_ok.eq(~(cur.mism | mm)), nxt.searching.eq(1)]
        m.d.comb += [lk.wr_bin.eq(b[24]), lk.wr_en.eq(v[24]), lk.wr.eq(nxt)]

        # ---------------------------------------------------------------- 6. outputs (clocks 25-27)
        # Two register stages more than the datapath needs: they put every event in the same clock as a BleRx
        # (GuardedBleRx) on the same bus would raise it (tests/test_fold.py compares clocks, not just order).
        live = v[24]
        # the sync lane: straight from the link stage (a BleRx raises sof 2 clocks before the point in its sample
        # where it would raise a byte)
        m.d.sync += [self.sof_tag.eq(b[24]), self.sof.eq(live & o_sof), self.rssi.eq(cur.rssi)]
        rec = [Signal(range(M), name="o_tag"), Signal(name="o_v"), Signal(name="o_stb"),
               Signal(name="o_eof"), Signal(8, name="o_data"), Signal(name="o_ok"), Signal(name="o_ab"), Signal(name="o_abt")]
        m.d.sync += [rec[0].eq(b[24]), rec[1].eq(live), rec[2].eq(live & o_stb), rec[3].eq(live & o_eof),
                     rec[4].eq(o_data), rec[5].eq(o_ok), rec[6].eq(live & o_ab), rec[7].eq(o_abt)]
        for k in range(2):
            nrec = [Signal.like(x, name=f"{x.name}{k + 1}") for x in rec]
            m.d.sync += [a.eq(x) for a, x in zip(nrec, rec)]
            rec = nrec
        tag, valid, stb, eof, dat, ok, ab, abt = rec
        m.d.comb += [self.tag.eq(tag), self.valid.eq(valid), self.stb.eq(stb), self.eof.eq(eof),
                     self.data.eq(dat), self.crc_ok.eq(ok)]
        # the abort lane: one clock after the byte that broke the rule
        m.d.sync += [self.abort_tag.eq(tag), self.aborted.eq(ab), self.aborted_type.eq(ab & abt)]
        return m
