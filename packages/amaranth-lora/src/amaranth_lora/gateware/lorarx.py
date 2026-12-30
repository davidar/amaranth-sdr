# SPDX-License-Identifier: MIT
"""LoRa receiver: complex int16 samples at 2 samples per chip in, frames out (spec sections 3-7).

Equal, value for value, to ``fixed.receive`` (the bit-exact model): same windows, same estimates, same chirp
ids, same bytes. See ``docs/GATEWARE_NOTES.md`` for the algorithm and the input contract.

Input: ``i_in``/``q_in``/``valid`` with ``ready`` back-pressure. Samples are complex int16 at exactly 2 per chip
(fs = 2 BW), centred on the channel and band-limited to about +-0.6 BW by the decimator in front. The block
keeps a 4 N_max sample ring; ``ready`` drops only if the receiver falls more than two windows behind, which it
never does with at least 8 clocks per input sample (a symbol window costs at most two "pairs" of about 3.1 N
clocks each, plus ~150 clocks).

Configuration (hold while ``busy``... in practice change it only with the receiver idle, between captures):
``sf`` (sf_min..sf_max), ``ldro``, ``li_reduced`` (long interleaving under LDRO: 1 = SF-2 bits per symbol),
``implicit`` + ``impl_len``/``impl_cr``/``impl_crc``.

Output, per acquired frame:

* ``sym_stb`` for every measured symbol window (``sym_idx``, ``sym_id`` chirp id, ``sym_pk`` peak power);
* ``frame_stb`` once the header block is decoded, with ``hdr_ok`` (header checksum etc.; 1 in implicit mode),
  the header fields, the estimates ``u``/``d``/``e``/``cfo`` (1/256 bin), ``shift`` (samples), ``sync0``/
  ``sync1`` (sync ids relative to the preamble), ``n_pre`` (preamble windows averaged), ``sfd_pos`` and
  ``payload_pos`` (absolute input sample index, mod 2^32) and ``n_sym``;
* if ``hdr_ok``: the payload bytes ``data``/``stb`` (``sof`` with the first), then ``eof`` with ``crc_ok``,
  ``has_crc``, ``cw_errors``.
"""

from amaranth import *
from amaranth.lib import wiring, memory
from amaranth.lib.wiring import In, Out

from .. import fixed
from .decode import LoraDecode
from .fft import Fft

__all__ = ["LoraRx"]

P = fixed.PHASE_BITS
T = fixed.TABLE_BITS
FRAC = fixed.FRAC
DW = fixed.DW
PW = 2 * DW


def _bitrev(m, v, bits, sf, name):
    """v (bits wide, low sf bits used) bit-reversed over sf bits."""
    r = Signal(bits, name=name)
    sh = Signal(range(bits + 1), name=name + "_sh")
    m.d.comb += [sh.eq(bits - sf), r.eq(Cat(*reversed([v[i] for i in range(bits)])) >> sh)]
    return r


class _Pair(Elaboratable):
    """One window measurement: 2N samples from absolute position ``w`` -> dechirp (up or down, derotation e) ->
    FFT of the even and of the odd samples -> folded power -> argmax, total, fractional peak."""

    def __init__(self, sf_min, sf_max, depth):
        self.sf_min, self.sf_max, self.depth = sf_min, sf_max, depth
        self.ab = (depth - 1).bit_length()
        self.FW = sf_max + FRAC + 2
        self.sf = Signal(range(sf_max + 1))
        self.start = Signal()
        self.w = Signal(32)
        self.down = Signal()
        self.e = Signal(signed(sf_max + FRAC + 3))
        self.wcnt = Signal(32)            # samples written so far
        self.raddr = Signal(self.ab)
        self.rdata = Signal(32)
        self.done = Signal()
        self.k = Signal(sf_max)
        self.pk = Signal(PW)
        self.tot = Signal(PW + sf_max)
        self.f = Signal(signed(self.FW))

    def elaborate(self, platform):
        m = Module()
        sfm, sf = self.sf_max, self.sf
        N = Signal(sfm + 1)
        m.d.comb += N.eq(1 << sf)
        mask = Signal(sfm)
        m.d.comb += mask.eq(N - 1)

        m.submodules.fft = fft = Fft(self.sf_min, sfm)
        m.d.comb += fft.sf.eq(sf)
        m.submodules.tab = tab = memory.Memory(
            shape=32, depth=1 << T,
            init=[(c & 0xFFFF) | ((s & 0xFFFF) << 16) for c, s in zip(fixed.COS, fixed.SIN)])
        tr = tab.read_port(domain="sync")
        m.submodules.pwr = pmem = memory.Memory(shape=PW, depth=1 << sfm, init=[])
        pw_w = pmem.write_port()
        pw_r = pmem.read_port(domain="sync")
        m.d.comb += pw_w.en.eq(0)

        # ---- phase generator (fixed.dechirp_phase, incrementally per pass of every other sample)
        c = Signal(P)
        m.d.comb += c.eq(C(1 << (P - 3), P) >> sf)
        es = Signal(signed(P + 8))
        m.d.comb += es.eq((self.e << (P - FRAC - 1)) >> sf)
        q, fq, lin = Signal(P), Signal(P), Signal(P)
        w = Signal(32)
        down = Signal()
        cnt = Signal(sfm + 3)
        phi = Signal(P)
        m.d.comb += phi.eq(Mux(down, q, -q) + lin)

        # pipeline: (0) ring + table address, (1) data -> products, (2) round/saturate -> FFT
        v1, z1, s1 = Signal(), Signal(), Signal()
        v2, z2, s2 = Signal(), Signal(), Signal()
        pi_, pq_ = Signal(signed(34)), Signal(signed(34))
        feed = Signal()
        m.d.sync += [v1.eq(0), v2.eq(v1), z2.eq(z1), s2.eq(s1)]
        xi, xq = Signal(signed(16)), Signal(signed(16))
        cs, sn = Signal(signed(16)), Signal(signed(16))
        m.d.comb += [xi.eq(self.rdata[:16]), xq.eq(self.rdata[16:]), cs.eq(tr.data[:16]), sn.eq(tr.data[16:])]
        m.d.sync += [pi_.eq(xi * cs - xq * sn), pq_.eq(xi * sn + xq * cs)]

        def sat(v):
            r = (v + (1 << 14)) >> 15
            return Mux(r > 32767, 32767, Mux(r < -32768, -32768, r))

        m.d.comb += [fft.i_in.eq(Mux(z2, 0, sat(pi_))), fft.q_in.eq(Mux(z2, 0, sat(pq_))),
                     fft.stb.eq(v2), fft.sof_in.eq(s2)]

        # ---- capture: E frame -> power RAM, O frame -> fold, argmax, total
        fc = Signal(2)
        pos = Signal(sfm)
        r_re, r_im = Signal(signed(DW)), Signal(signed(DW))
        r_pos, r_v, r_o = Signal(sfm), Signal(), Signal()
        t_pre, t_pos, t_v, t_o = Signal(PW), Signal(sfm), Signal(), Signal()
        best, bpos = Signal(PW), Signal(sfm)
        tot = Signal(PW + sfm)
        last = Signal()
        fid = Signal(2)
        cpos = Signal(sfm)
        m.d.comb += [fid.eq(Mux(fft.sof_out, fc + 1, fc)), cpos.eq(Mux(fft.sof_out, 0, pos))]
        m.d.sync += [r_v.eq(0), t_v.eq(0), last.eq(0)]
        with m.If(fft.o_stb & feed):
            m.d.sync += [fc.eq(fid), pos.eq(cpos + 1)]
            with m.If((fid == 1) | (fid == 2)):
                m.d.sync += [r_re.eq(fft.i_out), r_im.eq(fft.q_out), r_pos.eq(cpos), r_v.eq(1), r_o.eq(fid == 2)]
        m.d.comb += pw_r.addr.eq(r_pos)
        m.d.sync += [t_pre.eq(r_re * r_re + r_im * r_im), t_pos.eq(r_pos), t_v.eq(r_v), t_o.eq(r_o)]
        pwv = Signal(PW)
        m.d.comb += pwv.eq(t_pre + Mux(t_o, pw_r.data, 0))
        with m.If(t_v):
            m.d.comb += [pw_w.addr.eq(t_pos), pw_w.data.eq(pwv), pw_w.en.eq(1)]
            with m.If(t_o):
                m.d.sync += tot.eq(tot + pwv)
                with m.If(pwv > best):
                    m.d.sync += [best.eq(pwv), bpos.eq(t_pos)]
                with m.If(t_pos == mask):
                    m.d.sync += last.eq(1)

        # ---- isqrt / divide registers
        x, res, bit = Signal(PW), Signal(PW), Signal(PW)
        ra, rb, rc = Signal(DW + 1), Signal(DW + 1), Signal(DW + 1)
        a_p, c_p = Signal(PW), Signal(PW)
        which = Signal(2)
        num, den, rem = Signal(DW + 2), Signal(DW + 2), Signal(DW + 3)
        qf = Signal(9)
        qb = Signal(4)
        neg = Signal()
        kk = Signal(sfm)
        m.d.comb += [self.k.eq(kk), self.pk.eq(best), self.tot.eq(tot)]
        kbr = _bitrev(m, bpos, sfm, sf, "kbr")
        nb_lo = _bitrev(m, (kk - 1) & mask, sfm, sf, "nblo")
        nb_hi = _bitrev(m, (kk + 1) & mask, sfm, sf, "nbhi")

        m.d.sync += self.done.eq(0)
        with m.FSM():
            with m.State("IDLE"):
                with m.If(self.start):
                    m.d.sync += [w.eq(self.w), down.eq(self.down), fc.eq(0), best.eq(0), bpos.eq(0), tot.eq(0)]
                    m.next = "WAIT"
            with m.State("WAIT"):
                ahead = Signal(signed(33))
                m.d.comb += ahead.eq(self.wcnt - w)
                with m.If(ahead >= (N << 1)):
                    m.d.sync += [cnt.eq(0), q.eq(0), fq.eq((c << 2) - (1 << (P - 1))), lin.eq(0)]
                    m.next = "FEED"
            with m.State("FEED"):
                m.d.comb += feed.eq(1)
                n = Signal(sfm + 1)
                odd = cnt >= N
                m.d.comb += n.eq(Mux(odd, ((cnt - N) << 1) | 1, cnt << 1))
                m.d.comb += [self.raddr.eq(w + n), tr.addr.eq((phi + (1 << (P - T - 1))) >> (P - T))]
                m.d.sync += [v1.eq(1), z1.eq(cnt >= (N << 1)), s1.eq((cnt == 0) | (cnt == N))]
                with m.If(cnt < (N << 1) + 255):
                    m.d.sync += cnt.eq(cnt + 1)
                # accumulators: q(n+2) = q(n) + fq, fq += 8c; lin(n+2) = lin(n) - 2 es
                with m.If(cnt == N - 1):
                    m.d.sync += [q.eq(c - (1 << (P - 2))), fq.eq((c << 3) - (1 << (P - 1))), lin.eq(-es)]
                with m.Else():
                    m.d.sync += [q.eq(q + fq), fq.eq(fq + (c << 3)), lin.eq(lin - (es << 1))]
                with m.If(last):
                    m.d.sync += kk.eq(kbr)
                    m.next = "NA"
            with m.State("NA"):
                m.d.comb += pw_r.addr.eq(nb_lo)
                m.next = "NB"
            with m.State("NB"):
                m.d.comb += pw_r.addr.eq(nb_hi)
                m.d.sync += a_p.eq(pw_r.data)
                m.next = "NC"
            with m.State("NC"):
                m.d.sync += [c_p.eq(pw_r.data), which.eq(0), x.eq(a_p), res.eq(0), bit.eq(1 << (PW - 2))]
                m.next = "SQ"
            with m.State("SQ"):
                with m.If(bit == 0):
                    with m.Switch(which):
                        with m.Case(0):
                            m.d.sync += [ra.eq(res), x.eq(best)]
                        with m.Case(1):
                            m.d.sync += [rb.eq(res), x.eq(c_p)]
                        with m.Case(2):
                            m.d.sync += rc.eq(res)
                    m.d.sync += [which.eq(which + 1), res.eq(0), bit.eq(1 << (PW - 2))]
                    with m.If(which == 2):
                        m.next = "DIV0"
                with m.Elif(x >= res + bit):
                    m.d.sync += [x.eq(x - res - bit), res.eq((res >> 1) + bit), bit.eq(bit >> 2)]
                with m.Else():
                    m.d.sync += [res.eq(res >> 1), bit.eq(bit >> 2)]
            with m.State("DIV0"):
                with m.If(c_p > a_p):
                    m.d.sync += [num.eq(rc), den.eq(rb + rc), rem.eq(rc), neg.eq(0)]
                with m.Else():
                    m.d.sync += [num.eq(ra), den.eq(ra + rb), rem.eq(ra), neg.eq(1)]
                m.d.sync += [qf.eq(0), qb.eq(0)]
                m.next = "DIV"
            with m.State("DIV"):
                # floor(num * 256 / den): bit 8 from num itself, then shift-subtract
                r2 = Mux(qb == 0, rem, rem << 1)
                with m.If(den == 0):
                    m.next = "OUT"
                with m.Elif(r2 >= den):
                    m.d.sync += [rem.eq(r2 - den), qf.eq(Cat(C(1, 1), qf[:8]))]
                with m.Else():
                    m.d.sync += [rem.eq(r2), qf.eq(Cat(C(0, 1), qf[:8]))]
                m.d.sync += qb.eq(qb + 1)
                with m.If((qb == 8) & (den != 0)):
                    m.next = "OUTQ"
            with m.State("OUTQ"):
                m.next = "OUT"
            with m.State("OUT"):
                fr = Mux(den == 0, 0, Mux(neg, -qf, qf))
                m.d.sync += [self.f.eq((kk << FRAC) + fr), self.done.eq(1)]
                m.next = "IDLE"
        return m


class LoraRx(wiring.Component):
    def __init__(self, sf_min=7, sf_max=12, sym_depth=1024):
        self.sf_min, self.sf_max, self.sym_depth = sf_min, sf_max, sym_depth
        self.depth = 4 << sf_max
        aw = (sym_depth - 1).bit_length()
        FW = sf_max + FRAC + 2
        self.FW = FW
        super().__init__({
            "i_in": In(signed(16)), "q_in": In(signed(16)), "valid": In(1), "ready": Out(1),
            "sf": In(range(sf_max + 1), init=sf_min), "ldro": In(1), "li_reduced": In(1, init=1),
            "implicit": In(1), "impl_len": In(8), "impl_cr": In(3, init=1), "impl_crc": In(1, init=1),
            "busy": Out(1),
            "sym_stb": Out(1), "sym_idx": Out(aw), "sym_id": Out(sf_max), "sym_pk": Out(PW),
            "frame_stb": Out(1), "hdr_ok": Out(1), "hdr_len": Out(8), "hdr_cr_field": Out(3), "hdr_crc": Out(1),
            "u": Out(signed(FW + 2)), "d": Out(signed(FW + 2)), "e": Out(signed(FW + 2)),
            "cfo": Out(signed(FW + 2)), "shift": Out(signed(sf_max + 2)),
            "sync0": Out(sf_max), "sync1": Out(sf_max), "n_pre": Out(7),
            "sfd_pos": Out(32), "payload_pos": Out(32), "n_sym": Out(aw + 1),
            "data": Out(8), "stb": Out(1), "sof": Out(1), "eof": Out(1), "crc_ok": Out(1), "has_crc": Out(1),
            "cw_errors": Out(12),
        })

    def elaborate(self, platform):
        m = Module()
        sfm, FW = self.sf_max, self.FW
        sf = self.sf
        N = Signal(sfm + 1)
        m.d.comb += N.eq(1 << sf)
        W = Signal(sfm + 2)
        m.d.comb += W.eq(N << 1)
        mask = Signal(sfm)
        m.d.comb += mask.eq(N - 1)
        Mm = Signal(sfm + FRAC + 1)
        m.d.comb += Mm.eq(N << FRAC)

        def wrap(v, name):
            """fixed.wrap: v (1/256 bins) into [-N/2, N/2) bins."""
            t = Signal(sfm + FRAC, name=name + "_t")
            r = Signal(signed(FW), name=name)
            m.d.comb += [t.eq(v & (Mm - 1)), r.eq(Mux(t >= (Mm >> 1), t - Mm, t))]
            return r

        def circ1(a, b):
            dd = Signal(sfm, name="cd")
            m.d.comb += dd.eq((a - b) & mask)
            return (dd <= 1) | (dd == mask)

        # ---- sample ring
        depth = self.depth
        ab = (depth - 1).bit_length()
        m.submodules.ring = ring = memory.Memory(shape=32, depth=depth, init=[])
        rw = ring.write_port()
        rr = ring.read_port(domain="sync")
        wcnt = Signal(32)
        oldest = Signal(32)
        room = Signal(signed(33))
        m.d.comb += [room.eq(wcnt - oldest), self.ready.eq(room < depth)]
        m.d.comb += [rw.addr.eq(wcnt[:ab]), rw.data.eq(Cat(self.i_in, self.q_in)), rw.en.eq(self.valid & self.ready)]
        with m.If(self.valid & self.ready):
            m.d.sync += wcnt.eq(wcnt + 1)

        m.submodules.pair = pair = _Pair(self.sf_min, sfm, depth)
        m.d.comb += [pair.sf.eq(sf), pair.wcnt.eq(wcnt), rr.addr.eq(pair.raddr), pair.rdata.eq(rr.data)]

        # ---- symbol RAM + decoder
        m.submodules.syms = smem = memory.Memory(shape=sfm, depth=self.sym_depth, init=[])
        sw = smem.write_port()
        sr = smem.read_port(domain="sync")
        m.submodules.dec = dec = LoraDecode(sfm, self.sym_depth)
        m.d.comb += [sr.addr.eq(dec.sym_addr), dec.sym_data.eq(sr.data),
                     dec.sf.eq(sf), dec.ldro.eq(self.ldro), dec.li_reduced.eq(self.li_reduced),
                     dec.implicit.eq(self.implicit), dec.impl_len.eq(self.impl_len), dec.impl_cr.eq(self.impl_cr),
                     dec.impl_crc.eq(self.impl_crc)]
        m.d.comb += [self.data.eq(dec.data), self.stb.eq(dec.stb), self.sof.eq(dec.sof), self.eof.eq(dec.eof),
                     self.crc_ok.eq(dec.crc_ok), self.has_crc.eq(dec.has_crc), self.cw_errors.eq(dec.cw_errors)]
        m.d.comb += sw.en.eq(0)

        # ---- receiver state
        base = Signal(32)
        wpos = Signal(32)
        dk = [Signal(sfm, name=f"dk{i}") for i in range(4)]
        dok = [Signal(name=f"dok{i}") for i in range(4)]
        df = [Signal(signed(FW), name=f"df{i}") for i in range(4)]
        dcnt = Signal(3)
        u0 = Signal(signed(FW))
        rg = Signal(signed(sfm + 2))
        mi = Signal(7)
        lastm = Signal(7)
        prev = Signal()
        kdp = Signal(sfm)
        hf = [Signal(signed(FW), name=f"hf{i}") for i in range(4)]
        hpre = [Signal(name=f"hp{i}") for i in range(4)]
        hk = [Signal(sfm, name=f"hk{i}") for i in range(4)]
        hfd = [Signal(signed(FW), name=f"hfd{i}") for i in range(4)]
        hcnt = Signal(3)
        usum = Signal(signed(FW + 7))
        ucnt = Signal(7)
        # up-pair results of the current walk window
        uk, upk, utot, uf = Signal(sfm), Signal(PW), Signal(PW + sfm), Signal(signed(FW))
        u = Signal(signed(FW + 2))
        e = Signal(signed(FW + 2))
        sh = Signal(signed(sfm + 2))
        p0 = Signal(32)
        si = Signal(10)
        nsym = Signal(10)
        # divider for u = usum / ucnt (truncating)
        dq = Signal(FW + 7)
        drem = Signal(FW + 7)
        dnum = Signal(FW + 7)
        dbit = Signal(range(FW + 8))
        dneg = Signal()

        m.d.sync += [pair.start.eq(0), self.sym_stb.eq(0), self.frame_stb.eq(0),
                     dec.hdr_start.eq(0), dec.full_start.eq(0)]

        e_use = Signal()
        m.d.comb += pair.e.eq(Mux(e_use, e, 0))

        with m.FSM() as fsm:
            with m.State("RESET"):
                m.d.sync += [base.eq(0), oldest.eq(0)]
                m.next = "DSTART"
            with m.State("DSTART"):
                m.d.sync += [wpos.eq(base), dcnt.eq(0), oldest.eq(base)]
                m.next = "DPAIR"
            with m.State("DPAIR"):
                m.d.sync += [pair.start.eq(1), pair.w.eq(wpos), pair.down.eq(0), oldest.eq(wpos)]
                m.next = "DWAIT"
            with m.State("DWAIT"):
                with m.If(pair.done):
                    ok = Signal()
                    m.d.comb += ok.eq((pair.pk << sf) >= (pair.tot << fixed.DET_SHIFT))
                    m.d.sync += [dk[3].eq(pair.k), dok[3].eq(ok), df[3].eq(pair.f)]
                    m.d.sync += [dk[i].eq(dk[i + 1]) for i in range(3)]
                    m.d.sync += [dok[i].eq(dok[i + 1]) for i in range(3)]
                    m.d.sync += [df[i].eq(df[i + 1]) for i in range(3)]
                    with m.If(dcnt < 4):
                        m.d.sync += dcnt.eq(dcnt + 1)
                    m.next = "DCHECK"
            with m.State("DCHECK"):
                allok = dok[0] & dok[1] & dok[2] & dok[3]
                near = circ1(dk[1], dk[0]) & circ1(dk[2], dk[0]) & circ1(dk[3], dk[0])
                with m.If((dcnt == 4) & allok & near):
                    m.next = "HIT0"
                with m.Else():
                    m.d.sync += wpos.eq(wpos + W)
                    m.next = "DPAIR"
            with m.State("HIT0"):
                s = Signal(signed(FW + 3))
                m.d.comb += s.eq(wrap(df[1] - df[0], "w1") + wrap(df[2] - df[0], "w2") + wrap(df[3] - df[0], "w3"))
                m.d.sync += u0.eq(wrap(df[0] + (s >> 2), "wu0"))
                m.next = "HIT1"
            with m.State("HIT1"):
                rgv = (u0 + (1 << (FRAC - 1))) >> FRAC
                m.d.sync += [rg.eq(rgv),
                             # walk window m = DETECT_K: g + 4W, g = w0 - 2 rg, w0 = wpos - 3W
                             wpos.eq(wpos + W - (rgv << 1)),
                             mi.eq(fixed.DETECT_K), lastm.eq(fixed.DETECT_K - 1), prev.eq(0), kdp.eq(0),
                             hcnt.eq(0), usum.eq(0), ucnt.eq(0)]
                m.next = "WUP"
            with m.State("WUP"):
                m.d.sync += [pair.start.eq(1), pair.w.eq(wpos), pair.down.eq(0), oldest.eq(wpos)]
                m.next = "WUPW"
            with m.State("WUPW"):
                with m.If(pair.done):
                    m.d.sync += [uk.eq(pair.k), upk.eq(pair.pk), utot.eq(pair.tot), uf.eq(pair.f),
                                 pair.start.eq(1), pair.w.eq(wpos), pair.down.eq(1)]
                    m.next = "WDNW"
            with m.State("WDNW"):
                with m.If(pair.done):
                    m.next = "WEVAL"
            with m.State("WEVAL"):
                kd, pd, td, fd = pair.k, pair.pk, pair.tot, pair.f
                pre = Signal()
                dn = Signal()
                m.d.comb += [
                    pre.eq(((uk <= 1) | (uk == mask)) & (upk > pd) & ((upk << sf) >= (utot << fixed.WALK_SHIFT))),
                    dn.eq((pd > upk) & ((pd << sf) >= (td << fixed.WALK_SHIFT)))]
                lastn = Mux(pre, mi, lastm)
                m.d.sync += lastm.eq(lastn)
                # history: evict the oldest of four
                with m.If(hcnt == 4):
                    with m.If(hpre[0]):
                        m.d.sync += [usum.eq(usum + wrap(hf[0], "wev")), ucnt.eq(ucnt + 1)]
                with m.Else():
                    m.d.sync += hcnt.eq(hcnt + 1)
                m.d.sync += [hf[3].eq(uf), hpre[3].eq(pre), hk[3].eq(uk), hfd[3].eq(fd)]
                for i in range(3):
                    m.d.sync += [hf[i].eq(hf[i + 1]), hpre[i].eq(hpre[i + 1]), hk[i].eq(hk[i + 1]),
                                 hfd[i].eq(hfd[i + 1])]
                m.d.sync += [prev.eq(dn), kdp.eq(kd)]
                with m.If(dn & prev & circ1(kd, kdp)):
                    m.next = "EST0"
                with m.Elif((mi - lastn > fixed.WALK_GAP) | (mi >= fixed.WALK_MAX)):
                    m.d.sync += base.eq(wpos + W)
                    m.next = "DSTART"
                with m.Else():
                    m.d.sync += [mi.eq(mi + 1), wpos.eq(wpos + W)]
                    m.next = "WUP"

            # ---- estimates (history is now oldest..newest in slots 4-hcnt..3)
            with m.State("EST0"):
                m.d.sync += [dneg.eq(usum < 0), dnum.eq(Mux(usum < 0, -usum, usum)), dq.eq(0), drem.eq(0),
                             dbit.eq(FW + 7)]
                with m.If(ucnt == 0):
                    m.d.sync += u.eq(wrap(u0 - (rg << FRAC), "wu"))
                    m.next = "EST1"
                with m.Else():
                    m.next = "UDIV"
            with m.State("UDIV"):
                with m.If(dbit == 0):
                    m.d.sync += u.eq(Mux(dneg, -dq, dq))
                    m.next = "EST1"
                with m.Else():
                    dsel = Signal(range(FW + 8))
                    m.d.comb += dsel.eq(dbit - 1)
                    r2 = Cat(dnum.bit_select(dsel, 1), drem)
                    with m.If(r2 >= ucnt):
                        m.d.sync += [drem.eq(r2 - ucnt), dq.eq(Cat(C(1, 1), dq))]
                    with m.Else():
                        m.d.sync += [drem.eq(r2), dq.eq(Cat(C(0, 1), dq))]
                    m.d.sync += dbit.eq(dbit - 1)
            with m.State("EST1"):
                d1 = wrap(hfd[2], "wd1")
                d2 = Signal(signed(FW + 1))
                m.d.comb += d2.eq(d1 + wrap(hfd[3] - hfd[2], "wd2"))
                dv = Signal(signed(FW + 1))
                m.d.comb += dv.eq((d1 + d2) >> 1)
                t2 = wrap(dv - u, "wt2")
                shv = Signal(signed(sfm + 2))
                m.d.comb += shv.eq((t2 + (1 << (FRAC - 1))) >> FRAC)
                ur = Signal(signed(sfm + 2))
                m.d.comb += ur.eq((u + (1 << (FRAC - 1))) >> FRAC)
                m.d.sync += [self.u.eq(u), self.d.eq(dv), sh.eq(shv), self.shift.eq(shv),
                             e.eq(u + (shv << (FRAC - 1))), self.e.eq(u + (shv << (FRAC - 1))),
                             self.cfo.eq(u + (t2 >> 1)), self.n_pre.eq(ucnt),
                             self.sync0.eq(Mux(hcnt == 4, (hk[0] - ur) & mask, 0)),
                             self.sync1.eq(Mux(hcnt == 4, (hk[1] - ur) & mask, 0)),
                             self.sfd_pos.eq(wpos - W),
                             p0.eq(wpos + W + (N >> 1) + shv), self.payload_pos.eq(wpos + W + (N >> 1) + shv),
                             si.eq(0)]
                m.next = "SYM"
            # ---- symbol windows (header block, then payload)
            with m.State("SYM"):
                wv = p0 + si * W
                m.d.sync += [pair.start.eq(1), pair.w.eq(wv), pair.down.eq(0), oldest.eq(wv)]
                m.next = "SYMW"
            with m.State("SYMW"):
                m.d.comb += e_use.eq(1)
                with m.If(pair.done):
                    m.d.comb += [sw.addr.eq(si), sw.data.eq(pair.k), sw.en.eq(1)]
                    m.d.sync += [self.sym_stb.eq(1), self.sym_idx.eq(si), self.sym_id.eq(pair.k),
                                 self.sym_pk.eq(pair.pk), si.eq(si + 1)]
                    with m.If(si == 7):
                        m.next = "HDR"
                    with m.Elif(si + 1 == nsym):
                        m.next = "PAYDEC"
                    with m.Else():
                        m.next = "SYM"
            with m.State("HDR"):
                m.d.sync += dec.hdr_start.eq(1)
                m.next = "HDRW"
            with m.State("HDRW"):
                with m.If(dec.hdr_done):
                    m.d.sync += [self.frame_stb.eq(1), self.hdr_ok.eq(dec.hdr_valid), self.hdr_len.eq(dec.hdr_len),
                                 self.hdr_cr_field.eq(dec.hdr_cr_field), self.hdr_crc.eq(dec.hdr_crc),
                                 self.n_sym.eq(dec.n_sym), nsym.eq(dec.n_sym)]
                    with m.If(~dec.hdr_valid):
                        m.d.sync += base.eq(p0 + (W << 3))
                        m.next = "DSTART"
                    with m.Elif(dec.n_sym > 8):
                        m.next = "SYM"
                    with m.Else():
                        m.next = "PAYDEC"
            with m.State("PAYDEC"):
                m.d.sync += dec.full_start.eq(1)
                m.next = "PAYW"
            with m.State("PAYW"):
                with m.If(dec.eof):
                    m.d.sync += base.eq(p0 + nsym * W)
                    m.next = "DSTART"
        m.d.comb += self.busy.eq(~(fsm.ongoing("DPAIR") | fsm.ongoing("DWAIT") | fsm.ongoing("DCHECK")))
        return m
