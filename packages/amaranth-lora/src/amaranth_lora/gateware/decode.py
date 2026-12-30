# SPDX-License-Identifier: MIT
"""LoRa receive bit chain on stored chirp ids: header block, block or long de-interleaving, Hamming, de-whitening,
payload CRC (spec section 4 backwards; equal to ``model.decode`` for one configured LDRO + long-interleaving
reading).

The chirp ids of one frame sit in a symbol RAM owned by the caller (``sym_addr`` out, ``sym_data`` in, one
clock of read latency). Two commands:

``hdr_start``: decode the first 8 ids (the header block). ``hdr_done`` pulses with the header fields,
    ``hdr_valid`` (checksum, length > 0, CR field 1..7; always 1 in implicit mode) and ``n_sym``, the number of
    payload symbols of the frame (header block included).
``full_start`` (after ``hdr_done`` for the same frame): decode the whole frame; payload bytes stream out
    (``data``/``stb``, ``sof`` with the first) and ``eof`` follows the last with ``crc_ok`` (1 without a CRC),
    ``has_crc`` and ``cw_errors`` (codeword errors after the header block, as ``model.Decoded``).

Bit-serial: a 255-byte long-interleaved frame takes about 9 k clocks, a block-interleaved one about 3 k.
"""

from amaranth import *
from amaranth.lib import wiring
from amaranth.lib.wiring import In, Out

from .bitchain import crc_byte, gray, ham_decode, header_checksum

__all__ = ["LoraDecode"]


class LoraDecode(wiring.Component):
    def __init__(self, sf_max=12, sym_depth=1024):
        self.sf_max = sf_max
        self.sym_depth = sym_depth
        self.aw = (sym_depth - 1).bit_length()
        super().__init__({
            "sf": In(range(sf_max + 1)), "ldro": In(1), "li_reduced": In(1, init=1),
            "implicit": In(1), "impl_len": In(8), "impl_cr": In(3, init=1), "impl_crc": In(1, init=1),
            "sym_addr": Out(self.aw), "sym_data": In(sf_max),
            "hdr_start": In(1), "full_start": In(1), "busy": Out(1),
            "hdr_done": Out(1), "hdr_valid": Out(1), "hdr_len": Out(8), "hdr_cr_field": Out(3), "hdr_crc": Out(1),
            "hdr_errors": Out(8), "n_sym": Out(self.aw + 1),
            "data": Out(8), "stb": Out(1), "sof": Out(1), "eof": Out(1), "crc_ok": Out(1), "has_crc": Out(1),
            "cw_errors": Out(12),
        })

    def elaborate(self, platform):
        m = Module()
        sfm, aw = self.sf_max, self.aw
        sf = self.sf
        mask = Signal(sfm)
        m.d.comb += mask.eq((1 << sf) - 1)

        # ---- frame parameters
        f_len = Signal(8)
        f_crc = Signal()
        f_cr = Signal(3)
        f_li = Signal()
        expl = Signal()
        m.d.comb += expl.eq(~self.implicit)
        total = Signal(10)              # nibbles in the frame: header + payload + CRC
        m.d.comb += total.eq((f_len << 1) + Mux(f_crc, 4, 0) + Mux(expl, 5, 0))
        first = Signal(4)
        m.d.comb += first.eq(sf - 2)
        rest = Signal(10)
        m.d.comb += rest.eq(Mux(total > first, total - first, 0))
        sfa = Signal(4)
        m.d.comb += sfa.eq(Mux(self.ldro, sf - 2, sf))
        li_red = Signal()
        m.d.comb += li_red.eq(self.ldro & self.li_reduced)
        bps = Signal(4)
        m.d.comb += bps.eq(Mux(li_red, sf - 2, sf))
        L = Signal(4)
        m.d.comb += L.eq(4 + f_cr)

        def conv(k, reduced):
            v = (k - 1) & mask
            x = ((v + 2) >> 2) & (mask >> 2)
            return Mux(reduced, gray(x), gray(v))[:sfm]

        # ---- diagonal de-interleaver over 8 value registers (spec 4.6)
        vals = [Signal(sfm, name=f"v{c}") for c in range(8)]
        idx = [Signal(4, name=f"ix{c}") for c in range(8)]
        R = Signal(4)
        Lc = Signal(4)
        bcr = Signal(3)
        bits = []
        for c in range(8):
            b = Signal(name=f"cb{c}")
            pos = Signal(4, name=f"cp{c}")
            m.d.comb += [pos.eq(R - 1 - idx[c]), b.eq(vals[c].bit_select(pos, 1))]
            bits.append(b)
        word = Signal(8)
        m.d.comb += word.eq(Cat(*reversed(bits)))     # bit 7 - c = column c

        def idx_init(rows):
            out = []
            for c in range(8):
                v = c - 1
                if v < 0:
                    out.append(idx[c].eq(rows - 1))
                else:
                    out.append(idx[c].eq(Mux(v >= rows, v - rows, v)))
            return out

        def idx_step(rows):
            return [idx[c].eq(Mux(idx[c] == 0, rows - 1, idx[c] - 1)) for c in range(8)]

        licw = Signal(8)
        use_li = Signal()
        ham_in = Signal(8)
        wsh = Signal(4)
        m.d.comb += [wsh.eq(8 - Lc), ham_in.eq(Mux(use_li, licw, word >> wsh))]
        nib, nerr = ham_decode(m, ham_in, bcr)

        # ---- nibble sink
        j = Signal(10)
        lfsr = Signal(8, init=0xFF)
        wph = Signal()
        lo = Signal(4)
        d0, d1 = Signal(8), Signal(8)
        crc = Signal(16)
        crc_rx = Signal(16)
        nbytes = Signal(9)
        cwe = Signal(12)
        herr = Signal(8)
        hn = [Signal(4, name=f"h{k}") for k in range(5)]
        hdr_mode = Signal()
        in_blk0 = Signal()
        sink = Signal()
        hdr_n = Signal(3)
        m.d.comb += hdr_n.eq(Mux(expl, 5, 0))
        hb_pay = Signal(4)
        m.d.comb += hb_pay.eq(first - hdr_n)
        jp = Signal(10)
        m.d.comb += jp.eq(j - hdr_n)

        m.d.sync += [self.stb.eq(0), self.sof.eq(0), self.eof.eq(0), self.hdr_done.eq(0)]
        with m.If(sink):
            m.d.sync += j.eq(j + 1)
            with m.If(in_blk0):
                m.d.sync += herr.eq(herr + nerr)
                for k in range(5):
                    with m.If(j == k):
                        m.d.sync += hn[k].eq(nib)
            with m.Else():
                m.d.sync += cwe.eq(cwe + nerr)
            with m.If(~hdr_mode & (j >= hdr_n) & (j < total)):
                with m.If(jp < (f_len << 1)):
                    restart = Signal()
                    m.d.comb += restart.eq(f_li & (jp == hb_pay))
                    cur = Mux(restart, C(0xFF, 8), lfsr)
                    ph = Mux(restart, 0, wph)
                    pn = Signal(4)
                    m.d.comb += pn.eq(nib ^ Mux(ph, cur[4:], cur[:4]))
                    step = Cat(cur[7] ^ cur[5] ^ cur[4] ^ cur[3], cur[:7])
                    m.d.sync += [lfsr.eq(Mux(ph, step, cur)), wph.eq(~ph)]
                    with m.If(~jp[0]):
                        m.d.sync += lo.eq(pn)
                    with m.Else():
                        byte = Cat(lo, pn)
                        m.d.sync += [self.data.eq(byte), self.stb.eq(1), self.sof.eq(nbytes == 0),
                                     nbytes.eq(nbytes + 1), d0.eq(byte), d1.eq(d0)]
                        with m.If(nbytes >= 2):
                            m.d.sync += crc.eq(crc_byte(crc, d1))
                with m.Else():
                    k4 = Signal(10)
                    m.d.comb += k4.eq(jp - (f_len << 1))
                    for k in range(4):
                        with m.If(k4 == k):
                            m.d.sync += crc_rx[4 * k:4 * k + 4].eq(nib)

        # ---- control
        addr = Signal(aw)
        m.d.comb += self.sym_addr.eq(addr)
        cnt = Signal(5)
        r = Signal(4)
        base = Signal(aw)
        acc = Signal(14)
        tgt = Signal(14)
        nsc = Signal(aw + 1)
        valid = Signal()
        # long interleaving
        qR = Signal(10)
        rR = Signal(4)
        rem = Signal(10)
        n = Signal(10)
        s0, o0 = Signal(10), Signal(4)
        sc, oc = Signal(10), Signal(4)
        c = Signal(4)
        reduced_load = Signal()

        def reset_sink():
            return [j.eq(0), lfsr.eq(0xFF), wph.eq(0), nbytes.eq(0), crc.eq(0), crc_rx.eq(0), cwe.eq(0),
                    herr.eq(0), d0.eq(0), d1.eq(0)]

        with m.FSM() as fsm:
            with m.State("IDLE"):
                with m.If(self.hdr_start | self.full_start):
                    m.d.sync += reset_sink()
                    m.d.sync += [hdr_mode.eq(self.hdr_start), cnt.eq(0), addr.eq(0), R.eq(first), Lc.eq(8),
                                 bcr.eq(4), reduced_load.eq(1), in_blk0.eq(1)]
                    m.d.sync += idx_init(first)
                    with m.If(self.implicit):
                        m.d.sync += [f_len.eq(self.impl_len), f_crc.eq(self.impl_crc), f_cr.eq(self.impl_cr),
                                     f_li.eq(0)]
                    m.next = "LOAD"
            with m.State("LOAD"):
                # address cnt goes out this clock; the value of address cnt-1 arrives
                m.d.sync += [cnt.eq(cnt + 1), addr.eq(addr + 1)]
                for k in range(8):
                    with m.If(cnt == k + 1):
                        m.d.sync += vals[k].eq(conv(self.sym_data, reduced_load))
                with m.If(cnt == Lc):
                    m.d.sync += r.eq(0)
                    m.next = "CW"
            with m.State("CW"):
                m.d.comb += sink.eq(1)
                m.d.sync += [r.eq(r + 1)] + idx_step(R)
                # whole blocks are decoded (padding codewords count in cw_errors, as in the model)
                with m.If(r == R - 1):
                    with m.If(hdr_mode):
                        m.next = "HDR"
                    with m.Elif(j + 1 >= total):
                        m.next = "FINISH"
                    with m.Elif(f_li):
                        m.d.sync += [rem.eq(rest), qR.eq(0), in_blk0.eq(0)]
                        m.next = "LIDIV"
                    with m.Else():
                        m.d.sync += [base.eq(addr - 1), in_blk0.eq(0)]
                        m.next = "BLK"
            with m.State("BLK"):
                m.d.sync += [cnt.eq(0), addr.eq(base), R.eq(sfa), Lc.eq(L), bcr.eq(f_cr), reduced_load.eq(self.ldro)]
                m.d.sync += idx_init(sfa)
                m.next = "LOAD"

            with m.State("HDR"):
                c4, c30 = header_checksum(hn[0], hn[1], hn[2])
                fld = hn[2][1:4]
                with m.If(expl):
                    m.d.sync += [f_len.eq(Cat(hn[1], hn[0])), f_crc.eq(hn[2][0]),
                                 f_li.eq(fld >= 5),
                                 f_cr.eq(Mux(fld == 5, 1, Mux(fld == 6, 2, Mux(fld == 7, 4, fld)))),
                                 valid.eq((hn[3] == c4) & (hn[4] == c30) & (Cat(hn[1], hn[0]) != 0) & (fld != 0)),
                                 self.hdr_cr_field.eq(fld)]
                with m.Else():
                    m.d.sync += [valid.eq(1), self.hdr_cr_field.eq(self.impl_cr)]
                m.next = "NSYM0"
            with m.State("NSYM0"):
                m.d.sync += [acc.eq(0), nsc.eq(0), tgt.eq(Mux(f_li, rest * L, rest))]
                m.next = "NSYM"
            with m.State("NSYM"):
                with m.If(~valid | (acc >= tgt)):
                    m.d.sync += [self.hdr_done.eq(1), self.hdr_valid.eq(valid), self.hdr_len.eq(f_len),
                                 self.hdr_crc.eq(f_crc), self.hdr_errors.eq(herr),
                                 self.n_sym.eq(8 + Mux(f_li, nsc, nsc * L))]
                    m.next = "IDLE"
                with m.Else():
                    m.d.sync += [acc.eq(acc + Mux(f_li, bps, sfa)), nsc.eq(nsc + 1)]

            with m.State("LIDIV"):
                # rest = qR * bps + rR
                with m.If(rem >= bps):
                    m.d.sync += [rem.eq(rem - bps), qR.eq(qR + 1)]
                with m.Else():
                    m.d.sync += [rR.eq(rem), n.eq(0), s0.eq(0), o0.eq(0), sc.eq(0), oc.eq(0), c.eq(0),
                                 bcr.eq(f_cr), licw.eq(0)]
                    m.next = "LIA"
            with m.State("LIA"):
                m.d.sync += addr.eq(8 + sc)
                m.next = "LIW"
            with m.State("LIW"):
                m.next = "LIB"
            with m.State("LIB"):
                bit = conv(self.sym_data, li_red).bit_select(oc, 1)
                m.d.sync += licw.eq(Cat(bit, licw[:7]))
                o2 = oc + rR
                carry = o2 >= bps
                m.d.sync += [sc.eq(sc + qR + carry), oc.eq(Mux(carry, o2 - bps, o2)), c.eq(c + 1)]
                with m.If(c == L - 1):
                    m.next = "LIH"
                with m.Else():
                    m.next = "LIA"
            with m.State("LIH"):
                m.d.comb += [use_li.eq(1), sink.eq(1)]
                o1 = o0 + 1
                wrap = o1 == bps
                ns0 = s0 + wrap
                no0 = Mux(wrap, 0, o1)
                m.d.sync += [n.eq(n + 1), s0.eq(ns0), o0.eq(no0), sc.eq(ns0), oc.eq(no0), c.eq(0), licw.eq(0)]
                with m.If(j + 1 >= total):
                    m.next = "FINISH"
                with m.Else():
                    m.next = "LIA"

            with m.State("FINISH"):
                calc = crc ^ Cat(d0, d1)
                m.d.sync += [self.eof.eq(1), self.crc_ok.eq(~f_crc | (crc_rx == calc)), self.has_crc.eq(f_crc),
                             self.cw_errors.eq(cwe)]
                m.next = "IDLE"
        m.d.comb += self.busy.eq(~fsm.ongoing("IDLE"))
        return m
