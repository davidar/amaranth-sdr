# SPDX-License-Identifier: MIT
"""LoRa transmitter: payload bytes in, constant-envelope complex baseband out (spec sections 3, 4, 5, 8).

Use: write the payload into the byte buffer (``wr_addr``/``wr_data``/``wr_en``), set the frame configuration,
pulse ``start``. The block then

1. computes the payload CRC (CRC-16 0x1021 over all bytes but the last two, XOR those two as a big-endian word),
2. writes the nibble stream (explicit header, whitened payload low nibble first, CRC low nibble first, zero
   padding to whole blocks) into a nibble RAM,
3. Hamming-codes and interleaves it into chirp ids (header block at 4/8 reduced rate; diagonal blocks, or the long
   interleaver, after it; inverse Gray, +1) in a symbol RAM -- ``model.encode`` exactly,
4. plays the frame: ``preamble`` up-chirps, the two sync chirps (8 x each nibble of ``sync_word``, signed nibbles
   with ``signed_sync``), two and a quarter down-chirps, the payload chirps, at 2^os_log samples per chip.

Samples leave through a valid/ready handshake (``valid``, ``i_out``, ``q_out``; the consumer drives ``ready``),
at most one every three clocks. Each sample's phase is the exact chirp phase in 2^-24 cycle units, so the output
equals ``fixed.tx_samples`` bit for bit; amplitude 32767 (Q15 table).
"""

from amaranth import *
from amaranth.lib import wiring, memory
from amaranth.lib.wiring import In, Out

from .. import fixed
from .bitchain import crc_byte, ham_encode, header_checksum, inverse_gray

__all__ = ["LoraTx"]

P = fixed.PHASE_BITS


class LoraTx(wiring.Component):
    def __init__(self, sf_max=12, os_log=1, sym_depth=1024):
        assert P - 1 - 2 * os_log - sf_max >= 0, "phase accumulator too narrow for this oversampling"
        self.sf_max, self.os_log, self.sym_depth = sf_max, os_log, sym_depth
        self.aw = (sym_depth - 1).bit_length()
        super().__init__({
            "sf": In(range(sf_max + 1), init=7), "cr": In(3, init=1), "crc": In(1, init=1), "ldro": In(1),
            "implicit": In(1), "li": In(1), "li_reduced": In(1, init=1), "length": In(8),
            "preamble": In(16, init=8), "sync_word": In(8, init=0x12), "signed_sync": In(1),
            "wr_addr": In(8), "wr_data": In(8), "wr_en": In(1),
            "start": In(1), "busy": Out(1), "n_sym": Out(self.aw + 1),
            "i_out": Out(signed(16)), "q_out": Out(signed(16)), "valid": Out(1), "ready": In(1),
        })

    def elaborate(self, platform):
        m = Module()
        sfm, aw, o = self.sf_max, self.aw, self.os_log
        sf = self.sf
        N = Signal(sfm + 1)
        m.d.comb += N.eq(1 << sf)
        mask = Signal(sfm)
        m.d.comb += mask.eq(N - 1)

        m.submodules.bytes = bmem = memory.Memory(shape=8, depth=256, init=[])
        bw = bmem.write_port()
        br = bmem.read_port(domain="sync")
        m.d.comb += [bw.addr.eq(self.wr_addr), bw.data.eq(self.wr_data), bw.en.eq(self.wr_en & ~self.busy)]
        m.submodules.nibs = nmem = memory.Memory(shape=4, depth=1024, init=[])
        nw = nmem.write_port()
        nr = nmem.read_port(domain="sync")
        m.submodules.syms = smem = memory.Memory(shape=sfm, depth=self.sym_depth, init=[])
        sw = smem.write_port()
        sr = smem.read_port(domain="sync")
        m.submodules.table = tab = memory.Memory(
            shape=32, depth=1 << fixed.TABLE_BITS,
            init=[(c & 0xFFFF) | ((s & 0xFFFF) << 16) for c, s in zip(fixed.COS, fixed.SIN)])
        tr = tab.read_port(domain="sync")

        # ---- frame layout
        cr = self.cr
        L = Signal(4)
        m.d.comb += L.eq(4 + cr)
        fld = Signal(3)
        m.d.comb += fld.eq(Mux(self.li, Mux(cr == 1, 5, Mux(cr == 2, 6, 7)), cr))
        h2 = Signal(4)
        m.d.comb += h2.eq(Cat(self.crc, fld))
        h0, h1 = self.length[4:], self.length[:4]
        c4, c30 = header_checksum(h0, h1, h2)
        hn = Array([h0, h1, h2, Cat(c4, C(0, 3)), c30])
        expl = Signal()
        m.d.comb += expl.eq(~self.implicit)
        hdr_n = Signal(3)
        m.d.comb += hdr_n.eq(Mux(expl, 5, 0))
        total = Signal(10)
        m.d.comb += total.eq((self.length << 1) + Mux(self.crc, 4, 0) + hdr_n)
        first = Signal(4)
        m.d.comb += first.eq(sf - 2)
        hb_pay = Signal(4)
        m.d.comb += hb_pay.eq(first - hdr_n)
        per = Signal(4)
        m.d.comb += per.eq(Mux(self.ldro, sf - 2, sf))
        li_red = Signal()
        m.d.comb += li_red.eq(self.ldro & self.li_reduced)
        bps = Signal(4)
        m.d.comb += bps.eq(Mux(li_red, sf - 2, sf))
        rest = Signal(10)
        m.d.comb += rest.eq(Mux(total > first, total - first, 0))

        def to_id(v, reduced):
            par = Signal(name="vpar")
            m.d.comb += par.eq(v.xor())
            vv = Mux(reduced, Cat(C(0, 1), par, v), v) & mask
            return (inverse_gray(vv, sfm) + 1) & mask

        # ---- control registers
        crcv = Signal(16)
        bi = Signal(9)
        j = Signal(11)
        jend = Signal(11)
        lfsr = Signal(8)
        wph = Signal()
        cur_b = Signal(8)
        i = Signal(4)
        jj = Signal(4)
        R = Signal(4)
        Lc = Signal(4)
        bcr = Signal(3)
        red = Signal()
        nbase = Signal(11)
        v = Signal(sfm)
        s = Signal(aw + 1)
        nblk = Signal(aw)
        # long interleaving: stream position (c, n), symbol bit b
        lc, ln_, lb = Signal(5), Signal(10), Signal(4)
        nsyms = Signal(aw + 1)
        last2 = Signal(16)

        m.d.comb += [nw.en.eq(0), sw.en.eq(0)]

        # synth
        ph = Signal(P)
        fr = Signal(P)
        sn = Signal(16)        # sample within symbol
        slen = Signal(16)      # samples in symbol
        kid = Signal(sfm)
        down = Signal()
        nwrap = Signal(sfm + o + 1)
        part = Signal(3)       # 0 preamble, 1 sync, 2 down, 3 payload
        cntp = Signal(16)
        c2 = Signal(P)
        m.d.comb += c2.eq(C(1 << (P - 1 - 2 * o), P) >> sf)
        sync1 = Signal(sfm)
        sync2 = Signal(sfm)
        hi, lo = self.sync_word[4:], self.sync_word[:4]

        def sync_id(nib):
            ext = Cat(nib, (nib[3] & self.signed_sync).replicate(sfm))      # sign-extended nibble
            return Cat(C(0, 3), ext)[:sfm] & mask                           # 8 x nibble mod N

        m.d.comb += [sync1.eq(sync_id(hi)), sync2.eq(sync_id(lo))]

        def sym_setup(k, is_down, chips_log_quarter=False):
            stmts = [ph.eq(0), sn.eq(0), kid.eq(k), down.eq(is_down),
                     fr.eq(c2 + ((Mux(is_down, 0, k) << (P - o)) >> sf) - (1 << (P - 1 - o))),
                     nwrap.eq((N - Mux(is_down, 0, k)) << o)]
            if chips_log_quarter:
                stmts.append(slen.eq(N << max(o - 2, 0) if o >= 2 else N >> (2 - o)))
            else:
                stmts.append(slen.eq(N << o))
            return stmts

        with m.FSM() as fsm:
            with m.State("IDLE"):
                with m.If(self.start):
                    m.d.sync += [crcv.eq(0), bi.eq(0)]
                    m.next = "CRCA"
            # 1. CRC over bytes 0..length-3
            with m.State("CRCA"):
                m.d.comb += br.addr.eq(bi)
                with m.If(bi + 2 >= self.length):
                    m.d.sync += [bi.eq(Mux(self.length >= 2, self.length - 2, 0)), last2.eq(0)]
                    m.next = "L2A"
                with m.Else():
                    m.next = "CRCB"
            with m.State("CRCB"):
                m.d.sync += [crcv.eq(crc_byte(crcv, br.data)), bi.eq(bi + 1)]
                m.next = "CRCA"
            with m.State("L2A"):
                # the last two bytes (missing ones are zero)
                m.d.comb += br.addr.eq(bi)
                with m.If(bi >= self.length):
                    m.d.sync += [crcv.eq(crcv ^ last2), j.eq(0), lfsr.eq(0xFF), wph.eq(0)]
                    m.next = "NIB"
                with m.Else():
                    m.next = "L2B"
            with m.State("L2B"):
                m.d.sync += [last2.eq(Cat(br.data, last2[:8])), bi.eq(bi + 1)]
                m.next = "L2A"

            # 2. nibble stream (one nibble per two clocks: byte read, then write)
            with m.State("NIB"):
                jp = j - hdr_n
                m.d.comb += br.addr.eq(jp[1:9])
                with m.If(j >= total):
                    # pad to whole blocks: block 0 to `first`, data blocks to multiples of `per`
                    m.d.sync += [jend.eq(first), nblk.eq(0)]
                    m.next = "PADN"
                with m.Else():
                    m.next = "NIBW"
            with m.State("NIBW"):
                jp = Signal(11)
                m.d.comb += jp.eq(j - hdr_n)
                val = Signal(4)
                restart = Signal()
                m.d.comb += restart.eq(self.li & (jp == hb_pay))
                curw = Mux(restart, C(0xFF, 8), lfsr)
                phw = Mux(restart, 0, wph)
                with m.If(j < hdr_n):
                    m.d.comb += val.eq(hn[j[:3]])
                with m.Elif(jp < (self.length << 1)):
                    m.d.comb += val.eq(Mux(jp[0], br.data[4:], br.data[:4]) ^ Mux(phw, curw[4:], curw[:4]))
                    step = Cat(curw[7] ^ curw[5] ^ curw[4] ^ curw[3], curw[:7])
                    m.d.sync += [lfsr.eq(Mux(phw, step, curw)), wph.eq(~phw)]
                with m.Else():
                    k4 = Signal(11)
                    m.d.comb += k4.eq(jp - (self.length << 1))
                    m.d.comb += val.eq(crcv.word_select(k4[:2], 4))
                m.d.comb += [nw.addr.eq(j), nw.data.eq(val), nw.en.eq(1)]
                m.d.sync += j.eq(j + 1)
                m.next = "NIB"
            with m.State("PADN"):
                with m.If(self.li):
                    with m.If(j < jend):
                        m.d.comb += [nw.addr.eq(j), nw.data.eq(0), nw.en.eq(1)]
                        m.d.sync += j.eq(j + 1)
                    with m.Else():
                        m.next = "SYM0"
                with m.Else():
                    with m.If(j < jend):
                        m.d.comb += [nw.addr.eq(j), nw.data.eq(0), nw.en.eq(1)]
                        m.d.sync += j.eq(j + 1)
                    with m.Elif(j > jend):
                        m.d.sync += jend.eq(jend + per)
                    with m.Else():
                        m.next = "SYM0"

            # 3. chirp ids
            with m.State("SYM0"):
                m.d.sync += [s.eq(0), i.eq(0), jj.eq(0), v.eq(0), R.eq(first), Lc.eq(8), bcr.eq(4), red.eq(1),
                             nbase.eq(0)]
                m.next = "DA"
            # diagonal block: symbol i, row jj -> codeword r = (i - jj - 1) mod R
            with m.State("DA"):
                rr = Signal(5)
                t = Signal(signed(6))
                m.d.comb += t.eq(i - jj - 1)
                m.d.comb += rr.eq(Mux(t < 0, t + R, Mux(t >= R, t - R, t)))
                m.d.comb += nr.addr.eq(nbase + rr)
                m.next = "DB"
            with m.State("DB"):
                cw = Signal(8)
                m.d.comb += cw.eq(ham_encode(nr.data, bcr))
                bsh = Signal(4)
                m.d.comb += bsh.eq(Lc - 1 - i)
                bit = cw.bit_select(bsh, 1)
                vpos = Signal(4)
                m.d.comb += vpos.eq(R - 1 - jj)
                nv = Signal(sfm)
                m.d.comb += nv.eq(v | (bit << vpos))
                with m.If(jj == R - 1):
                    m.d.comb += [sw.addr.eq(s), sw.data.eq(to_id(nv, red)), sw.en.eq(1)]
                    m.d.sync += [s.eq(s + 1), v.eq(0), jj.eq(0), i.eq(i + 1)]
                    with m.If(i == Lc - 1):
                        m.next = "NEXTBLK"
                    with m.Else():
                        m.next = "DA"
                with m.Else():
                    m.d.sync += [v.eq(nv), jj.eq(jj + 1)]
                    m.next = "DA"
            with m.State("NEXTBLK"):
                nb = nbase + R
                with m.If(nb >= j):
                    m.d.sync += [nsyms.eq(s)]
                    m.next = "PLAY"
                with m.Elif(self.li):
                    m.d.sync += [lc.eq(0), ln_.eq(0), lb.eq(0), v.eq(0), bcr.eq(cr), red.eq(li_red),
                                 nbase.eq(first), Lc.eq(L)]
                    m.next = "LA"
                with m.Else():
                    m.d.sync += [nbase.eq(nb), i.eq(0), jj.eq(0), v.eq(0), R.eq(per), Lc.eq(L), bcr.eq(cr),
                                 red.eq(self.ldro)]
                    m.next = "DA"
            # long interleaver: symbol bit lb <- stream position (column lc, codeword ln_)
            with m.State("LA"):
                m.d.comb += nr.addr.eq(nbase + ln_)
                m.next = "LB"
            with m.State("LB"):
                cw = Signal(8)
                m.d.comb += cw.eq(ham_encode(nr.data, bcr))
                bsh = Signal(4)
                m.d.comb += bsh.eq(Lc - 1 - lc)
                bit = cw.bit_select(bsh, 1)
                nv = Signal(sfm)
                m.d.comb += nv.eq(v | (bit << lb))
                nn = ln_ + 1
                wrapn = nn == rest
                m.d.sync += [ln_.eq(Mux(wrapn, 0, nn)), lc.eq(lc + wrapn)]
                endbits = wrapn & (lc + 1 >= Lc)
                with m.If((lb == bps - 1) | endbits):
                    m.d.comb += [sw.addr.eq(s), sw.data.eq(to_id(nv, red)), sw.en.eq(1)]
                    m.d.sync += [s.eq(s + 1), v.eq(0), lb.eq(0)]
                    with m.If(endbits):
                        m.d.sync += nsyms.eq(s + 1)
                        m.next = "PLAY"
                    with m.Else():
                        m.next = "LA"
                with m.Else():
                    m.d.sync += [v.eq(nv), lb.eq(lb + 1)]
                    m.next = "LA"

            # 4. waveform
            with m.State("PLAY"):
                m.d.sync += [part.eq(0), cntp.eq(0), self.n_sym.eq(nsyms)]
                m.next = "SYMSEL"
            with m.State("SYMSEL"):
                m.d.comb += sr.addr.eq(cntp)
                with m.If(part == 0):
                    with m.If(cntp == self.preamble):
                        m.d.sync += [part.eq(1), cntp.eq(0)]
                    with m.Else():
                        m.d.sync += sym_setup(0, 0)
                        m.d.sync += cntp.eq(cntp + 1)
                        m.next = "TA"
                with m.Elif(part == 1):
                    with m.If(cntp == 2):
                        m.d.sync += [part.eq(2), cntp.eq(0)]
                    with m.Else():
                        m.d.sync += sym_setup(Mux(cntp == 0, sync1, sync2), 0)
                        m.d.sync += cntp.eq(cntp + 1)
                        m.next = "TA"
                with m.Elif(part == 2):
                    with m.If(cntp == 3):
                        m.d.sync += [part.eq(3), cntp.eq(0)]
                    with m.Elif(cntp == 2):
                        m.d.sync += sym_setup(0, 1, chips_log_quarter=True)
                        m.d.sync += cntp.eq(cntp + 1)
                        m.next = "TA"
                    with m.Else():
                        m.d.sync += sym_setup(0, 1)
                        m.d.sync += cntp.eq(cntp + 1)
                        m.next = "TA"
                with m.Else():
                    with m.If(cntp == nsyms):
                        m.next = "IDLE"
                    with m.Else():
                        m.next = "PAYK"
            with m.State("PAYK"):
                # symbol RAM data for address cntp is here
                m.d.sync += sym_setup(sr.data, 0)
                m.d.sync += cntp.eq(cntp + 1)
                m.next = "TA"
            with m.State("TA"):
                phase = Mux(down, -ph, ph)[:P]
                m.d.comb += tr.addr.eq(((phase + (1 << (P - fixed.TABLE_BITS - 1))) >> (P - fixed.TABLE_BITS)))
                m.d.sync += [ph.eq(ph + fr),
                             fr.eq(fr + (c2 << 1) - Mux(sn + 1 == nwrap, 1 << (P - o), 0)),
                             sn.eq(sn + 1)]
                m.next = "TB"
            with m.State("TB"):
                m.d.sync += [self.i_out.eq(tr.data[:16]), self.q_out.eq(tr.data[16:]), self.valid.eq(1)]
                m.next = "TC"
            with m.State("TC"):
                with m.If(self.ready):
                    m.d.sync += self.valid.eq(0)
                    with m.If(sn == slen):
                        m.next = "SYMSEL"
                    with m.Else():
                        m.next = "TA"
        m.d.comb += self.busy.eq(~fsm.ongoing("IDLE"))
        return m
