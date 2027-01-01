"""NcmOutParser: the device's receive side for host -> device NTBs (CDC-NCM 1.0, 16-bit NTBs).

Words come from the USB controller's OUT endpoint, `i_last` = the end of a USB transfer or of the controller's buffer
(amaranth_fx3's OutPath with framing "buffer" gives exactly this). Each NTB is stored whole, then its NDP16 chain is
walked and every accepted datagram goes out as a word stream with two zero bytes first (so the IP header is word
aligned), `o_len` = the frame's length in bytes, held per datagram. NTBs are framed by wBlockLength, so several may
share a buffer: an NTB of exactly the maximum size ends without a short packet and the next one follows it.
Counters: ntbs, dgrams, ntb_errors (bad NTH16 / length), ndp_errors (bad NDP16), dgram_errors (entry out of bounds).

The acceptance rules are docs/PARSER_RULES.md; the rule ids (F1, H2, D5, E3, ...) are cited where each one is applied
below.

Provenance: written from docs/PARSER_RULES.md (CDC-NCM 1.0 with Errata 1, sections 3.2.1, 3.3.3, 3.7, Tables 3-1, 3-3,
3-5, 6-3, Figure 3-1) as a clean-room replacement of an earlier parser; the implementer read neither the earlier
parser nor Linux's cdc_ncm.c.

Structure:
  receive  HDR (words 0-2: NTH16 captured, checked on word 2) -> BODY (store until ceil(wBlockLength/4) words or
           i_last) | DROP (bad NTH16: discard to i_last)
  walk     NDP (offset checks) -> NSIG -> NLEN (signature, wLength) -> ENT -> ENTD (entry checks) -> COPY -> ENT ...
  copy     one memory word per clock through a read port with enable; output word j = bytes (idx - 2 + 4j) .. +3,
           assembled from two neighbouring words, pad bytes masked to zero.
The input stalls (i_ready low) while an NTB is walked.
"""
from amaranth import *
from amaranth.lib.memory import Memory

from amaranth_ncm.model import NTH16_SIGN, NDP16_NOCRC_SIGN

MAX_NDPS = 8            # D2
NTH16_BYTES = 12        # Table 3-1 wHeaderLength
NDP16_MIN = 16          # Table 3-3 wLength minimum
ETH_HLEN = 14           # 3.3.3


class NcmOutParser(Elaboratable):
    """Ports (domain "sync"; the module docstring has the rules):
      i_data (32, little endian: bits [7:0] first), i_last, i_valid, i_ready     the host's words
      o_data (32), o_last, o_valid, o_ready, o_len (16)                          the datagrams
      ntbs, dgrams, ntb_errors, ndp_errors, dgram_errors (32)                    counters
    max_ntb_bytes: the largest NTB taken, a power of two >= 64 (= the dwNtbOutMaxSize the device advertises). The NTB
    store is one memory of that size."""

    def __init__(self, max_ntb_bytes=2048):
        assert max_ntb_bytes >= 64 and max_ntb_bytes & (max_ntb_bytes - 1) == 0, \
            "max_ntb_bytes: a power of two (word addresses wrap for datagrams starting at byte 1 or 2)"
        self.max_ntb_bytes = max_ntb_bytes
        self.words = max_ntb_bytes // 4

        self.i_data = Signal(32)
        self.i_last = Signal()
        self.i_valid = Signal()
        self.i_ready = Signal()

        self.o_data = Signal(32)
        self.o_last = Signal()
        self.o_valid = Signal()
        self.o_ready = Signal()
        self.o_len = Signal(16)

        self.ntbs = Signal(32)
        self.dgrams = Signal(32)
        self.ntb_errors = Signal(32)
        self.ndp_errors = Signal(32)
        self.dgram_errors = Signal(32)

    def elaborate(self, platform):
        m = Module()
        nw = self.words
        abits = (nw - 1).bit_length()           # word address width (nw is a power of two)

        m.submodules.mem = mem = Memory(shape=32, depth=nw, init=[])
        wp = mem.write_port()
        rp = mem.read_port(domain="sync")       # 1-clock latency, holds its data while en is low

        # ---- receive state
        widx = Signal(range(nw + 1))            # words of this NTB received so far
        sig_nth = Signal()                      # NTH16 word 0 was "NCMH" (H2)
        hlen_ok = Signal()                      # NTH16 word 1 [15:0] was 12 (H3)
        blen = Signal(16)                       # wBlockLength
        endw = Signal(range(nw + 1))            # ceil(wBlockLength / 4)
        ndp = Signal(16)                        # current NDP16 offset (wNdpIndex, then wNextNdpIndex)
        bound = Signal(17)                      # min(wBlockLength, rx bytes)

        # ---- walk state
        nndp = Signal(range(MAX_NDPS + 1))      # NDP16s taken so far
        sig_ok = Signal()
        nxt = Signal(16)                        # this NDP16's wNextNdpIndex
        ent_addr = Signal(abits)                # word address of the next entry slot
        ent_left = Signal(14)                   # entry slots left
        d_len = Signal(16)                      # datagram length (o_len)

        # ---- copy state
        fa = Signal(abits)                      # next word to fetch
        fleft = Signal(range(nw + 3))           # fetches left
        shift = Signal(2)
        dv = Signal()                           # rp.data holds a fetched, unconsumed word
        have = Signal()                         # prev holds the first word of the pair
        prev = Signal(32)
        rem = Signal(17)                        # output bytes left incl. the two leading pad bytes
        first = Signal()                        # next output word is the datagram's first
        ov = Signal()
        od = Signal()
        odata = Signal(32)

        m.d.comb += [self.o_valid.eq(ov), self.o_data.eq(odata), self.o_last.eq(od), self.o_len.eq(d_len)]

        # word 2 of the NTH16, as it arrives
        w2_blen = self.i_data[0:16]
        w2_ndp = self.i_data[16:32]
        nth_ok = Signal()
        m.d.comb += nth_ok.eq(sig_nth & hlen_ok                                        # H2, H3
                              & (w2_blen >= NTH16_BYTES) & (w2_blen <= self.max_ntb_bytes))  # H5, H4

        rx_bytes = Signal(17)

        # entry fields (read in ENTD)
        e_idx = rp.data[0:16]
        e_len = rp.data[16:32]
        e_end = Signal(17)
        m.d.comb += e_end.eq(e_idx + e_len)                                            # E4: no wrap
        a0 = Signal(abits + 2)                                                         # byte address of the first pad byte
        m.d.comb += a0.eq(e_idx - 2)

        # copy datapath
        pair = Cat(prev, rp.data)
        aligned = Signal(32)
        with m.Switch(shift):
            for s in range(4):
                with m.Case(s):
                    m.d.comb += aligned.eq(pair[8 * s:8 * s + 32])
        masked = Signal(32)
        for b in range(4):
            keep = (rem > b) & ~(first & (b < 2))                                      # O1
            m.d.comb += masked[8 * b:8 * b + 8].eq(Mux(keep, aligned[8 * b:8 * b + 8], 0))

        m.d.comb += [wp.addr.eq(widx), wp.data.eq(self.i_data)]

        def next_ndp():
            m.d.sync += ndp.eq(nxt)
            m.next = "NDP"

        with m.FSM():
            # ---- receive
            with m.State("HDR"):
                m.d.comb += self.i_ready.eq(1)
                with m.If(self.i_valid):
                    m.d.comb += wp.en.eq(1)
                    m.d.sync += widx.eq(widx + 1)
                    with m.Switch(widx):
                        with m.Case(0):
                            m.d.sync += sig_nth.eq(self.i_data == NTH16_SIGN)
                        with m.Case(1):
                            m.d.sync += hlen_ok.eq(self.i_data[0:16] == NTH16_BYTES)
                    with m.If(widx < 2):
                        with m.If(self.i_last):                                        # H1: shorter than the NTH16
                            m.d.sync += [self.ntb_errors.eq(self.ntb_errors + 1), widx.eq(0)]
                    with m.Else():
                        m.d.sync += [blen.eq(w2_blen), ndp.eq(w2_ndp), endw.eq((w2_blen + 3) >> 2)]
                        with m.If(~nth_ok):                                            # H2-H5
                            m.d.sync += [self.ntb_errors.eq(self.ntb_errors + 1), widx.eq(0)]
                            with m.If(~self.i_last):
                                m.next = "DROP"
                        with m.Else():
                            m.d.sync += self.ntbs.eq(self.ntbs + 1)                    # H7
                            with m.If(self.i_last | (w2_blen <= 12)):                  # F2: 3 words
                                m.d.sync += rx_bytes.eq(12)
                                m.next = "START"
                            with m.Else():
                                m.next = "BODY"

            with m.State("BODY"):
                m.d.comb += self.i_ready.eq(1)
                with m.If(self.i_valid):
                    m.d.comb += wp.en.eq(1)
                    m.d.sync += widx.eq(widx + 1)
                    with m.If(self.i_last | (widx + 1 == endw)):                       # F2
                        m.d.sync += rx_bytes.eq((widx + 1) << 2)
                        m.next = "START"

            with m.State("DROP"):                                                      # H2-H5: to the buffer's end
                m.d.comb += self.i_ready.eq(1)
                with m.If(self.i_valid & self.i_last):
                    m.next = "HDR"

            # ---- walk
            with m.State("START"):
                m.d.sync += [bound.eq(Mux(blen < rx_bytes, blen, rx_bytes)), nndp.eq(0), widx.eq(0)]
                m.next = "NDP"

            with m.State("NDP"):
                with m.If(ndp == 0):                                                   # D1
                    m.next = "HDR"
                with m.Elif((nndp == MAX_NDPS)                                         # D2
                            | (ndp[0:2] != 0) | (ndp < NTH16_BYTES)                    # D3
                            | (ndp + NDP16_MIN > bound)):                              # D4
                    m.d.sync += self.ndp_errors.eq(self.ndp_errors + 1)
                    m.next = "HDR"
                with m.Else():
                    m.d.comb += [rp.addr.eq(ndp[2:2 + abits]), rp.en.eq(1)]
                    m.next = "NSIG"

            with m.State("NSIG"):
                m.d.sync += sig_ok.eq(rp.data == NDP16_NOCRC_SIGN)                     # D5
                m.d.comb += [rp.addr.eq(ndp[2:2 + abits] + 1), rp.en.eq(1)]
                m.next = "NLEN"

            with m.State("NLEN"):
                wlen = rp.data[0:16]
                with m.If(sig_ok & (wlen >= NDP16_MIN) & (wlen[0:2] == 0)              # D5, D6
                          & (ndp + wlen <= bound)):                                    # D7
                    m.d.sync += [nxt.eq(rp.data[16:32]), nndp.eq(nndp + 1),
                                 ent_addr.eq(ndp[2:2 + abits] + 2),
                                 ent_left.eq((wlen - 8) >> 2)]                         # E2: every slot
                    m.next = "ENT"
                with m.Else():
                    m.d.sync += self.ndp_errors.eq(self.ndp_errors + 1)
                    m.next = "HDR"

            with m.State("ENT"):
                with m.If(ent_left == 0):
                    next_ndp()
                with m.Else():
                    m.d.comb += [rp.addr.eq(ent_addr), rp.en.eq(1)]
                    m.d.sync += [ent_addr.eq(ent_addr + 1), ent_left.eq(ent_left - 1)]
                    m.next = "ENTD"

            with m.State("ENTD"):
                with m.If((e_idx == 0) | (e_len == 0)):                                # E1: Null entry ends the NDP16
                    next_ndp()
                with m.Elif((e_len < ETH_HLEN) | (e_end > bound)):                     # E3, E4
                    m.d.sync += self.dgram_errors.eq(self.dgram_errors + 1)
                    next_ndp()
                with m.Else():                                                         # E5, E6: no other limit
                    m.d.sync += [self.dgrams.eq(self.dgrams + 1), d_len.eq(e_len),     # E7
                                 fa.eq(a0[2:]), shift.eq(a0[0:2]),
                                 fleft.eq(((e_len + 5) >> 2) + 1),
                                 rem.eq(e_len + 2), first.eq(1), dv.eq(0), have.eq(0), ov.eq(0)]
                    m.next = "COPY"

            with m.State("COPY"):
                can_out = ~ov | self.o_ready
                consume = dv & (~have | can_out)
                issue = (fleft != 0) & (~dv | consume)
                m.d.comb += [rp.addr.eq(fa), rp.en.eq(issue)]
                with m.If(issue):
                    m.d.sync += [fa.eq(fa + 1), fleft.eq(fleft - 1)]
                m.d.sync += dv.eq(issue | (dv & ~consume))
                with m.If(consume):
                    m.d.sync += [prev.eq(rp.data), have.eq(1)]
                with m.If(consume & have):                                             # O1
                    m.d.sync += [ov.eq(1), odata.eq(masked), od.eq(rem <= 4), rem.eq(rem - 4), first.eq(0)]
                with m.Elif(ov & self.o_ready):
                    m.d.sync += ov.eq(0)
                    with m.If(od):
                        m.next = "ENT"
        return m
