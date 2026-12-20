r"""DsssTx: 802.11 DSSS transmitter of the access point, 1 Mbit/s DBPSK and 2 Mbit/s DQPSK (clause 15), long or
short PPDU (clause 16.2.2), with an ACK fast path. Bit-exact to dsss_fixed.golden_tx / dsss_fixed.symbols.

    arm (rate, short, length, add_fcs | ack RA/duration, T)
      bit generator: SYNC + SFD | SIGNAL SERVICE LENGTH + CRC-16 | PSDU (byte stream or the ACK's 10 octets) + FCS
      -> scrambler (15.3.4; seed [1101100] long, [0011011] short) -> DBPSK / DQPSK phase accumulator q (a = j^q)
      -> symbol shaper: out(60k + r) = a_k W0[r] + a_{k-1} W1[r] + a_{k-2} W2[r]   (W = 180-sample ROM, the
         Barker symbol through the pulse filter; adds and sign swaps only)
      -> x scale (WifiTx convention: per-axis RMS 512 codes for DQPSK) -> NCO to the channel (optional) -> 12-bit

Timing: one sync domain, 60 MS/s strobe `stb` never closer than `period` clocks (2 at 120 MHz). The frame starts
in the clock where stb comes with now == T (timed) or at the first strobe once symbol 0 is prepared (immediate,
a few clocks after arm). The start strobe emits sample n0 = 60 - PULSE_HALF (the first nonzero pre-ringing
sample of symbol 0); the first chip of symbol 0 is 24 strobes later; every output appears OUT_LAT clocks after
its strobe (registered; NCO or its matched bypass). Symbol k+1 is prepared while block k is on the air.

Ports (as WifiTx where they mean the same thing):
  arm, rate (0 = 1 Mbit/s, 1 = 2 Mbit/s), short (needs rate 1), length (PSDU octets incl. FCS, 14..4095), add_fcs,
  ack (ACK from ack_ra / ack_dur, 1 Mbit/s long preamble, FCS computed), at_en / start_at (24-bit `now`), cancel;
  byte_data / byte_valid / byte_ready; scale, nco_en, nco_inc, service (default 0x04 locked clocks)
  out: o_i, o_q, o_stb, tx_active, busy, started, status / status_stb (sent late cancelled underrun refused),
       underruns

Implemented from IEEE Std 802.11-2024.
"""
import numpy as np
from amaranth import *
from amaranth.lib import wiring, memory
from amaranth.lib.wiring import In, Out

from amaranth_dsp.nco import NcoMix

from . import dsss_fixed as M

OUT_W = 12
NCO_DROP = 16
NCO_LAT = 5                     # NcoMix: input registered, 4 stages, output register
MIN_LEAD = 8
ST_SENT, ST_LATE, ST_CANCELLED, ST_UNDERRUN, ST_REFUSED = range(5)
STATUS = ["sent", "late", "cancelled", "underrun", "refused"]
N0 = 60 - M.PULSE_HALF          # first emitted sample of block 0
R_LAST = M.PULSE_HALF - 1       # last emitted sample of block N+1
V_W = M.W_BITS + 3              # |sum of three ROM values| < 3 x 2^15
OUT_LAT = 3 + NCO_LAT           # strobe -> o_i/o_q: ROM+sum, scale, round/sat, then NCO (or bypass)


class DsssTx(wiring.Component):
    def __init__(self, period=2):
        self.period = period
        super().__init__({
            "stb": In(1), "now": In(24),
            "arm": In(1), "rate": In(1), "short": In(1), "length": In(12), "add_fcs": In(1), "ack": In(1),
            "ack_ra": In(48), "ack_dur": In(16), "at_en": In(1), "start_at": In(24), "cancel": In(1),
            "byte_data": In(8), "byte_valid": In(1), "byte_ready": Out(1),
            "scale": In(16, init=M.TX_SCALE_DEFAULT), "nco_en": In(1), "nco_inc": In(32),
            "service": In(8, init=M.SERVICE_DEFAULT),
            "o_i": Out(signed(OUT_W)), "o_q": Out(signed(OUT_W)), "o_stb": Out(1), "tx_active": Out(1),
            "busy": Out(1), "started": Out(1), "status": Out(3), "status_stb": Out(1), "underruns": Out(16),
        })

    def elaborate(self, platform):
        m = Module()
        IDLE, ARMED, RUN = range(3)
        st = Signal(2)
        m.d.comb += self.busy.eq(st != IDLE)
        m.d.sync += self.status_stb.eq(0)

        def status(code):
            return [self.status.eq(code), self.status_stb.eq(1)]

        # frame registers
        f_rate = Signal(); f_short = Signal(); f_len = Signal(12); f_fcs = Signal(); f_ack = Signal()
        f_ackb = Signal(80); f_at = Signal(); f_T = Signal(24); f_svc = Signal(8)
        hdr32 = Signal(32)
        lead = Signal(24)
        m.d.comb += lead.eq(self.start_at - self.now)

        # ------------------------------------------------------------------ bit generator + symbol maker
        # produces one symbol (q, 2 bits) on request; `sym_ok` when the prepared symbol is valid
        G_PRE, G_HDR, G_DATA, G_DONE = range(4)
        gph = Signal(2); gcnt = Signal(16); scr = Signal(7); qacc = Signal(2); crc16 = Signal(16)
        crc32 = Signal(32); nbyte = Signal(12); bitn = Signal(3); cur = Signal(8); have = Signal()
        pre_n = Signal(8)
        nsym_left = Signal(16)          # symbols still to make
        sym_q = Signal(2); sym_ok = Signal()
        mk = Signal()                   # make a symbol now
        mk_bits = Signal(2); mk_done = Signal(2); mk_acc = Signal(2); mk_d0 = Signal()
        under = Signal(); cnt_u = Signal(16)
        m.d.comb += self.underruns.eq(cnt_u)
        stream_byte = Signal(8)
        pre_byte = Signal(8); pre_have = Signal()      # one-byte prefetch from the stream
        nfetched = Signal(12)
        m.d.comb += self.byte_ready.eq((st != IDLE) & ~f_ack & ~pre_have & (nfetched < Mux(f_fcs, f_len - 4, f_len)))
        with m.If(self.byte_ready & self.byte_valid):
            m.d.sync += [pre_byte.eq(self.byte_data), pre_have.eq(1), nfetched.eq(nfetched + 1)]

        # bits per symbol of the symbol being made
        bps = Signal(2)
        m.d.comb += bps.eq(Mux((gph == G_HDR) & f_short, 2, Mux((gph == G_DATA) & f_rate, 2, 1)))
        # the current bit
        bit = Signal(); bit_ok = Signal()
        data_bytes = Mux(f_fcs, f_len - 4, f_len)
        in_fcs = f_fcs & (nbyte >= f_len - 4)
        with m.Switch(gph):
            with m.Case(G_PRE):
                pre_bits_sync = Mux(f_short, 56, 128)
                sfd = Mux(f_short, M.SFD_SHORT, M.SFD_LONG)
                with m.If(gcnt < pre_bits_sync):
                    m.d.comb += [bit.eq(~f_short), bit_ok.eq(1)]
                with m.Else():
                    m.d.comb += [bit.eq(sfd.bit_select((gcnt - pre_bits_sync)[:4], 1)), bit_ok.eq(1)]
            with m.Case(G_HDR):
                m.d.comb += bit_ok.eq(1)
                with m.If(gcnt < 32):
                    m.d.comb += bit.eq(hdr32.bit_select(gcnt[:5], 1))
                with m.Else():
                    m.d.comb += bit.eq(~crc16.bit_select((15 - (gcnt - 32))[:4], 1))
            with m.Case(G_DATA):
                with m.If(in_fcs):
                    m.d.comb += [bit.eq(~crc32.bit_select(gcnt[:5], 1)), bit_ok.eq(1)]
                with m.Elif(f_ack):
                    m.d.comb += [bit.eq(f_ackb.bit_select(Cat(bitn, nbyte[:4]), 1)), bit_ok.eq(1)]
                with m.Else():
                    m.d.comb += [bit.eq(Mux(have, cur.bit_select(bitn, 1), 0)), bit_ok.eq(1)]
        sb = Signal()                   # scrambled bit
        m.d.comb += sb.eq(bit ^ scr[3] ^ scr[6])

        def step_bit():
            """Advance the generator past the current bit (sync statements)."""
            out = [scr.eq(Cat(sb, scr[:6]))]
            return out

        with m.If(mk):
            m.d.sync += step_bit()
            # accumulate the phase change
            with m.If(bps == 1):
                m.d.sync += [sym_q.eq(qacc + Mux(sb, 2, 0)), qacc.eq(qacc + Mux(sb, 2, 0)), sym_ok.eq(1)]
            with m.Elif(mk_done == 0):
                m.d.sync += [mk_d0.eq(sb), mk_done.eq(1)]
            with m.Else():
                dq = Mux(mk_d0, Mux(sb, 2, 3), Mux(sb, 1, 0))     # (d0, d1): 00 0, 01 1, 11 2, 10 3
                m.d.sync += [sym_q.eq(qacc + dq), qacc.eq(qacc + dq), sym_ok.eq(1), mk_done.eq(0)]
            # CRC-16 over the 32 header field bits (unscrambled)
            with m.If((gph == G_HDR) & (gcnt < 32)):
                fb = crc16[15] ^ bit
                m.d.sync += crc16.eq(Cat(C(0, 1), crc16[:15]) ^ Mux(fb, 0x1021, 0))
            # CRC-32 over the data bits before the FCS
            with m.If((gph == G_DATA) & ~in_fcs):
                fb32 = crc32[0] ^ bit
                m.d.sync += crc32.eq((crc32 >> 1) ^ Mux(fb32, 0xEDB88320, 0))
            # counters / phase changes
            with m.Switch(gph):
                with m.Case(G_PRE):
                    with m.If(gcnt == Mux(f_short, 56 + 15, 128 + 15)):
                        m.d.sync += [gph.eq(G_HDR), gcnt.eq(0)]
                    with m.Else():
                        m.d.sync += gcnt.eq(gcnt + 1)
                with m.Case(G_HDR):
                    with m.If(gcnt == 47):
                        m.d.sync += [gph.eq(G_DATA), gcnt.eq(0), nbyte.eq(0), bitn.eq(0)]
                    with m.Else():
                        m.d.sync += gcnt.eq(gcnt + 1)
                with m.Case(G_DATA):
                    with m.If(in_fcs):
                        m.d.sync += gcnt.eq(gcnt + 1)
                        with m.If(gcnt == 31):
                            m.d.sync += gph.eq(G_DONE)
                    with m.Else():
                        m.d.sync += bitn.eq(bitn + 1)
                        with m.If(bitn == 7):
                            m.d.sync += [nbyte.eq(nbyte + 1), have.eq(0), gcnt.eq(0)]
                            with m.If(~f_fcs & (nbyte + 1 == f_len)):
                                m.d.sync += gph.eq(G_DONE)
        # load the next stream byte into `cur` when the generator needs it
        need_byte = (gph == G_DATA) & ~f_ack & ~in_fcs & ~have & (nbyte < data_bytes)
        with m.If(need_byte & pre_have & ~mk):
            m.d.sync += [cur.eq(pre_byte), have.eq(1), pre_have.eq(0)]

        # symbol making FSM: when asked (want), run mk for bps clocks
        making = Signal()
        m.d.comb += mk.eq(making & ((gph != G_DATA) | f_ack | in_fcs | have))
        with m.If(mk & (((bps == 1)) | (mk_done == 1))):
            m.d.sync += making.eq(0)

        # ------------------------------------------------------------------ output engine
        a_q = [Signal(2, name=f"aq{k}") for k in range(3)]     # a_k, a_{k-1}, a_{k-2}
        a_v = [Signal(name=f"av{k}") for k in range(3)]
        r = Signal(range(60)); blk = Signal(16); nblk_last = Signal(16)
        live = Signal()
        rom = [M.W_ROM[60 * s:60 * s + 60] for s in range(3)]
        wv = [Signal(signed(16), name=f"w{s}") for s in range(3)]
        rr = Signal(range(60)); q0 = Signal(2); v0 = Signal()
        for s in range(3):
            with m.Switch(rr):
                for k in range(60):
                    with m.Case(k):
                        m.d.comb += wv[s].eq(int(rom[s][k]))

        def contrib(s, part):
            q = q0 if s == 0 else a_q[s]
            re = Mux(q == 0, wv[s], Mux(q == 2, -wv[s], 0))
            im = Mux(q == 1, wv[s], Mux(q == 3, -wv[s], 0))
            v = re if part == 0 else im
            return Mux(v0 if s == 0 else a_v[s], v, 0)

        vr = Signal(signed(V_W)); vi = Signal(signed(V_W)); v_live = Signal(); v_stb = Signal()
        mr = Signal(signed(V_W + 17)); mi = Signal(signed(V_W + 17)); m_live = Signal(); m_stb = Signal()
        oi = Signal(signed(OUT_W)); oq = Signal(signed(OUT_W)); o_live = Signal(); o_stb = Signal()

        start = Signal()
        m.d.comb += start.eq((st == ARMED) & self.stb & sym_ok & (~f_at | (self.now == f_T)))
        late_at_T = (st == ARMED) & self.stb & f_at & (self.now == f_T) & ~sym_ok
        m.d.comb += self.started.eq(start)
        m.d.comb += [rr.eq(Mux(start, N0, r)), q0.eq(Mux(start, sym_q, a_q[0])), v0.eq(start | a_v[0])]
        emit = Signal()
        m.d.comb += emit.eq(self.stb & (start | live))

        # stage 1: sum
        m.d.sync += [v_stb.eq(self.stb), v_live.eq(emit)]
        with m.If(self.stb):
            m.d.sync += [vr.eq(Mux(emit, contrib(0, 0) + contrib(1, 0) + contrib(2, 0), 0)),
                         vi.eq(Mux(emit, contrib(0, 1) + contrib(1, 1) + contrib(2, 1), 0))]
        # stage 2: scale
        m.d.sync += [m_stb.eq(v_stb), m_live.eq(v_live)]
        with m.If(v_stb):
            m.d.sync += [mr.eq(vr * self.scale), mi.eq(vi * self.scale)]
        # stage 3: round, saturate
        half = 1 << (M.TX_SCALE_SHIFT - 1)
        lim = 1 << (OUT_W - 1)

        def rs(x):
            y = (x + half) >> M.TX_SCALE_SHIFT
            return Mux(y > lim - 1, lim - 1, Mux(y < -lim, -lim, y))
        m.d.sync += [o_stb.eq(m_stb), o_live.eq(m_live)]
        with m.If(m_stb):
            m.d.sync += [oi.eq(rs(mr)), oq.eq(rs(mi))]
        # NCO or bypass (4 clocks)
        m.submodules.nco = nco = NcoMix(OUT_W, OUT_W, NCO_DROP, +1, True, True)
        m.d.comb += [nco.i_in.eq(oi), nco.q_in.eq(oq), nco.stb_in.eq(o_stb & o_live), nco.inc.eq(self.nco_inc),
                     nco.phase0.eq(0), nco.load.eq(start)]
        bi = [Signal(signed(OUT_W), name=f"bi{k}") for k in range(NCO_LAT)]
        bq = [Signal(signed(OUT_W), name=f"bq{k}") for k in range(NCO_LAT)]
        bl = Signal(NCO_LAT); bs = Signal(NCO_LAT)
        m.d.sync += [bi[0].eq(oi), bq[0].eq(oq), bl.eq(Cat(o_live, bl[:-1])), bs.eq(Cat(o_stb, bs[:-1]))]
        m.d.sync += [bi[k].eq(bi[k - 1]) for k in range(1, NCO_LAT)] + [bq[k].eq(bq[k - 1]) for k in range(1, NCO_LAT)]
        m.d.comb += [self.o_i.eq(Mux(self.nco_en & bl[-1], nco.i, Mux(bl[-1], bi[-1], 0))),
                     self.o_q.eq(Mux(self.nco_en & bl[-1], nco.q, Mux(bl[-1], bq[-1], 0))),
                     self.o_stb.eq(bs[-1]), self.tx_active.eq(bl[-1])]
        pipe_busy = Signal()
        m.d.comb += pipe_busy.eq(v_live | m_live | o_live | bl.any())

        # ------------------------------------------------------------------ control
        nsym_total = Signal(16)
        hdr_len = Signal(16)
        with m.Switch(st):
            with m.Case(IDLE):
                with m.If(self.arm):
                    rate = Mux(self.ack, 0, self.rate)
                    shrt = Mux(self.ack, 0, self.short & self.rate)
                    ln = Mux(self.ack, 14, self.length)
                    lus = Mux(rate, ln << 2, ln << 3)
                    sig = Mux(rate, C(0x14, 8), C(0x0A, 8))
                    nsy = Mux(shrt, 72 + 24, 144 + 48) + Mux(rate, ln << 2, ln << 3)
                    m.d.sync += [f_rate.eq(rate), f_short.eq(shrt), f_len.eq(ln), f_fcs.eq(self.add_fcs | self.ack),
                                 f_ack.eq(self.ack), f_at.eq(self.at_en), f_T.eq(self.start_at),
                                 f_ackb.eq(Cat(C(0xD4, 8), C(0, 8), self.ack_dur, self.ack_ra)),
                                 hdr32.eq(Cat(sig, self.service, lus)),
                                 gph.eq(G_PRE), gcnt.eq(0), scr.eq(Mux(shrt, M.SEED_SHORT, M.SEED_LONG)),
                                 qacc.eq(0), crc16.eq(0xFFFF), crc32.eq(0xFFFFFFFF), nbyte.eq(0), bitn.eq(0),
                                 have.eq(0), pre_have.eq(0), nfetched.eq(0), sym_ok.eq(0), making.eq(1),
                                 mk_done.eq(0), under.eq(0), nsym_left.eq(nsy), nsym_total.eq(nsy),
                                 a_v[0].eq(0), a_v[1].eq(0), a_v[2].eq(0)]
                    with m.If(self.at_en & ((lead < MIN_LEAD) | lead[23])):
                        m.d.sync += status(ST_LATE)
                    with m.Else():
                        m.d.sync += st.eq(ARMED)
            with m.Case(ARMED):
                with m.If(self.arm):
                    m.d.sync += status(ST_REFUSED)
                with m.If(self.cancel):
                    m.d.sync += [st.eq(IDLE)] + status(ST_CANCELLED)
                with m.Elif(late_at_T):
                    m.d.sync += [st.eq(IDLE)] + status(ST_LATE)
                with m.Elif(start):
                    # block 0 starts at r = N0 with a_0 = the prepared symbol
                    m.d.sync += [st.eq(RUN), live.eq(1), r.eq(N0 + 1), blk.eq(0),
                                 a_q[0].eq(sym_q), a_v[0].eq(1), sym_ok.eq(0), nsym_left.eq(nsym_left - 1),
                                 making.eq(nsym_left != 1)]
            with m.Case(RUN):
                with m.If(self.arm):
                    m.d.sync += status(ST_REFUSED)
                with m.If(self.stb & live):
                    with m.If((blk == nsym_total + 1) & (r == R_LAST)):
                        m.d.sync += live.eq(0)
                    with m.Elif(r == 59):
                        # next block: shift symbols in
                        m.d.sync += [r.eq(0), blk.eq(blk + 1), a_q[1].eq(a_q[0]), a_v[1].eq(a_v[0]),
                                     a_q[2].eq(a_q[1]), a_v[2].eq(a_v[1])]
                        with m.If(nsym_left != 0):
                            with m.If(~sym_ok):
                                m.d.sync += [under.eq(1), cnt_u.eq(cnt_u + 1)]
                            m.d.sync += [a_q[0].eq(sym_q), a_v[0].eq(1), sym_ok.eq(0), nsym_left.eq(nsym_left - 1),
                                         making.eq(nsym_left != 1)]
                        with m.Else():
                            m.d.sync += a_v[0].eq(0)
                    with m.Else():
                        m.d.sync += r.eq(r + 1)
                with m.If(~live & ~pipe_busy & ~self.stb):
                    m.d.sync += [st.eq(IDLE)] + status(Mux(under, ST_UNDERRUN, ST_SENT))
        return m


def golden_frame(psdu_or_ack, rate=0, short=False, scale=M.TX_SCALE_DEFAULT, inc=None, service=M.SERVICE_DEFAULT):
    return M.tx_frame(psdu_or_ack, rate, short, service, None, scale, inc)


def main(argv=None):
    """python -m amaranth_wifi.dssstx OUTDIR: Yosys synth_xilinx (xc7) out-of-context estimate of DsssTx."""
    import os, subprocess, sys
    from amaranth.back import rtlil
    argv = sys.argv[1:] if argv is None else argv
    out = argv[0]
    os.makedirs(out, exist_ok=True)
    il = os.path.join(out, "dssstx.il")
    with open(il, "w") as f:
        f.write(rtlil.convert(DsssTx(), name="dssstx"))
    log = os.path.join(out, "dssstx.xc7.log")
    subprocess.run([os.environ.get("YOSYS", "yosys"), "-q", "-l", log, "-p",
                    f"read_rtlil {il}; synth_xilinx -family xc7 -top dssstx; stat"], check=True,
                   stdout=subprocess.DEVNULL)
    print(log)


if __name__ == "__main__":
    main()
