"""IEEE 802.15.4 2.4 GHz O-QPSK modulator: bytes in, 60 MS/s half-sine O-QPSK baseband out.

Input: PHR + PSDU bytes on data/valid/ready/last. With `gen_crc` (sampled when the first byte is
offered) the caller sends PHR + MPDU without the FCS and the block appends CRC-16 (computed over the
bytes after the PHR, low byte first); the PHR must still count the FCS. The block prepends the
preamble (4 x 0x00) and SFD (0xA7).

Output: one sample per `stb` (every second clock while `busy`), 30 samples per chip, amplitude 2047
(12 bits) in the 16-bit field; even chips on I, odd chips on Q delayed by one chip; a one-chip tail
lets the last Q pulse finish. No samples (no stb) are produced while idle. `model.tx_golden` is the
bit-exact reference.

The next byte is fetched a whole byte-time (3840 clocks) before it is needed. If the caller has not
supplied it by then (underrun), the frame ends there: the waveform finishes cleanly but is truncated.
"""
from amaranth import *
from amaranth.lib import wiring
from amaranth.lib.wiring import In, Out

from amaranth_ieee802154 import model as M
from amaranth_ieee802154.rx import crc16_byte

F_IDLE, F_HDR, F_DATA, F_CRC0, F_CRC1, F_DONE = range(6)
HDR = list(M.PREAMBLE) + [M.SFD]


def chip_word(s):
    return sum(c << n for n, c in enumerate(M.CHIPS[s]))


class ZigbeeTx(wiring.Component):
    def __init__(self):
        super().__init__({
            "data": In(8), "valid": In(1), "ready": Out(1), "last": In(1), "gen_crc": In(1),
            "i": Out(signed(16)), "q": Out(signed(16)), "stb": Out(1), "busy": Out(1),
        })

    def elaborate(self, platform):
        m = Module()
        table = Array(Const(chip_word(s), 32) for s in range(16))
        sinq = Array(Const(v, 12) for v in M.SIN_Q)
        hdr = Array(Const(v, 8) for v in HDR)

        busy = Signal()
        m.d.comb += self.busy.eq(busy)

        # ---------------- byte feeder: keeps one byte (nb) ready for the chip generator ----------------
        fstate = Signal(range(6), init=F_IDLE)
        hidx = Signal(3); nb = Signal(8); nb_v = Signal(); nb_end = Signal()
        first = Signal(); crc = Signal(16); gcrc = Signal()

        m.d.comb += self.ready.eq(busy & (fstate == F_DATA) & ~nb_v)

        with m.If(~busy & self.valid):
            m.d.sync += [busy.eq(1), fstate.eq(F_HDR), hidx.eq(0), gcrc.eq(self.gen_crc),
                         first.eq(1), crc.eq(0), nb_v.eq(0), nb_end.eq(0)]
        with m.Elif(busy & ~nb_v):
            with m.Switch(fstate):
                with m.Case(F_HDR):
                    m.d.sync += [nb.eq(hdr[hidx]), nb_v.eq(1), hidx.eq(hidx + 1)]
                    with m.If(hidx == len(HDR) - 1):
                        m.d.sync += fstate.eq(F_DATA)
                with m.Case(F_DATA):
                    with m.If(self.valid):
                        m.d.sync += [nb.eq(self.data), nb_v.eq(1), first.eq(0)]
                        with m.If(~first):
                            m.d.sync += crc.eq(crc16_byte(crc, self.data))
                        with m.If(self.last):
                            with m.If(gcrc):
                                m.d.sync += fstate.eq(F_CRC0)
                            with m.Else():
                                m.d.sync += [nb_end.eq(1), fstate.eq(F_DONE)]
                with m.Case(F_CRC0):
                    m.d.sync += [nb.eq(crc[:8]), nb_v.eq(1), fstate.eq(F_CRC1)]
                with m.Case(F_CRC1):
                    m.d.sync += [nb.eq(crc[8:]), nb_v.eq(1), nb_end.eq(1), fstate.eq(F_DONE)]

        # ---------------- chip generator ----------------
        running = Signal(); tick = Signal()
        u = Signal(range(M.TX_SPS)); k = Signal(5); hi = Signal(); cur_hi = Signal(4)
        sym = Signal(32); byte_end = Signal()
        cur_v = Signal(); prev_v = Signal(); prev_c = Signal()
        sa = Signal(12); sb = Signal(12)

        m.d.sync += self.stb.eq(0)
        m.d.sync += [sa.eq(sinq[u]), sb.eq(sinq[(M.TX_SPS - u)[:5]])]   # sin(pi u/60), sin(pi (u+30)/60)

        def load_byte():
            return [cur_hi.eq(nb[4:]), sym.eq(table[nb[:4]]), hi.eq(0), k.eq(0),
                    byte_end.eq(nb_end), nb_v.eq(0), cur_v.eq(1)]

        with m.If(busy & ~running & nb_v & (fstate != F_IDLE)):
            m.d.sync += [running.eq(1), tick.eq(0), u.eq(0), prev_v.eq(0)] + load_byte()
        with m.Elif(running):
            m.d.sync += tick.eq(~tick)
            with m.If(tick):
                c = sym[0]
                cur_val = Mux(cur_v, Mux(c, sa, -sa), 0)
                prev_val = Mux(prev_v, Mux(prev_c, sb, -sb), 0)
                m.d.sync += [
                    self.i.eq(Mux(k[0], prev_val, cur_val)),
                    self.q.eq(Mux(k[0], cur_val, prev_val)),
                    self.stb.eq(1),
                    u.eq(u + 1),
                ]
                with m.If(u == M.TX_SPS - 1):
                    m.d.sync += [u.eq(0), prev_c.eq(c), prev_v.eq(cur_v)]
                    with m.If(cur_v):
                        with m.If(k == 31):
                            with m.If(~hi):
                                m.d.sync += [sym.eq(table[cur_hi]), hi.eq(1), k.eq(0)]
                            with m.Elif(byte_end | ~nb_v):
                                m.d.sync += [cur_v.eq(0), k.eq(0)]          # one-chip tail
                            with m.Else():
                                m.d.sync += load_byte()
                        with m.Else():
                            m.d.sync += [k.eq(k + 1), sym.eq(sym >> 1)]
                    with m.Else():                                          # tail done
                        m.d.sync += [running.eq(0), busy.eq(0), fstate.eq(F_IDLE),
                                     nb_v.eq(0), nb_end.eq(0)]
        return m
