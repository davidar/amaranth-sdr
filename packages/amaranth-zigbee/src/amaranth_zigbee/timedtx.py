"""TimedTx: one IEEE 802.15.4 frame sent at a sample time, with optional CCA before it and the ACK wait after it.

What a radio driver needs for Thread 1.2 and later (OpenThread's transmit-at-time for CSL transmitters) and what
TSCH would need too: the host writes a frame ahead of time and names the sample its first one leaves on. `MacTx`
(amaranth_zigbee.mac) is the other sender: CSMA-CA with random backoff, started now.

The frame: bytes pushed into a 128-byte buffer (`push_stb`, `push_data`): byte 0 is the PHR (MPDU length with the
FCS), then the MPDU without the FCS. Bytes past the buffer are dropped. The buffer keeps its frame after a send, so
arming again is a retry; `clear` empties it for a new frame. The AR bit and the sequence number are read from bytes 1
and 3 as they are pushed (a frame with its sequence number suppressed is not for the ACK wait).

Arming (`arm_stb` with `arm_t`, `cca`, `wait_ack`, `meta`): the transmit request is raised in the clock after the one
in which `tick` is high and the low 24 bits of `now` equal `arm_t`; the caller's transmitter latency from there to
the air is the caller's to add. `arm_t` must be 2 to 2^23 - 1 samples ahead (with `cca`: 8 symbols + 2), else LATE at once.
An empty buffer or a PHR under 3 gives EMPTY. Arming while armed is refused with ARMED and changes nothing. `cancel`
ends an armed frame up to the request (CANCELLED). `meta` is the caller's own word for the frame (a channel number,
a power setting), held on `f_meta` from the arm.

CCA (`cca`): the 8 symbols before `arm_t`, as the standard's CCA duration. Busy is carrier sense at any clock of them
(`cca_cs` and `carrier`) or, with `cca_ed`, energy: `energy` is read every half symbol, the sixteenth reading falls on
the transmit sample itself and comes too late, so the sum of fifteen readings divided by 16 is compared: busy if
above `cca_thresh` (a steady level must be 16/15 of the threshold to count). A busy channel gives CCA_BUSY and
nothing is sent. `energy` and `carrier` are the armed channel's: a caller with several receivers
selects them by `f_meta`.

The transmitter (`req`, `grant`, `deny`, `done`, `kill`): `req` is high for one clock at a time until `grant` or
`deny` answers in the same clock (an arbiter that queues would hold its answer; this block has no timeout of its
own). Denied gives BUSY. Granted, the caller's transmitter reads the frame (`count` bytes after the PHR, `rd_addr` ->
`rd_data` one clock later) and raises `done` at its end; `kill` during the frame gives ABORT.

The ACK wait (`wait_ack`, and the frame's AR bit set): after `done`, `ack_wait` symbols for a frame on the armed
channel that ends with a good FCS, frame type ACK and the frame's sequence number (`rx_eof`, `rx_crc_ok`, `rx_ftype`,
`rx_seq`, `rx_fp`: a header parser's fields, as `FrameParse` gives them). ACKED carries the ACK's Frame Pending bit;
no ACK in time gives NO_ACK. Without the wait the result is SENT at `done`.

Results: one event per arm (`ev_stb` for one clock, `ev_status`, `ev_seq` = the frame's sequence byte, `ev_fp`),
plus ARMED for a refused arm. `ev_t` is `arm_t` of the frame, or the low 24 bits of `now` for an arm that was
refused (EMPTY, LATE, ARMED).

EnergyDetect (the same file, for the ED scan): the peak of each selected channel's `energy` over a duration.
"""
from amaranth import *
from amaranth.lib import memory

__all__ = ["TimedTx", "EnergyDetect", "TT_NAMES", "TT_SENT", "TT_ACKED", "TT_NO_ACK", "TT_CCA_BUSY", "TT_LATE",
           "TT_BUSY", "TT_ARMED", "TT_CANCELLED", "TT_EMPTY", "TT_ABORT", "BUF_LEN"]

TT_SENT, TT_ACKED, TT_NO_ACK, TT_CCA_BUSY, TT_LATE, TT_BUSY, TT_ARMED, TT_CANCELLED, TT_EMPTY, TT_ABORT = range(10)
TT_NAMES = ("sent", "acked", "no_ack", "cca_busy", "late", "busy", "armed", "cancelled", "empty", "abort")
BUF_LEN = 128          # PHR + the longest MPDU


class TimedTx(Elaboratable):
    """See the module docstring. sym = samples per O-QPSK symbol (16 us) on the `now` timeline, even; meta_bits =
    width of the caller's per-frame word."""

    def __init__(self, sym=960, meta_bits=8):
        assert sym % 2 == 0 and sym >= 4
        self.sym = sym
        self.cca_samples = 8 * sym
        # the frame buffer
        self.push_stb = Signal(); self.push_data = Signal(8); self.clear = Signal()
        self.count = Signal(8)                  # the frame's bytes after the PHR without the FCS: PHR - 1
        self.rd_addr = Signal(8); self.rd_data = Signal(8)      # sync read (one clock)
        # arming
        self.arm_stb = Signal(); self.arm_t = Signal(24); self.cca = Signal(); self.wait_ack = Signal()
        self.meta = Signal(meta_bits); self.f_meta = Signal(meta_bits)
        self.cancel = Signal()
        # time: a 32-bit sample stamp and the clock it steps in
        self.now = Signal(32); self.tick = Signal()
        # CCA: configuration and the armed channel's readings
        self.cca_ed = Signal(); self.cca_cs = Signal(); self.cca_thresh = Signal(8)
        self.energy = Signal(8); self.carrier = Signal()
        # the transmitter
        self.req = Signal(); self.grant = Signal(); self.deny = Signal(); self.done = Signal(); self.kill = Signal()
        # the ACK wait: symbols, and the armed channel's parsed frame end
        self.ack_wait = Signal(8)
        self.rx_eof = Signal(); self.rx_crc_ok = Signal(); self.rx_ftype = Signal(3); self.rx_seq = Signal(8)
        self.rx_fp = Signal()
        # results
        self.ev_stb = Signal(); self.ev_status = Signal(4); self.ev_t = Signal(24); self.ev_seq = Signal(8)
        self.ev_fp = Signal()

    def elaborate(self, platform):
        m = Module()
        sym, cca_samples = self.sym, self.cca_samples
        t32, tick = self.now, self.tick

        m.submodules.tbuf = tbuf = memory.Memory(shape=8, depth=BUF_LEN, init=[])
        tw = tbuf.write_port(); tr = tbuf.read_port(domain="sync")
        m.d.comb += [tr.addr.eq(self.rd_addr), tr.en.eq(1), self.rd_data.eq(tr.data)]
        fill = Signal(8)
        m.d.comb += [tw.addr.eq(fill[0:7]), tw.data.eq(self.push_data), tw.en.eq(self.push_stb & (fill != BUF_LEN))]
        with m.If(tw.en):
            m.d.sync += fill.eq(fill + 1)
        phr = Signal(8); fc0 = Signal(8); seq = Signal(8)
        with m.If(tw.en & (fill == 0)): m.d.sync += phr.eq(tw.data)
        with m.If(tw.en & (fill == 1)): m.d.sync += fc0.eq(tw.data)
        with m.If(tw.en & (fill == 3)): m.d.sync += seq.eq(tw.data)
        m.d.comb += self.count.eq(phr - 1)
        with m.If(self.clear):                    # after the push: a clear in the clock of a push wins
            m.d.sync += fill.eq(0)

        z_cca = Signal(); z_ackw = Signal(); T = Signal(32); Ts = Signal(32); zt_t = Signal(24)
        seen = Signal(); esum = Signal(12); ecnt = Signal(range(sym // 2)); ztim = Signal(range(256 * sym))
        delta = Signal(24)
        m.d.comb += delta.eq((self.arm_t - t32[0:24])[0:24])
        lead = Mux(self.cca, cca_samples + 2, 2)
        m.d.comb += self.ev_seq.eq(seq)

        def res(status, fp=0, t=None):
            return [self.ev_stb.eq(1), self.ev_status.eq(status), self.ev_fp.eq(fp),
                    self.ev_t.eq(zt_t if t is None else t)]

        with m.FSM():
            with m.State("IDLE"):
                with m.If(self.arm_stb):
                    with m.If((fill == 0) | (phr < 3)):
                        m.d.comb += res(TT_EMPTY, t=t32[0:24])
                    with m.Elif((delta < lead) | delta[23]):
                        m.d.comb += res(TT_LATE, t=t32[0:24])
                    with m.Else():
                        m.d.sync += [T.eq(t32 + delta), Ts.eq(t32 + delta - cca_samples), zt_t.eq(self.arm_t),
                                     z_cca.eq(self.cca), z_ackw.eq(self.wait_ack), self.f_meta.eq(self.meta)]
                        m.next = "ARMED"
            with m.State("ARMED"):
                with m.If(self.cancel):
                    m.d.comb += res(TT_CANCELLED)
                    m.next = "IDLE"
                with m.Elif(self.arm_stb):
                    m.d.comb += res(TT_ARMED, t=t32[0:24])
                with m.Elif(tick & z_cca & (t32 == Ts)):
                    m.d.sync += [seen.eq(0), esum.eq(0), ecnt.eq(0)]
                    m.next = "CCA"
                with m.Elif(tick & ~z_cca & (t32 == T)):
                    m.next = "REQ"
            with m.State("CCA"):                  # 8 symbols: carrier sense throughout, an energy reading per half symbol
                with m.If(self.cca_cs & self.carrier):
                    m.d.sync += seen.eq(1)
                with m.If(tick):
                    m.d.sync += ecnt.eq(Mux(ecnt == sym // 2 - 1, 0, ecnt + 1))
                    with m.If(ecnt == sym // 2 - 1):
                        m.d.sync += esum.eq(esum + self.energy)
                with m.If(self.cancel):
                    m.d.comb += res(TT_CANCELLED)
                    m.next = "IDLE"
                with m.Elif(tick & (t32 == T)):
                    with m.If(seen | (self.cca_ed & (esum[4:12] > self.cca_thresh))):
                        m.d.comb += res(TT_CCA_BUSY)
                        m.next = "IDLE"
                    with m.Else():
                        m.next = "REQ"
            with m.State("REQ"):                  # granted or refused by the caller's arbiter
                m.d.comb += self.req.eq(1)
                with m.If(self.grant):
                    m.next = "SEND"
                with m.Elif(self.deny):
                    m.d.comb += res(TT_BUSY)
                    m.next = "IDLE"
            with m.State("SEND"):
                with m.If(self.kill):
                    m.d.comb += res(TT_ABORT)
                    m.next = "IDLE"
                with m.Elif(self.done):
                    with m.If(fc0[5] & z_ackw):
                        m.d.sync += ztim.eq(self.ack_wait * sym)
                        m.next = "ACKW"
                    with m.Else():
                        m.d.comb += res(TT_SENT)
                        m.next = "IDLE"
            with m.State("ACKW"):
                with m.If(self.rx_eof & self.rx_crc_ok & (self.rx_ftype == 2) & (self.rx_seq == seq)):
                    m.d.comb += res(TT_ACKED, self.rx_fp)
                    m.next = "IDLE"
                with m.Elif(tick):
                    m.d.sync += ztim.eq(ztim - 1)
                    with m.If(ztim == 0):
                        m.d.comb += res(TT_NO_ACK)
                        m.next = "IDLE"
        return m


class EnergyDetect(Elaboratable):
    """The peak `energy` reading of each selected channel over a duration (the ED scan of 802.15.4, all the selected
    channels of a multi-channel receiver at once).

    `start` with `mask` (one bit per channel) and `units` (duration in units of `unit` samples, not 0) begins a
    measurement; `stop` during one ends it with no result (a caller that restarts sends start again afterwards). At
    the end one result per selected channel, lowest first: `ev_stb` for one clock with `ev_ch` and `ev_peak`, each
    held back until `ev_ready`. n = channels; unit = samples per duration unit on the `tick` timeline (8 symbols =
    128 us is the 2.4 GHz CCA time and a convenient unit)."""

    def __init__(self, n, unit=7680):
        self.n, self.unit = n, unit
        self.start = Signal(); self.stop = Signal(); self.mask = Signal(n); self.units = Signal(12)
        self.tick = Signal()
        self.energy = [Signal(8, name=f"ed_energy{k}") for k in range(n)]
        self.ev_stb = Signal(); self.ev_ch = Signal(range(n + 1)); self.ev_peak = Signal(8); self.ev_ready = Signal()
        self.busy = Signal()

    def elaborate(self, platform):
        m = Module()
        n, unit = self.n, self.unit
        ed_mask = Signal(n); ed_units = Signal(12); ed_sub = Signal(range(unit))
        peak = [Signal(8, name=f"ed_peak{k}") for k in range(n)]
        ed_n = self.ev_ch
        m.d.comb += self.ev_peak.eq(Array(peak + [C(0, 8)])[ed_n])
        with m.FSM() as fsm:
            with m.State("IDLE"):
                with m.If(self.start):
                    m.d.sync += [ed_mask.eq(self.mask), ed_units.eq(self.units), ed_sub.eq(0)] + [p.eq(0) for p in peak]
                    m.next = "RUN"
            with m.State("RUN"):
                for k in range(n):
                    with m.If(self.energy[k] > peak[k]):
                        m.d.sync += peak[k].eq(self.energy[k])
                with m.If(self.stop):
                    m.next = "IDLE"
                with m.Elif(self.tick):
                    m.d.sync += ed_sub.eq(ed_sub + 1)
                    with m.If(ed_sub == unit - 1):
                        m.d.sync += [ed_sub.eq(0), ed_units.eq(ed_units - 1)]
                        with m.If(ed_units == 1):
                            m.d.sync += ed_n.eq(0)
                            m.next = "EMIT"
            with m.State("EMIT"):
                with m.If(ed_n == n):
                    m.next = "IDLE"
                with m.Elif(~Array(list(ed_mask) + [C(0, 1)])[ed_n]):
                    m.d.sync += ed_n.eq(ed_n + 1)
                with m.Elif(self.ev_ready):
                    m.d.comb += self.ev_stb.eq(1)
                    m.d.sync += ed_n.eq(ed_n + 1)
        m.d.comb += self.busy.eq(~fsm.ongoing("IDLE"))
        return m
