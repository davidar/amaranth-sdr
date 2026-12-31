"""VrtStream: complex samples to VITA 49 (VRT) packets in gateware: IF data packets with stream ID and TSI/TSF
timestamps, and IF context packets (RF reference, IF offset, gain, sample rate, payload format) in the same output
stream, in order (formats: amaranth_vrt.codec, which builds the exact bytes).

Writer ("fast" domain, a sample strobe at most every second clock): the selected source's samples (sc16, I in
[15:0]) go into the data FIFO (`data_depth` words) in chunks of `chunk` samples (samples per packet; 0 or more than
`max_samples` means `default_samples`; a non-zero `max_dgram` input (sync, the largest packet the consumer takes, in
bytes) cuts it to (max_dgram - 20) / 4 samples; a cap lowered mid-chunk closes the open chunk at its next sample). A
chunk is kept only if the data FIFO has room for all of it and the metadata FIFO for its entry plus one context entry
when it starts; otherwise the whole chunk is dropped and counted (`gaps`, `refused` samples, the `gap_stb` tap), so
the timestamp of the next packet jumps by exactly the samples lost. A kept chunk's entry (timestamp of its first
sample, sample count, stream ID = src, tag, the 16-bit sum of its payload in the network byte view) goes into the
metadata FIFO after its last word. Context entries (timestamp = the newest sample's) go into the same FIFO, so their
order relative to the data packets is kept: at stream start, on `brk` (the source's settings changed: the open chunk is
closed first), on a change of src, on `ctx_req` (a sync-domain strobe: pulse it when the context registers change or a
consumer wants one), and every `ctx_period` fast clocks (change indicator 0). The context registers ctx_rf (RF
reference) and ctx_gain are inputs, the same for every stream; ctx_rate and ctx_if are a combinational lookup of
ctx_src / ctx_tag by the caller. While ctx_rf is 0 (not yet known) every context carries the change indicator. fmt =
sc16 streams; with the build option sc12=True (default off: the netlist is then the sc16-only one) fmt = sc12 streams
too, as link-efficient 12-bit items (codec "sc12": 4 samples in 3 words, 25 % fewer payload bytes); any other fmt
streams nothing and raises `fmt_refused`.

sc12 (sc12=True): the data FIFO still holds one sc16 word per sample; the writer latches the format at a chunk's first
sample (one chunk = one format; a format change closes the open chunk and requests a context), rounds the effective
chunk down to a multiple of 4 samples and sums the payload in the packed byte view (per sample, by its position mod 2
in the 24-bit item stream). A chunk closed early with n % 4 == 3 (end of a burst, a retune, a stop) would be ambiguous
on the wire (floor(96 / 24) = 4 items), so its last sample is dropped: counted in `refused`, left out of the sum, still
read out of the FIFO by the reader, and the next packet's timestamp jumps by it. Each metadata entry carries the
format bit; the reader packs the 12-bit items MSB first into words as it reads the FIFO (a 56-bit shift register: one
sample in and up to one word out per clock) and zero-fills the last word; context packets state the packing in their
payload format word.

utc (build option): utc_sec / utc_ticks are the UTC label of the sample `time` counts (a PPS-disciplined clock carried
beside it) and utc_ok says the label is valid and wanted. While utc_ok a packet's timestamp is VITA 49.2 TSI 1 (UTC) /
TSF 1 (sample count, rolling over at the second): word 2 = the seconds, words 3-4 = the ticks of the first sample
(data) / the newest sample (context); else TSI 3 / 0 / the 64-bit sample counter. Without the option none of this
exists.

Reader ("sync" domain): when the metadata FIFO holds an entry, a consumer exists (`peer_valid`) and `may_start`, it
gathers every entry that is ready into one batch (at most `kmax`, and at most the framing's `max_bytes`), computes each
packet's checksum terms in a pipeline when the framing wants a checksum (store and forward: the payload sums came with
the entries), then sends the batch: the framing's batch header, each packet with the framing's per-packet prefix in
front of its VRT header and the payload words straight out of the data FIFO, and a zero tail word when the framing
asks for one. Without a consumer, entries and their samples are discarded and counted (`nopeer`). The VRT 4-bit packet
count is kept per packet stream, as VITA 49 defines it: one counter per (packet type, stream ID), i.e. one for each
source's data packets and one for each source's context packets (2 * n_src counters). A packet takes its stream's
count when its entry is gathered into a batch (a gathered batch is always sent whole); discarded entries take none.

Takeover (`peer_new`, a sync strobe: a new consumer took the stream): entries already in the metadata FIFO were
recorded before it but go to whichever consumer is current when their batch is gathered, so a context entry queued
by the writer would reach the new consumer only after those data packets. Instead the reader remembers the strobe and
starts the next batch with a context packet of its own (the head entry's stream ID, tag and timestamp, change
indicator 1) unless that batch starts with a context entry anyway: a new consumer's first packet is always a context
packet. A batch already in flight completes.

Framing: the default `Framing` sends bare VRT packets, back to back, `o_last` on each packet's last word (so a
datagram sink can take one packet per frame). A subclass wraps them: a fixed batch header and an index entry per
packet (a container format that lists every length before the first packet, which is why the batching lives here:
the stream knows all k lengths before word 0), a per-packet prefix (e.g. Ethernet + IPv6 + UDP headers, word aligned)
and a one's complement checksum over the packet (e.g. UDP's). See the `Framing` docstring for the hooks.

Provenance: VITA 49.0 / 49.2 packet layout as amaranth_vrt.codec; RFC 1071 for the one's complement sum. Ours.
"""
from amaranth import *
from amaranth.lib.cdc import FFSynchronizer
from amaranth.lib.fifo import AsyncFIFO
from amaranth.lib.memory import Memory

from . import codec as V

__all__ = ["VrtStream", "Framing", "FMT_SC16", "FMT_SC12"]

FMT_SC16, FMT_SC12 = 0, 1     # the fmt input
CB = 11                      # sample count bits (max_samples <= 2047)
SB = 28                      # payload sum bits: 2047 * 2 * 65535 < 2**28
CTX_WORDS = V.CTX_FIELD_WORDS                                   # words after the VRT header of a context packet


def _halves(v, nbits):
    """The 16-bit big-endian words of a big-endian field held as an integer value: its natural 16-bit slices."""
    return [v[i:i + 16] for i in range(0, nbits, 16)]


def _bsum(data):
    """Sum of the big-endian 16-bit view of bytes (even length), unfolded."""
    return sum((data[i] << 8) | data[i + 1] for i in range(0, len(data), 2))


def be_bytes(v, nb):
    """The bytes of value `v` (nb bytes wide), most significant first: the wire order of a big-endian field."""
    return [v[8 * (nb - 1 - i):8 * (nb - i)] for i in range(nb)]


def _gray_decode(m, g, name):
    n = len(g)
    dec = [Signal(name=f"{name}_d{i}") for i in range(n)]
    m.d.comb += dec[n - 1].eq(g[n - 1])
    for i in range(n - 2, -1, -1):
        m.d.comb += dec[i].eq(dec[i + 1] ^ g[i])
    return Cat(*dec)


def cross_count(m, name, inc, src, width=16):
    """A count kept in domain `src` (incremented while `inc`), carried into "sync" Gray-coded and accumulated there as
    a 32-bit counter. The source side is reset_less (a source-domain reset must not make the count jump back); the sync
    side accumulates differences, so a sync reset restarts the accumulator from 0 without a jump.
    Returns (accumulator, delta this clock)."""
    b = Signal(width, name=f"{name}_bin", reset_less=True)
    g = Signal(width, name=f"{name}_gray", reset_less=True)
    with m.If(inc):
        m.d[src] += b.eq(b + 1)
    m.d[src] += g.eq(b ^ (b >> 1))
    gs = Signal(width, name=f"{name}_gs")
    m.submodules[f"{name}_sync"] = FFSynchronizer(g, gs, o_domain="sync", stages=2)
    dec = _gray_decode(m, gs, name)
    cur = Signal(width, name=f"{name}_cur", reset_less=True)
    prev = Signal(width, name=f"{name}_prev", reset_less=True)
    delta = Signal(width, name=f"{name}_delta")
    acc = Signal(32, name=f"{name}_acc")
    m.d.sync += [cur.eq(dec), prev.eq(cur)]
    m.d.comb += delta.eq(cur - prev)
    m.d.sync += acc.eq(acc + delta)
    return acc, delta


class Framing:
    """How VrtStream wraps its packets. This base class is the bare form: VRT packets back to back, no prefix, no
    batch header, no checksum, `o_last` on every packet's last word. A subclass overrides the attributes and hooks:

      max_bytes       the largest batch in bytes (the bare form: the bound on what one batch gathers)
      overhead        bytes in front of each packet's VRT header (a word multiple); prefix() returns them
      len_offset      added to the packet's byte length to form `a_U` / `r_U`, the length the framing's headers and
                      checksum use (e.g. 8: a UDP length)
      fixed           bytes of the batch header + index terminator; entry_bytes per packet in the index;
                      tail_bytes reserved for a possible zero tail word (the batch size bounds: fixed + entry_bytes * k
                      + slots + tail_bytes <= max_bytes, a slot = overhead + packet bytes)
      checksum        True: VrtStream sums each packet in the one's complement 16-bit view (header, stream ID,
                      timestamps, context fields or payload) plus sum_packet(a_U) plus sum_const(), folds it, and
                      stores ~sum per packet; prefix() receives it (0 is sent as 0xFFFF, as UDP wants)
      batch_last      True: `o_last` only on a batch's last word (the batch is one frame); False: on each packet's
      first_state     the reader state after the checksum pipeline: "HDR" (no batch header) or the first of the
                      states container_states() emits, which end in "HDR"

    Hooks, called once from VrtStream.elaborate in this order: check(stream), ports(stream) (from __init__),
    elab(m, stream) (state of its own, e.g. the consumer's address latched per batch), latch() (statements run when
    a batch starts), sum_packet(a_U), sum_const(), flush(m, k, tot, tail) (sync statements at the end of gathering:
    the batch layout registers and `tail`), prefix(r_U, csum) (bytes before a packet's VRT header),
    container_states(m, s) (the reader states between the pipeline and the first packet)."""

    max_bytes = 16384
    overhead = 0
    len_offset = 0
    fixed = 0
    entry_bytes = 0
    tail_bytes = 0
    checksum = False
    batch_last = False
    first_state = "HDR"

    def __init__(self, max_bytes=16384):
        self.max_bytes = max_bytes

    def check(self, stream):
        assert V.HDR_BYTES + 4 * stream.max_samples <= self.max_bytes, "a full chunk must fit in one batch"

    def ports(self, stream):
        pass

    def elab(self, m, stream):
        pass

    def latch(self):
        return []

    def sum_packet(self, a_U):
        return 0

    def sum_const(self):
        return []

    def flush(self, m, k, tot, tail):
        return []

    def prefix(self, r_U, csum):
        return []

    def container_states(self, m, s):
        pass


class VrtStream(Elaboratable):
    """Ports (fast): src_i/src_q/src_stb[k], time (64, the sample counter), enable, cont, src, fmt, chunk, nburst,
    tag, brk; utc_sec/utc_ticks/utc_ok (utc=True); taps gap_stb, space, fmt_refused. (sync): o_data/o_last/o_valid/
    o_ready (the framed output, big-endian bytes on the wire = o_data[7:0] first), may_start, peer_valid, ctx_req,
    peer_new (a new consumer: the next batch starts with a context packet); ctx_src/ctx_tag out and ctx_rate/ctx_if in
    (64-bit VRT fixed-point fields, a combinational lookup of ctx_src/ctx_tag by the caller); the context registers
    ctx_rf (64, RF reference frequency; 0 = not yet known, which forces the change indicator) and ctx_gain (32, the gain
    field); max_dgram (16, the largest packet in bytes; 0 = no runtime cap); status frames (data packets sent),
    contexts, batches, gaps (chunks), refused (samples), nopeer (packets discarded), hwm (data FIFO high-water mark).

    Build parameters: data_depth, meta_depth, n_src (sources, at most 4), kmax (packets per batch), max_samples (chunk
    bound, < 2048), default_samples, ctx_period (fast clocks between periodic contexts), idle_clocks (sync clocks a
    part-filled batch waits for more entries), utc, sc12, framing (a Framing; default: bare packets)."""

    def __init__(self, data_depth=16384, meta_depth=64, n_src=2, kmax=16, max_samples=358, default_samples=None,
                 ctx_period=120_000_000, idle_clocks=4000, utc=False, sc12=False, framing=None):
        default_samples = max_samples if default_samples is None else default_samples
        assert 1 <= default_samples <= max_samples < 1 << CB
        assert 1 <= n_src <= 4
        self.sc12 = sc12
        self.framing = Framing() if framing is None else framing
        self.data_depth, self.meta_depth, self.n_src, self.kmax = data_depth, meta_depth, n_src, kmax
        self.max_samples, self.default_samples, self.ctx_period = max_samples, default_samples, ctx_period
        self.framing.check(self)
        self.idle_clocks = idle_clocks
        self.utc = utc
        # fast domain
        self.src_i = [Signal(signed(16), name=f"src{k}_i") for k in range(n_src)]
        self.src_q = [Signal(signed(16), name=f"src{k}_q") for k in range(n_src)]
        self.src_stb = [Signal(name=f"src{k}_stb") for k in range(n_src)]
        self.time = Signal(64)
        self.enable = Signal(); self.cont = Signal(); self.src = Signal(2); self.fmt = Signal(2)
        self.chunk = Signal(13); self.nburst = Signal(32)
        self.tag = Signal(4); self.brk = Signal()
        self.utc_sec = Signal(32); self.utc_ticks = Signal(32); self.utc_ok = Signal()
        self.gap_stb = Signal(); self.space = Signal(16); self.fmt_refused = Signal()
        # sync domain
        self.o_data = Signal(32); self.o_last = Signal(); self.o_valid = Signal(); self.o_ready = Signal()
        self.may_start = Signal(init=1)
        self.framing.ports(self)
        self.peer_valid = Signal()
        self.ctx_req = Signal(); self.peer_new = Signal()
        self.ctx_src = Signal(2); self.ctx_tag = Signal(4); self.ctx_rate = Signal(64); self.ctx_if = Signal(64)
        self.ctx_rf = Signal(64); self.ctx_gain = Signal(32)
        self.max_dgram = Signal(16)
        self.frames = Signal(32); self.contexts = Signal(32); self.batches = Signal(32); self.nopeer = Signal(32)
        self.gaps = Signal(32); self.refused = Signal(32); self.hwm = Signal(16)

    def elaborate(self, platform):
        m = Module()
        fr = self.framing
        cs = fr.checksum
        HDR_WORDS = (fr.overhead + V.HDR_BYTES) // 4      # words of a packet before its payload / context fields
        DD, MD = self.data_depth, self.meta_depth
        m.submodules.dfifo = dfifo = AsyncFIFO(width=32, depth=DD, w_domain="fast", r_domain="sync")
        UB = 1 if self.utc else 0                  # utc: + the entry's TSI-is-UTC bit, above the sum
        MW = 1 + 1 + 64 + CB + 2 + 4 + SB + UB     # kind, chg, ts, n, src, tag, sum[, utc]
        if self.sc12:
            MW += 1                                 # [MW-1]: the entry's format is sc12 (above the utc bit)
        # the writer's timestamp: the sample counter, or (utc_ok) Cat(ticks, seconds) with the UTC bit set
        if self.utc:
            w_ts = Signal(64); w_u = Signal()
            m.d.comb += [w_ts.eq(Mux(self.utc_ok, Cat(self.utc_ticks, self.utc_sec), self.time)), w_u.eq(self.utc_ok)]
        else:
            w_ts = self.time; w_u = None
        m.submodules.meta = meta = AsyncFIFO(width=MW, depth=MD, w_domain="fast", r_domain="sync")

        # ============================================================ writer (fast)
        # si / sq: the selected source's rails as plain 16-bit patterns, on purpose not signed. The writer only
        # sums them as unsigned half words and slices them, and a signed wire is a hazard in generated Verilog:
        # Yosys' write_verilog prints an unsigned cell bare, so with two whole signed wires as operands the sum
        # reads `si + sq`, which Verilog evaluates as signed (sign-extended to 17 bits): the payload sum of a
        # chunk is then off by one for each sample whose rails differ in sign. The simulator runs the RTLIL
        # meaning and does not show it (tests: test_no_unsigned_operator_on_whole_signed_wires).
        stb = Signal(); si = Signal(16); sq = Signal(16)
        with m.Switch(self.src):
            for k in range(self.n_src):
                with m.Case(k):
                    m.d.comb += [stb.eq(self.src_stb[k]), si.eq(self.src_i[k]), sq.eq(self.src_q[k])]
        en_d = Signal(); running = Signal(); left = Signal(32)
        m.d.fast += en_d.eq(self.enable)
        start = self.enable & ~en_d
        with m.If(~self.enable):
            m.d.fast += running.eq(0)
        with m.Elif(start):
            m.d.fast += [running.eq(1), left.eq(self.nburst)]
        fmt_ok = self.fmt == FMT_SC16
        if self.sc12:
            f12_now = Signal()                      # the configured format is sc12
            m.d.comb += f12_now.eq(self.fmt == FMT_SC12)
            fmt_ok = fmt_ok | f12_now
        active = Signal()
        m.d.comb += [active.eq(running & (self.cont | (left != 0)) & fmt_ok),
                     self.fmt_refused.eq(running & ~fmt_ok)]

        want = Signal(CB); cap = Signal(16); md_f = Signal(16)
        m.submodules.md_sync = FFSynchronizer(self.max_dgram, md_f, o_domain="fast", stages=2)
        m.d.comb += want.eq(Mux((self.chunk == 0) | (self.chunk > self.max_samples), self.default_samples,
                                self.chunk))
        # a register (quasi-static input): ((max_dgram - HDR_BYTES) >> 2), floored at 1 sample; 0 = no cap
        m.d.fast += cap.eq(Mux(md_f == 0, 0, Mux(md_f < V.HDR_BYTES + 4, 1, (md_f - V.HDR_BYTES) >> 2)))
        # The effective chunk and the room threshold DD - effc are registers too: both follow only quasi-static inputs
        # (chunk, which the caller synchronises, and the cap above), so one fast clock of latency is invisible, and it
        # takes the configuration decode (want, the cap compare) off the room -> keep -> metadata-write path. The
        # reset values are the ones chunk = 0, cap = 0 give. room's test is the same: w_level + effc <= DD <=>
        # w_level <= DD - effc (a data FIFO shallower than 2**CB words gets a signed threshold, so a chunk longer than
        # the FIFO still never fits).
        effc_nxt = Signal(CB)
        if self.sc12:       # sc12: whole 4-sample groups (at least one)
            effc_raw = Signal(CB)
            m.d.comb += [effc_raw.eq(Mux((cap != 0) & (cap < want), cap, want)),
                         effc_nxt.eq(Mux(f12_now, Mux(effc_raw[2:] == 0, 4, Cat(C(0, 2), effc_raw[2:])), effc_raw))]
        else:
            m.d.comb += effc_nxt.eq(Mux((cap != 0) & (cap < want), cap, want))
        effc = Signal(CB, init=self.default_samples)
        room_thr = Signal(range(DD + 1) if DD >= (1 << CB) else signed(max(DD.bit_length(), CB) + 2),
                          init=DD - self.default_samples)
        m.d.fast += [effc.eq(effc_nxt), room_thr.eq(DD - effc_nxt)]
        n = Signal(CB); keep = Signal(); ts = Signal(64); acc = Signal(SB); ts_u = Signal()
        c_src = Signal(2); c_tag = Signal(4)
        retune = Signal()
        room = Signal()
        m.d.comb += room.eq((dfifo.w_level <= room_thr) & (meta.w_level < MD - 1))
        last_s = Signal()
        m.d.comb += last_s.eq((n + 1 >= effc) | (~self.cont & (left == 1)))   # >=: a smaller cap mid-chunk closes it

        d_push = Signal(); d_n = Signal(CB); d_sum = Signal(SB); d_ts = Signal(64); d_src = Signal(2); d_tag = Signal(4)
        c_push = Signal(); c_chg = Signal()
        d_u = Signal()
        ud, uc = ([d_u], [w_u]) if self.utc else ([], [])    # the utc bit of a data / context entry
        if self.sc12:
            d_f12 = Signal(); c_f12 = Signal(); lastc = Signal(17); drop12 = Signal()
            m.d.comb += meta.w_data.eq(Mux(d_push, Cat(C(0, 1), C(0, 1), d_ts, d_n, d_src, d_tag, d_sum,
                                                       *ud, d_f12),
                                           Cat(C(1, 1), c_chg, w_ts, C(0, CB), self.src, self.tag, C(0, SB),
                                               *uc, f12_now)))
            # the sample's share of the packed payload's 16-bit sum: a 24-bit item I[11:0] Q[11:0] at an even position
            # in the item stream fills one half word and the top byte of the next, at an odd position the low byte of
            # one and the next whole half word (codec.sc12_pack)
            i12 = si[4:16]; q12 = sq[4:16]
            c_even = Signal(17); c_odd = Signal(17); c12 = Signal(17)
            m.d.comb += [c_even.eq(Cat(q12[8:12], i12) + Cat(C(0, 8), q12[0:8])),
                         c_odd.eq(i12[4:12] + Cat(q12, i12[0:4])),
                         c12.eq(Mux(n[0], c_odd, c_even))]
        else:
            m.d.comb += meta.w_data.eq(Mux(d_push, Cat(C(0, 1), C(0, 1), d_ts, d_n, d_src, d_tag, d_sum,
                                                       *ud),
                                           Cat(C(1, 1), c_chg, w_ts, C(0, CB), self.src, self.tag, C(0, SB),
                                               *uc)))
        m.d.comb += meta.w_en.eq(d_push | c_push)
        m.d.comb += [dfifo.w_data.eq(Cat(si, sq))]
        drop_s = Signal()
        with m.If(stb & active):
            keep_now = Mux(n == 0, room, keep)
            ts_now = Mux(n == 0, w_ts, ts)
            u_now = Mux(n == 0, w_u, ts_u) if self.utc else C(0, 1)
            with m.If(n == 0):
                m.d.fast += [keep.eq(room), ts.eq(w_ts), c_src.eq(self.src), c_tag.eq(self.tag),
                             retune.eq(0)]
                if self.utc:
                    m.d.fast += ts_u.eq(w_u)
            m.d.comb += [dfifo.w_en.eq(keep_now), drop_s.eq(~keep_now)]
            s_new = Signal(SB)
            if self.sc12:
                f12_c = Mux(n == 0, f12_now, c_f12)          # the chunk's format
                with m.If(n == 0):
                    m.d.fast += c_f12.eq(f12_now)
                m.d.fast += lastc.eq(c12)
                # sc16: the big-endian components are summed as they are (the network byte view)
                m.d.comb += s_new.eq(Mux(n == 0, 0, acc) + Mux(f12_c, c12, si + sq))
            else:
                # the big-endian components are summed as they are (the network byte view)
                m.d.comb += s_new.eq(Mux(n == 0, 0, acc) + si + sq)
            m.d.fast += [acc.eq(s_new), n.eq(n + 1)]
            with m.If(~self.cont):
                m.d.fast += left.eq(left - 1)
            with m.If(last_s):
                m.d.fast += n.eq(0)
                m.d.comb += [d_push.eq(keep_now), d_n.eq(n + 1), d_sum.eq(s_new), d_ts.eq(ts_now),
                             d_src.eq(Mux(n == 0, self.src, c_src)), d_tag.eq(Mux(n == 0, self.tag, c_tag))]
                if self.utc:
                    m.d.comb += d_u.eq(u_now)
                if self.sc12:   # n + 1 = 3 mod 4: this sample is dropped from the packet (sum without it)
                    with m.If(f12_c & (n[0:2] == 2)):
                        m.d.comb += [d_sum.eq(Mux(n == 0, 0, acc)), drop12.eq(keep_now)]
                    m.d.comb += d_f12.eq(f12_c)
        close_c = (~active | retune | (c_f12 != f12_now)) if self.sc12 else (~active | retune)
        with m.Elif(close_c & (n != 0)):
            # stopped mid-chunk (end of burst), the source retuned or (sc12) the format changed: close it
            m.d.fast += n.eq(0)
            m.d.comb += [d_push.eq(keep), d_n.eq(n), d_sum.eq(acc), d_ts.eq(ts), d_src.eq(c_src), d_tag.eq(c_tag)]
            if self.utc:
                m.d.comb += d_u.eq(ts_u)
            if self.sc12:       # n = 3 mod 4: the last sample is dropped from the packet
                with m.If(c_f12 & (n[0:2] == 3)):
                    m.d.comb += [d_sum.eq(acc - lastc), drop12.eq(keep)]
                m.d.comb += d_f12.eq(c_f12)
        with m.If(self.brk):
            m.d.fast += retune.eq(1)

        # context requests: start, brk, src change, host request (toggle from sync), period
        req_t = Signal(); req_s = Signal(); req_d = Signal()
        with m.If(self.ctx_req):
            m.d.sync += req_t.eq(~req_t)
        m.submodules.req_sync = FFSynchronizer(req_t, req_s, o_domain="fast", stages=2)
        m.d.fast += req_d.eq(req_s)
        pend = Signal(); chg = Signal(); last_src = Signal(2)
        timer = Signal(range(self.ctx_period + 1))
        trig_chg = Signal()
        if self.sc12:       # a format change requests a context (its payload format word changes)
            last_f12 = Signal()
            m.d.fast += last_f12.eq(f12_now)
            m.d.comb += trig_chg.eq(start | self.brk | (req_s != req_d) | (self.src != last_src) | (f12_now != last_f12))
        else:
            m.d.comb += trig_chg.eq(start | self.brk | (req_s != req_d) | (self.src != last_src))
        m.d.comb += [c_push.eq(pend & active & (n == 0) & ~d_push & meta.w_rdy), c_chg.eq(chg)]
        with m.If(~running):
            m.d.fast += [pend.eq(0), chg.eq(0), timer.eq(0), last_src.eq(self.src)]
        with m.Else():
            m.d.fast += last_src.eq(self.src)
            with m.If(c_push):
                m.d.fast += [pend.eq(0), chg.eq(0)]
            with m.If(trig_chg):
                m.d.fast += [pend.eq(1), chg.eq(1), timer.eq(0)]
            with m.Elif(timer == self.ctx_period - 1):
                m.d.fast += [pend.eq(1), timer.eq(0)]
            with m.Else():
                m.d.fast += timer.eq(timer + 1)
        with m.If(start):                                # enable's rising edge: a context first, change indicator 1
            m.d.fast += [pend.eq(1), chg.eq(1), timer.eq(0)]

        gap_now = (n == 0) & stb & active & ~room
        g, _ = cross_count(m, "iqgaps", gap_now, src="fast")
        r, _ = cross_count(m, "iqrefused", (drop_s | drop12) if self.sc12 else drop_s, src="fast")
        m.d.comb += [self.gaps.eq(g), self.refused.eq(r), self.gap_stb.eq(gap_now), self.space.eq(DD - dfifo.w_level)]
        with m.If(dfifo.r_level > self.hwm):
            m.d.sync += self.hwm.eq(dfifo.r_level)

        # ============================================================ reader (sync)
        e_kind = meta.r_data[0]; e_n = meta.r_data[66:66 + CB]
        e_pay = Signal(14)                               # VRT packet bytes of the peeked entry

        def pwords(n_, f12):
            """VRT payload words of a data entry of n_ FIFO samples (sc12: n_ = 3 mod 4 carries n_ - 1 items)."""
            if not self.sc12:
                return n_
            items = Mux(n_[0:2] == 3, n_ - 1, n_)
            return Mux(f12, ((items << 1) + items + 3) >> 2, n_)

        def items_of(n_, f12):
            return Mux(f12 & (n_[0:2] == 3), n_ - 1, n_)
        if self.sc12:
            e_f12 = meta.r_data[MW - 1]
            m.d.comb += e_pay.eq(Mux(e_kind, V.CTX_PAYLOAD_BYTES, V.HDR_BYTES + (pwords(e_n, e_f12) << 2)))
        else:
            m.d.comb += e_pay.eq(Mux(e_kind, V.CTX_PAYLOAD_BYTES, V.HDR_BYTES + (e_n << 2)))

        KMAX = self.kmax
        IW = 1 + 1 + 64 + CB + 2 + 4 + 64 + 64 + 64 + 32 + 4 + UB  # kind, chg, ts, n, src, tag, rate, ifo, rf, gain,
                                                             # count[, utc]
        if self.sc12:
            IW += 1                                          # [IW-1] sc12 (above the utc bit)
        m.submodules.info = info = Memory(shape=IW, depth=KMAX, init=[])
        if cs:
            m.submodules.csm = csm = Memory(shape=16, depth=KMAX, init=[])
        iw = info.write_port()
        if cs:
            cw = csm.write_port()
        ir = info.read_port(domain="comb")
        if cs:
            cr = csm.read_port(domain="comb")

        k = Signal(range(KMAX + 1)); tot = Signal(16)    # entries gathered, their slot bytes
        # VRT packet counts, one per (packet type, stream ID): pcnt[kind * n_src + src] = the next packet's count
        NS = self.n_src
        pcnt = Array(Signal(4, name=f"pcnt_{'ctx' if kd else 'data'}{sv}") for kd in (0, 1) for sv in range(NS))

        def take_count(kind, src):
            """The count of the stream (kind, src) for the packet being gathered now (sync: a_cnt), and the stream's
            counter advanced. src values beyond n_src - 1 never occur (the writer refuses them)."""
            idx = Signal(range(2 * NS), name="pcnt_idx")
            m.d.comb += idx.eq(Mux(kind, NS, 0) + src[:max(1, (NS - 1).bit_length())])
            stm = [a_cnt.eq(pcnt[idx])]
            with m.Switch(idx):
                for i in range(2 * NS):
                    with m.Case(i):
                        m.d.sync += pcnt[i].eq(pcnt[i] + 1)
            return stm
        fr.elab(m, self)                                 # the framing's own state (e.g. the consumer latched per batch)

        # gather pipeline: A (popped entry) -> B (lookups, partial sums) -> C (total) -> D (fold) -> write csum
        a_v = Signal(); a_kind = Signal(); a_chg = Signal(); a_ts = Signal(64); a_n = Signal(CB); a_src = Signal(2)
        a_tag = Signal(4); a_sum = Signal(SB); a_j = Signal(range(KMAX)); a_cnt = Signal(4); a_u = Signal()
        a_f12 = Signal() if self.sc12 else None
        if cs:
            b_v = Signal(); b_j = Signal(range(KMAX)); s1 = Signal(20); s2 = Signal(20); s3 = Signal(SB + 2)
            c_v = Signal(); c_j = Signal(range(KMAX)); ctot = Signal(32)
            d_v = Signal(); d_j = Signal(range(KMAX)); dfa = Signal(17)
        m.d.comb += [self.ctx_src.eq(a_src), self.ctx_tag.eq(a_tag)]

        def vrt_hdr(kind, count, n_, u=None):
            size = Mux(kind, C(V.CTX_VRT_WORDS, 16), V.VRT_HDR_WORDS + n_)
            ptype = Mux(kind, C(V.PT_CONTEXT, 4), C(V.PT_DATA_SID, 4))
            tsi = C(V.TSI_OTHER, 2) if u is None else Mux(u, C(V.TSI_UTC, 2), C(V.TSI_OTHER, 2))
            return Cat(size, count[:4], C(V.TSF_SAMPLES, 2), tsi, C(0, 4), ptype)

        LO = fr.len_offset
        a_U = Signal(16)                                 # the packet's byte length + the framing's len_offset
        a_hdr = Signal(32)
        if self.sc12:
            a_w = Signal(CB)
            m.d.comb += [a_w.eq(pwords(a_n, a_f12)),
                         a_U.eq(LO + Mux(a_kind, V.CTX_PAYLOAD_BYTES, V.HDR_BYTES + (a_w << 2))),
                         a_hdr.eq(vrt_hdr(a_kind, a_cnt, a_w, a_u if self.utc else None))]
        else:
            m.d.comb += a_U.eq(LO + Mux(a_kind, V.CTX_PAYLOAD_BYTES, V.HDR_BYTES + (a_n << 2)))
            m.d.comb += a_hdr.eq(vrt_hdr(a_kind, a_cnt, a_n, a_u if self.utc else None))
        w1, w2 = V.payload_format()
        cif_ch = (V.CIF0 | V.CIF_CHANGE) >> 16
        cif_lo = V.CIF0 & 0xFFFF
        fmt_sum = (w1 >> 16) + (w1 & 0xFFFF) + (w2 >> 16) + (w2 & 0xFFFF) + cif_lo + (V.CIF0 >> 16)
        if self.sc12:
            w1_12, w2_12 = V.payload_format(sc12=True)
            fmt_sum12 = (w1_12 >> 16) + (w1_12 & 0xFFFF) + (w2_12 >> 16) + (w2_12 & 0xFFFF) + cif_lo + (V.CIF0 >> 16)
            fmt_sum = Mux(a_f12, fmt_sum12, fmt_sum)
        a_chg_e = Signal()                               # change indicator: requested, or the RF still unknown (0)
        m.d.comb += a_chg_e.eq(a_chg | (self.ctx_rf == 0))
        if cs:
            m.d.sync += [b_v.eq(a_v), b_j.eq(a_j),
                         s1.eq(fr.sum_packet(a_U) + a_hdr[0:16] + a_hdr[16:32] + a_src),
                         s2.eq(sum(_halves(a_ts, 64))),
                         s3.eq(Mux(a_kind, sum(_halves(self.ctx_rate, 64)) + sum(_halves(self.ctx_if, 64))
                                   + sum(_halves(self.ctx_rf, 64)) + sum(_halves(self.ctx_gain, 32)) + fmt_sum
                                   + Mux(a_chg_e, cif_ch - (V.CIF0 >> 16), 0), a_sum))]
        m.d.comb += [iw.addr.eq(a_j), iw.en.eq(a_v),
                     iw.data.eq(Cat(a_kind, a_chg_e, a_ts, a_n, a_src, a_tag, self.ctx_rate, self.ctx_if,
                                    self.ctx_rf, self.ctx_gain, a_cnt, *([a_u] if self.utc else []),
                                    *([a_f12] if self.sc12 else [])))]
        if cs:
            tot_e = s1 + s2 + s3
            for t in fr.sum_const():
                tot_e = tot_e + t
            m.d.sync += [c_v.eq(b_v), c_j.eq(b_j), ctot.eq(tot_e)]
            m.d.sync += [d_v.eq(c_v), d_j.eq(c_j), dfa.eq(ctot[0:16] + ctot[16:32])]
            dfb = Signal(16); dcs = Signal(16)
            m.d.comb += [dfb.eq(dfa[0:16] + dfa[16]), dcs.eq(~dfb)]
            m.d.comb += [cw.addr.eq(d_j), cw.en.eq(d_v), cw.data.eq(Mux(dcs == 0, 0xFFFF, dcs))]

        # batch layout
        tail = Signal()
        j = Signal(range(KMAX + 1)); widx = Signal(5); kk = Signal(CB)
        nd = Signal(16); nc = Signal(16)                 # data / context packets in this batch
        m.d.comb += [ir.addr.eq(j[:len(ir.addr)])] + ([cr.addr.eq(j[:len(cr.addr)])] if cs else [])
        r_kind = ir.data[0]; r_chg = ir.data[1]; r_ts = ir.data[2:66]; r_n = ir.data[66:66 + CB]
        r_src = ir.data[66 + CB:68 + CB]; r_rate = ir.data[72 + CB:136 + CB]; r_if = ir.data[136 + CB:200 + CB]
        r_rf = ir.data[200 + CB:264 + CB]; r_gain = ir.data[264 + CB:296 + CB]
        r_cnt = ir.data[296 + CB:300 + CB]
        r_u = ir.data[300 + CB] if self.utc else None
        r_U = Signal(16); r_slot = Signal(16); r_hdr = Signal(32)
        if self.sc12:
            r_f12 = ir.data[IW - 1]
            r_w = Signal(CB); r_items = Signal(CB)
            m.d.comb += [r_w.eq(pwords(r_n, r_f12)), r_items.eq(items_of(r_n, r_f12)),
                         r_U.eq(LO + Mux(r_kind, V.CTX_PAYLOAD_BYTES, V.HDR_BYTES + (r_w << 2))),
                         r_slot.eq(r_U + (fr.overhead - LO)),
                         r_hdr.eq(vrt_hdr(r_kind, r_cnt, r_w, r_u))]
        else:
            m.d.comb += [r_U.eq(LO + Mux(r_kind, V.CTX_PAYLOAD_BYTES, V.HDR_BYTES + (r_n << 2))),
                         r_slot.eq(r_U + (fr.overhead - LO)),
                         r_hdr.eq(vrt_hdr(r_kind, r_cnt, r_n, r_u))]

        be = be_bytes
        b = list(fr.prefix(r_U, cr.data if cs else None))
        assert len(b) == fr.overhead, (len(b), fr.overhead)
        if self.utc:        # UTC: word 2 = seconds (ts[63:32]), words 3-4 = 0, ticks (ts[31:0]); the checksum's halves
            r_int = Signal(32); r_frh = Signal(32)          # are the same four 16-bit values either way
            m.d.comb += [r_int.eq(Mux(r_u, r_ts[32:64], 0)), r_frh.eq(Mux(r_u, 0, r_ts[32:64]))]
            b += be(r_hdr, 4) + be(Cat(r_src, C(0, 30)), 4) + be(r_int, 4) + be(r_frh, 4) + be(r_ts[0:32], 4)
        else:
            b += be(r_hdr, 4) + be(Cat(r_src, C(0, 30)), 4) + [0, 0, 0, 0] + be(r_ts[32:64], 4) + be(r_ts[0:32], 4)
        cif = Signal(32)
        m.d.comb += cif.eq(Mux(r_chg, V.CIF0 | V.CIF_CHANGE, V.CIF0))
        b += be(cif, 4) + be(r_rf, 8) + be(r_if, 8) + be(r_gain, 4) + be(r_rate, 8)
        if self.sc12:
            b += be(Mux(r_f12, C(w1_12, 32), C(w1, 32)), 4) + be(Mux(r_f12, C(w2_12, 32), C(w2, 32)), 4)
        else:
            b += list(w1.to_bytes(4, "big")) + list(w2.to_bytes(4, "big"))
        assert len(b) == 4 * (HDR_WORDS + CTX_WORDS)
        hw = [Cat(*[C(x, 8) if isinstance(x, int) else x for x in b[i:i + 4]]) for i in range(0, len(b), 4)]

        dw = dfifo.r_data
        pay = Cat(dw[8:16], dw[0:8], dw[24:32], dw[16:24])         # big-endian components on the wire

        m.d.comb += [meta.r_en.eq(0), dfifo.r_en.eq(0)]
        if self.sc12:
            pk = Signal(56); pkn = Signal(6)                 # the sc12 packer (DATA)
        pipe = Signal(3)
        # when to start a batch: the waiting entries fill one (estimated from the first entry's size: one more would
        # not fit, or kmax / the metadata FIFO / half the data FIFO is reached), or the first waiting entry is a
        # context packet, or no entry has arrived for idle_clocks (low rates, end of a burst, a stopped stream)
        lvl = meta.r_level; lvl_d = Signal.like(lvl)
        wait = Signal(range(self.idle_clocks + 1))
        m.d.sync += lvl_d.eq(lvl)
        with m.If(~meta.r_rdy | (lvl != lvl_d)):
            m.d.sync += wait.eq(0)
        with m.Elif(wait != self.idle_clocks):
            m.d.sync += wait.eq(wait + 1)
        est = Signal(32); full = Signal()
        m.d.sync += est.eq(fr.fixed + fr.tail_bytes + (lvl + 1) * (e_pay + fr.overhead + fr.entry_bytes))
        m.d.sync += full.eq((lvl >= KMAX) | (lvl >= MD - 2) | (est > fr.max_bytes) | (dfifo.r_level >= DD // 2))
        ctx_first = Signal()                             # a takeover since the last batch started: lead with a context
        clr_first = Signal()
        with m.If(self.peer_new):
            m.d.sync += ctx_first.eq(1)
        with m.Elif(clr_first):
            m.d.sync += ctx_first.eq(0)

        def at_end(x):
            """o_last for a packet's last word x: only at the batch's end (batch_last) or at every packet's."""
            return x & (j == k - 1) & ~tail if fr.batch_last else x
        with m.FSM():
            with m.State("IDLE"):
                m.d.sync += a_v.eq(0)
                with m.If(meta.r_rdy & ~self.peer_valid):
                    m.d.comb += meta.r_en.eq(1)
                    m.d.sync += [kk.eq(Mux(e_kind, 0, e_n)), self.nopeer.eq(self.nopeer + 1)]
                    m.next = "DISCARD"
                with m.Elif(meta.r_rdy & self.may_start & (full | e_kind | (wait == self.idle_clocks))):
                    m.d.sync += [k.eq(0), tot.eq(0)] + list(fr.latch())
                    m.d.comb += clr_first.eq(1)
                    with m.If(ctx_first & ~e_kind):      # takeover: a context of our own ahead of the head entry
                        md = meta.r_data                 # peeked, not popped: the data entry follows in GATHER
                        if self.utc:
                            m.d.sync += a_u.eq(md[72 + CB + SB])   # the utc bit sits above the sum (sc12 above it)
                        m.d.sync += [a_v.eq(1), a_kind.eq(1), a_chg.eq(1), a_ts.eq(md[2:66]), a_n.eq(0),
                                     a_src.eq(md[66 + CB:68 + CB]), a_tag.eq(md[68 + CB:72 + CB]), a_sum.eq(0),
                                     a_j.eq(0), k.eq(1),
                                     tot.eq(V.CTX_PAYLOAD_BYTES + fr.overhead)]
                        m.d.sync += take_count(C(1, 1), md[66 + CB:68 + CB])
                        if self.sc12:
                            m.d.sync += a_f12.eq(md[MW - 1])
                    m.next = "GATHER"
            with m.State("DISCARD"):
                with m.If(kk == 0):
                    m.next = "IDLE"
                with m.Elif(dfifo.r_rdy):
                    m.d.comb += dfifo.r_en.eq(1)
                    m.d.sync += kk.eq(kk - 1)
            with m.State("GATHER"):
                slot = e_pay + fr.overhead
                fit = (fr.fixed + fr.entry_bytes * (k + 1) + tot + slot + fr.tail_bytes) <= fr.max_bytes
                take = meta.r_rdy & (k < KMAX) & fit & self.peer_valid
                m.d.sync += a_v.eq(take)
                with m.If(take):
                    md = meta.r_data
                    m.d.comb += meta.r_en.eq(1)
                    if self.utc:
                        m.d.sync += a_u.eq(md[72 + CB + SB])   # the utc bit sits above the sum (sc12 above it)
                    m.d.sync += [a_kind.eq(md[0]), a_chg.eq(md[1]), a_ts.eq(md[2:66]), a_n.eq(md[66:66 + CB]),
                                 a_src.eq(md[66 + CB:68 + CB]), a_tag.eq(md[68 + CB:72 + CB]),
                                 a_sum.eq(md[72 + CB:72 + CB + SB]), a_j.eq(k),
                                 k.eq(k + 1), tot.eq(tot + slot)]
                    m.d.sync += take_count(md[0], md[66 + CB:68 + CB])
                    if self.sc12:
                        m.d.sync += a_f12.eq(md[MW - 1])
                with m.Else():
                    m.d.sync += pipe.eq(0)
                    m.next = "FLUSH"
            with m.State("FLUSH"):                       # drain the checksum pipeline, then the layout
                m.d.sync += [a_v.eq(0), pipe.eq(pipe + 1)]
                m.d.sync += list(fr.flush(m, k, tot, tail)) + [j.eq(0), widx.eq(0), nd.eq(0), nc.eq(0)]
                with m.If(pipe == 4):
                    m.next = fr.first_state
            fr.container_states(m, _Reader(self, widx=widx, j=j, k=k, r_slot=r_slot))
            with m.State("HDR"):
                with m.Switch(widx):
                    for i, w in enumerate(hw):
                        with m.Case(i):
                            m.d.comb += self.o_data.eq(w)
                last_hdr = Mux(r_kind, HDR_WORDS + CTX_WORDS - 1, HDR_WORDS - 1)
                done = (widx == last_hdr) & (r_kind | (r_n == 0))
                m.d.comb += [self.o_valid.eq(1), self.o_last.eq(at_end(done))]
                with m.If(self.o_ready):
                    m.d.sync += widx.eq(widx + 1)
                    with m.If(widx == last_hdr):
                        m.d.sync += [kk.eq(0), widx.eq(0)]
                        if self.sc12:
                            m.d.sync += [pk.eq(0), pkn.eq(0)]
                        with m.If(r_kind):
                            m.d.sync += nc.eq(nc + 1)
                        with m.Else():
                            m.d.sync += nd.eq(nd + 1)
                        with m.If(done):
                            m.d.sync += j.eq(j + 1)
                            with m.If(j == k - 1):
                                m.next = "TAILQ"
                        with m.Else():
                            m.next = "DATA"
            with m.State("DATA"):
                def data_sc16():
                    lastw = kk == r_n - 1
                    m.d.comb += [self.o_data.eq(pay), self.o_valid.eq(dfifo.r_rdy), dfifo.r_en.eq(self.o_ready),
                                 self.o_last.eq(at_end(lastw))]
                    with m.If(dfifo.r_rdy & self.o_ready):
                        m.d.sync += kk.eq(kk + 1)
                        with m.If(lastw):
                            m.d.sync += [j.eq(j + 1), widx.eq(0)]
                            with m.If(j == k - 1):
                                m.next = "TAILQ"
                            with m.Else():
                                m.next = "HDR"
                if not self.sc12:
                    data_sc16()
                else:
                    with m.If(~r_f12):
                        data_sc16()
                    with m.Else():
                        # packer: pk holds pkn valid bits from its top (bit 55 down); kk counts FIFO samples read,
                        # the first r_items of them go in, a dropped last sample (n = 3 mod 4) is read and discarded
                        all_in = kk >= r_items
                        emit = Signal(); fire = Signal(); pkn_e = Signal(6); pop = Signal(); ins = Signal()
                        m.d.comb += [emit.eq((pkn >= 32) | (all_in & (pkn != 0))),
                                     fire.eq(emit & self.o_ready),
                                     pkn_e.eq(Mux(fire, Mux(pkn >= 32, pkn - 32, 0), pkn)),
                                     pop.eq(dfifo.r_rdy & (kk != r_n) & (pkn_e <= 32)),
                                     ins.eq(pop & ~all_in),
                                     self.o_data.eq(Cat(pk[48:56], pk[40:48], pk[32:40], pk[24:32])),   # MSB first on the wire
                                     self.o_valid.eq(emit), dfifo.r_en.eq(pop),
                                     self.o_last.eq(at_end(emit & all_in & (pkn <= 32)))]
                        s24 = Cat(dw[20:32], dw[4:16])                   # I[11:0] Q[11:0], I on top
                        kept = Mux(fire, Cat(C(0, 32), pk[0:24]), pk)
                        m.d.sync += [pk.eq(kept | Mux(ins, (Cat(C(0, 32), s24) >> pkn_e)[0:56], 0)),
                                     pkn.eq(pkn_e + Mux(ins, 24, 0)), kk.eq(kk + pop)]
                        with m.If((kk == r_n) & (pkn == 0)):
                            m.d.sync += [j.eq(j + 1), widx.eq(0)]
                            with m.If(j == k - 1):
                                m.next = "TAILQ"
                            with m.Else():
                                m.next = "HDR"
            with m.State("TAILQ"):                       # the tail word if any, then the batch is done
                with m.If(tail):
                    m.d.comb += [self.o_data.eq(0), self.o_valid.eq(1), self.o_last.eq(1)]
                with m.If(~tail | self.o_ready):
                    m.d.sync += [self.batches.eq(self.batches + 1),
                                 self.frames.eq(self.frames + nd), self.contexts.eq(self.contexts + nc)]
                    m.next = "IDLE"
        return m


class _Reader:
    """What container_states() may use: the stream (o_data / o_valid / o_ready), widx (word index), j (packet
    index), k (packets in the batch), r_slot (the indexed packet's slot bytes: overhead + its length)."""

    def __init__(self, stream, **kw):
        self.stream = stream
        self.__dict__.update(kw)
