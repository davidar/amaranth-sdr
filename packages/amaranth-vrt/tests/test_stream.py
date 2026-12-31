"""VrtStream in Amaranth simulation: every packet byte-exact against codec.pack_data / pack_context; samples and
timestamps continuous; FIFO overflow -> whole chunks lost, gap count and timestamp jump agree; context cadence (start,
brk, src change, request, period, takeover); no consumer -> discarded and counted; the runtime packet-size cap; sc12
and UTC options; the framing hooks (a small length-prefix container with a checksum)."""
import re

import numpy as np
import pytest
from amaranth import *
from amaranth.back import rtlil
from amaranth.sim import Simulator

from amaranth_vrt import codec as V
from amaranth_vrt.stream import VrtStream, Framing, be_bytes

FS = 60_000_000
RATE = {0: FS, 1: 10e6}
IFO = {0: 0, 1: -14e6}
RF, GAIN = V.hz_fixed(2400e6), V.gain_field(40)


def sample(k):
    """Sample number k (also its timestamp): I, Q as int16."""
    return ((k * 7) & 0xFFFF) - 0x10000 * (((k * 7) >> 15) & 1), ((-k * 3) & 0xFFFF) - 0x10000 * (((-k * 3) >> 15) & 1)


def words_to_bytes(ws):
    """The wire bytes of output words: o_data[7:0] first."""
    return b"".join(int(w).to_bytes(4, "little") for w in ws)


def run(n_fast, *, enable=(10, None), stb_every=2, chunk=0, cont=1, nburst=0, src=lambda c: 0, brk=(), req=(), new=(),
        ready=lambda c: True, peer=lambda c: True, fmt=0, tail_clocks=6000, rf=lambda c: RF, max_dgram=lambda c: 0,
        utc_label=None, fmt_fn=None, **kw):
    """utc_label: VrtStream(utc=True), sample k labelled utc_label(k) = (seconds, ticks, ok). Returns the output frames
    (bytes; one per o_last), the status counters and the samples sent by timestamp."""
    kw.setdefault("data_depth", 2048)
    if utc_label is not None: kw["utc"] = True
    kw.setdefault("ctx_period", 1_000_000)
    kw.setdefault("idle_clocks", 400)
    dut = VrtStream(n_src=2, **kw)
    m = Module()
    m.submodules.dut = dut
    m.domains.fast = ClockDomain("fast")
    m.domains.sync = ClockDomain("sync")
    m.d.comb += [dut.ctx_rate.eq(Mux(dut.ctx_src == 1, V.hz_fixed(RATE[1]), V.hz_fixed(RATE[0]))),
                 dut.ctx_if.eq(Mux(dut.ctx_src == 1, V.hz_fixed(IFO[1]), V.hz_fixed(IFO[0])))]
    s = Simulator(m)
    s.add_clock(1e-8, domain="sync")
    s.add_clock(1e-8 / 1.2, domain="fast")
    out, cur, st, sent = [], [], {}, {}
    fast_done = [False]

    async def fast(ctx):
        k = 0
        for c in range(n_fast):
            on = c >= enable[0] and (enable[1] is None or c < enable[1])
            ctx.set(dut.enable, on); ctx.set(dut.cont, cont); ctx.set(dut.nburst, nburst)
            ctx.set(dut.chunk, chunk); ctx.set(dut.fmt, fmt_fn(c) if fmt_fn else fmt); ctx.set(dut.src, src(c))
            ctx.set(dut.brk, c in brk)
            strobe = c % stb_every == 0
            for j in range(2):
                ctx.set(dut.src_stb[j], strobe)
            if strobe:
                i, q = sample(k)
                for j in range(2):
                    ctx.set(dut.src_i[j], i); ctx.set(dut.src_q[j], q)
                ctx.set(dut.time, k)
                if utc_label is not None:
                    us, ut, uo = utc_label(k)
                    ctx.set(dut.utc_sec, us); ctx.set(dut.utc_ticks, ut); ctx.set(dut.utc_ok, uo)
                sent[k] = (i, q)
                k += 1
            await ctx.tick("fast")
        ctx.set(dut.enable, 0)
        for j in range(2):
            ctx.set(dut.src_stb[j], 0)
        fast_done[0] = True

    async def bus(ctx):
        c = 0
        idle = 0
        while idle < tail_clocks:
            ctx.set(dut.peer_valid, peer(c)); ctx.set(dut.ctx_req, c in req); ctx.set(dut.peer_new, c in new)
            ctx.set(dut.ctx_rf, rf(c)); ctx.set(dut.ctx_gain, GAIN); ctx.set(dut.max_dgram, max_dgram(c))
            r = ready(c)
            ctx.set(dut.o_ready, r)
            if ctx.get(dut.o_valid) and r:
                cur.append(ctx.get(dut.o_data))
                if ctx.get(dut.o_last):
                    out.append(words_to_bytes(cur)); cur.clear()
            idle = idle + 1 if fast_done[0] and not ctx.get(dut.o_valid) else 0
            await ctx.tick("sync")
            c += 1
        for n in ("frames", "contexts", "batches", "gaps", "refused", "nopeer", "hwm"):
            st[n] = ctx.get(getattr(dut, n))
    s.add_testbench(fast)
    s.add_testbench(bus)
    s.run()
    assert not cur, "a frame was left open"
    return out, st, sent


def check(packets, sent, flat_of_utc=None):
    """Byte-exact rebuild of every bare packet; returns the parsed packets. flat_of_utc(sec, ticks): the sample number
    of a UTC timestamp."""
    res, fmt12 = [], {}
    for b in packets:
        sid = int.from_bytes(b[4:8], "big")
        p = V.parse(b, sc12=fmt12.get(sid, False))
        us = p["utc"][0] if p["utc"] is not None else None
        p["k0"] = k0 = flat_of_utc(*p["utc"]) if us is not None else p["ts"]
        if p["ptype"] == V.PT_DATA_SID:
            exp = np.array([sent[k0 + i] for i in range(len(p["iq"]))], dtype=np.int16).reshape(-1, 2)
            if fmt12.get(sid):
                exp = exp & ~0xF
            assert np.array_equal(p["iq"], exp), p["ts"]
            ref = V.pack_data(p["count"], sid, p["ts"], exp, utc_sec=us, sc12=fmt12.get(sid, False))
        else:
            fmt12[sid] = p["sc12"]
            ref = V.pack_context(p["count"], sid, p["ts"], RATE[sid], IFO[sid], p["change"],
                                 rf_hz=V.fixed_hz(p["rf_raw"]), gain=p["gain"], utc_sec=us, sc12=p["sc12"])
        assert b == ref
        res.append(p)
    streams = {}                     # the 4-bit count runs per packet stream (packet type, stream ID), from 0
    for p in res:
        key = (p["ptype"], p["sid"])
        assert p["count"] == streams.get(key, 0), (key, p["count"], streams.get(key, 0))
        streams[key] = (p["count"] + 1) & 15
    return res


def data(res):
    return [p for p in res if p["ptype"] == V.PT_DATA_SID]


def test_continuous_byte_exact():
    out, st, sent = run(9000, max_samples=300, default_samples=200)
    res = check(out, sent)
    d = data(res)
    assert res[0]["ptype"] == V.PT_CONTEXT and res[0]["change"] and res[0]["sample_rate_hz"] == FS
    assert all(len(p["iq"]) == 200 for p in d[:-1])
    assert all(b["ts"] == a["ts"] + len(a["iq"]) for a, b in zip(d, d[1:]))
    assert d[-1]["ts"] + len(d[-1]["iq"]) == len(sent)
    assert st["frames"] == len(d) and st["contexts"] == 1 and st["gaps"] == 0 and st["batches"] >= 1


def test_chunk_register_and_runtime_cap():
    """chunk 0 or beyond max_samples = the default; max_dgram caps a packet at (max_dgram - 20) / 4 samples."""
    for ch, n in ((0, 64), (500, 64), (37, 37)):
        out, st, sent = run(1500, chunk=ch, max_samples=128, default_samples=64)
        assert all(len(p["iq"]) == n for p in data(check(out, sent))[:-1])
    out, st, sent = run(3000, chunk=100, max_dgram=lambda c: 20 + 4 * 30)
    d = data(check(out, sent))
    assert all(len(p["iq"]) == 30 for p in d[:-1]) and all(len(b) <= 140 for b in out)


def test_payload_big_endian_no_reserved_bits():
    """VITA 49 has no byte-order field: components are big-endian; payload format word 1 [12] (reserved in 49.0,
    the data item fraction size in 49.2) stays 0."""
    out, st, sent = run(2000, chunk=50)
    res = check(out, sent)
    assert not res[0]["payload_format"][0] & (1 << 12)
    d = data(res)[0]
    raw = next(b for b in out if int.from_bytes(b[0:4], "big") >> 28 == V.PT_DATA_SID)
    assert raw[20:24] == np.array([sent[d["ts"]]], dtype=">i2").tobytes()


def test_overflow_drops_whole_chunks_gap_and_timestamp_jump():
    out, st, sent = run(9000, chunk=100, data_depth=256, ready=lambda c: c % 600 < 150)
    d = data(check(out, sent))
    t = V.LossTracker(FS)
    lost = 0
    for a, b in zip(d, d[1:]):
        assert len(a["iq"]) == 100
        lost += b["ts"] - a["ts"] - 100
    assert st["gaps"] > 0 and lost == st["refused"] == 100 * st["gaps"]
    for p in d: t.on(p)
    assert t.lost_samples == lost


def test_context_cadence_brk_src_request_period():
    out, st, sent = run(8000, chunk=64, brk=(2000,), src=lambda c: 1 if c >= 4000 else 0, req=(5000,),
                        ctx_period=1200)
    res = check(out, sent)
    ctx = [p for p in res if p["ptype"] == V.PT_CONTEXT]
    # start, brk, src change, request (each change 1) and at least one periodic repeat (change 0); a trigger that
    # falls while a context is still waiting for its chunk boundary merges into it
    assert len(ctx) >= 4 and ctx[0]["change"]
    assert any(not p["change"] for p in ctx), "no periodic context"
    assert any(p["sid"] == 1 and p["sample_rate_hz"] == 10e6 and p["if_offset_hz"] == -14e6 for p in ctx)
    assert st["contexts"] == len(ctx)


def test_packet_count_per_stream():
    """One 4-bit count per (packet type, stream ID): two sources and their contexts interleaved, each stream counts
    0, 1, 2, ... on its own (check() asserts it), so a per-stream checker sees no gap; LossTracker agrees."""
    out, st, sent = run(9000, chunk=48, src=lambda c: (c // 1500) & 1, ctx_period=900, req=(2500, 4100))
    res = check(out, sent)
    keys = {(p["ptype"], p["sid"]) for p in res}
    assert keys == {(V.PT_DATA_SID, 0), (V.PT_DATA_SID, 1), (V.PT_CONTEXT, 0), (V.PT_CONTEXT, 1)}
    assert max(p["count"] for p in res if p["ptype"] == V.PT_DATA_SID) == 15, "no data stream wrapped"
    t = V.LossTracker(FS)
    for p in res:
        t.on(p)
    assert t.count_gaps == 0


def test_rf_unknown_forces_change_indicator():
    out, st, sent = run(4000, chunk=64, ctx_period=1500, rf=lambda c: 0)
    ctx = [p for p in check(out, sent) if p["ptype"] == V.PT_CONTEXT]
    assert len(ctx) >= 2 and all(p["change"] and p["rf_hz"] == 0 for p in ctx)


def test_takeover_leads_with_a_context():
    out, st, sent = run(6000, chunk=64, new=(1500, 3000))
    res = check(out, sent)
    i = [n for n, p in enumerate(res) if p["ptype"] == V.PT_CONTEXT]
    assert len(i) >= 3 and i[0] == 0


def test_no_consumer_discards_and_counts():
    out, st, sent = run(3000, chunk=64, peer=lambda c: c >= 2000)
    res = check(out, sent)
    assert st["nopeer"] > 0 and data(res)[0]["ts"] > 0


def test_fmt_other_than_sc16_streams_nothing():
    out, st, sent = run(1500, fmt=1)
    assert out == [] and st["frames"] == 0


def test_burst_mode_closes_last_chunk():
    out, st, sent = run(2000, chunk=40, cont=0, nburst=100)
    d = data(check(out, sent))
    assert [len(p["iq"]) for p in d] == [40, 40, 20]


def test_sc12_byte_exact_rounded_and_burst_drop():
    out, st, sent = run(5000, fmt=1, sc12=True, chunk=103)
    res = check(out, sent)
    d = data(res)
    assert res[0]["sc12"] and all(len(p["iq"]) == 100 for p in d[:-1]) and d[0]["size"] == V.VRT_HDR_WORDS + 75
    out, st, sent = run(2000, fmt=1, sc12=True, chunk=4, cont=0, nburst=7, enable=(10, 200))
    assert [len(p["iq"]) for p in data(check(out, sent))] == [4, 2] and st["refused"] == 1


def test_utc_stamps():
    """Before the label is valid TSI 3 (sample counter), from then TSI 1 (seconds, ticks); every packet byte-exact."""
    per = 400
    u0 = 300

    def label(k):
        return (1000 + k // per, k % per, k >= u0)

    def flat(sec, ticks):
        return (sec - 1000) * per + ticks
    out, st, sent = run(5000, chunk=64, utc_label=label)
    res = check(out, sent, flat_of_utc=flat)
    d = data(res)
    assert d[0]["tsi"] == V.TSI_OTHER and d[-1]["tsi"] == V.TSI_UTC
    assert all(b["k0"] == a["k0"] + len(a["iq"]) for a, b in zip(d, d[1:]))


class LengthPrefix(Framing):
    """A test container: one header word (0xB0 marker, packet count), each packet behind a 4-byte prefix (its length,
    its one's complement checksum), o_last at the batch's end."""
    overhead = 4
    fixed = 4
    checksum = True
    batch_last = True
    first_state = "BH"

    def __init__(self):
        super().__init__(max_bytes=4096)

    def prefix(self, r_U, csum):
        return be_bytes(r_U, 2) + be_bytes(csum, 2)

    def container_states(self, m, r):
        s = r.stream
        with m.State("BH"):
            m.d.comb += [s.o_data.eq(Cat(C(0xB0, 8), C(0, 8), r.k[:8], C(0, 8))), s.o_valid.eq(1)]
            with m.If(s.o_ready):
                m.next = "HDR"


def _csum(b):
    s = sum(int.from_bytes(b[i:i + 2], "big") for i in range(0, len(b), 2))
    while s >> 16:
        s = (s & 0xFFFF) + (s >> 16)
    return (~s & 0xFFFF) or 0xFFFF


def test_framing_hooks_length_prefix_container():
    out, st, sent = run(6000, chunk=50, framing=LengthPrefix(), ready=lambda c: c % 400 < 200)
    pkts = []
    for f in out:
        assert f[0] == 0xB0
        k, p = f[2], 4
        for _ in range(k):
            n, cs = int.from_bytes(f[p:p + 2], "big"), int.from_bytes(f[p + 2:p + 4], "big")
            pkt = f[p + 4:p + 4 + n]
            assert cs == _csum(pkt), (cs, _csum(pkt))
            pkts.append(pkt); p += 4 + n
        assert p == len(f)
    assert max(f[2] for f in out) > 1, "nothing was batched"
    check(pkts, sent)
    assert st["batches"] == len(out)


def test_options_off_identical_and_combinations_differ():
    def il(**kw):
        d = VrtStream(n_src=2, **kw)
        ports = [v for _k, v in sorted(vars(d).items()) if isinstance(v, Signal)]
        return rtlil.convert(d, ports=ports, emit_src=False)
    texts = {(sc12, utc): il(sc12=sc12, utc=utc) for sc12 in (False, True) for utc in (False, True)}
    assert texts[False, False] == il()
    assert len(set(texts.values())) == 4


# ---- generated Verilog: no unsigned operator on whole signed wires ---------------------------------------------
_EXTENDING = {"$add", "$sub", "$mul", "$and", "$or", "$xor", "$xnor"}
_ALWAYS = {"$lt", "$le", "$gt", "$ge", "$div", "$mod", "$divfloor", "$modfloor"}


def unsigned_cells_on_signed_wires(il):
    """Cells of RTLIL text `il` that Verilog would evaluate differently from RTLIL once Yosys' write_verilog has
    printed them: an unsigned cell (A_SIGNED 0) prints its operands bare, and when every operand is a whole wire
    declared signed, Verilog takes the expression as signed: operands are sign-extended to the result width and
    comparisons are signed. Returns [(cell type, operand wires, src attribute)]."""
    hits = []
    for mod in il.split("\nmodule ")[1:]:
        signed = {m[1]: int(m[0]) for m in re.findall(r"^\s*wire width (\d+)(?: (?:input|output|inout) \d+)? +signed (\S+)$",
                                                      mod, re.M)}
        for src, ctype, body in re.findall(r'(?:attribute \\src "([^"]*)"\s+)?cell (\$\w+) \S+\n(.*?)\n\s*end\n', mod, re.S):
            par = {k: int(v) for k, v in re.findall(r"parameter \\(\w+) (\d+)$", body, re.M)}
            con = dict(re.findall(r"connect \\(\w+) (.+)$", body, re.M))
            if par.get("A_SIGNED", 1) or par.get("B_SIGNED", 0) or "A" not in con:
                continue

            def whole(port):        # the operand is one whole signed wire
                m = re.fullmatch(r"(\S+)(?: \[(\d+):0\])?", con.get(port, "").strip())
                return bool(m) and m[1] in signed and (m[2] is None or int(m[2]) == signed[m[1]] - 1)
            wa, wb, wy = par.get("A_WIDTH", 0), par.get("B_WIDTH"), par.get("Y_WIDTH", 0)
            if wb is None or ctype in ("$shl", "$shr"):                     # unary, or a shift (the left operand rules)
                bad = whole("A") and wy > wa and ctype in ("$not", "$neg", "$pos", "$shl", "$shr")
            elif not (whole("A") and whole("B")):
                bad = False
            elif ctype in _ALWAYS:
                bad = True
            elif ctype in ("$eq", "$ne"):
                bad = wa != wb
            else:
                bad = ctype in _EXTENDING and max(wa, wb, wy) > min(wa, wb)
            if bad:
                hits.append((ctype, (con["A"], con.get("B")), src))
    return hits


def test_scan_finds_an_unsigned_sum_of_signed_wires():
    """The scan itself: an unsigned 17-bit sum and an unsigned comparison of two signed 16-bit ports are found; the
    same operators on unsigned ports, and signed operators, are not."""
    class Top(Elaboratable):
        def __init__(self, shape):
            self.a = Signal(shape); self.b = Signal(shape); self.s = Signal(17); self.lt = Signal(); self.t = Signal(signed(17))

        def elaborate(self, platform):
            m = Module()
            m.d.comb += [self.s.eq(self.a.as_unsigned() + self.b.as_unsigned()),
                         self.lt.eq(self.a.as_unsigned() < self.b.as_unsigned()), self.t.eq(self.a + self.b)]
            return m

    def il(shape):
        t = Top(shape)
        return rtlil.convert(t, ports=[t.a, t.b, t.s, t.lt, t.t])
    assert sorted(h[0] for h in unsigned_cells_on_signed_wires(il(signed(16)))) == ["$add", "$lt"]
    assert unsigned_cells_on_signed_wires(il(16)) == []


def test_no_unsigned_operator_on_whole_signed_wires():
    """Every build option: no cell of the stream is an unsigned operator on whole signed wires (the payload sum of an
    sc16 chunk was one in sc12 builds: `si + sq` in the Verilog, a signed sum, so the checksum of every chunk with a
    mixed-sign sample was wrong in hardware while the simulator, which runs the RTLIL meaning, passed)."""
    for sc12 in (False, True):
        for utc in (False, True):
            d = VrtStream(sc12=sc12, utc=utc, n_src=4)
            ports = [d.o_data, d.o_last, d.o_valid, d.o_ready, d.enable, d.cont, d.src, d.fmt, d.chunk, d.nburst,
                     d.time] + d.src_i + d.src_q + d.src_stb
            assert unsigned_cells_on_signed_wires(rtlil.convert(d, ports=ports)) == [], (sc12, utc)
