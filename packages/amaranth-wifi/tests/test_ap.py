"""WifiAp / ApMac (ap.py).

pysim, ApMac alone (fast): ACK scheduling from both receivers' end stamps, the y-index -> now mapping, CSMA/CA
(DIFS, backoff, deferral on a busy medium, the deferral limit), the TX buffer (two frames, a third refused, byte
order), the ACK wait (acked / no-ack), TSF load and count, result / counter / snapshot words."""
import numpy as np
import pytest
from amaranth.sim import Simulator

from amaranth_wifi import ap as A
from amaranth_wifi import fixed as fx

MAC = bytes.fromhex("020000000001")
STA = bytes.fromhex("aabbccddeeff")


class Bench:
    """Drives an ApMac clock by clock: 60 MS/s strobe every second clock, `now` counting strobes."""

    def __init__(self, ctx, dut):
        self.ctx, self.dut = ctx, dut
        self.clk = 0; self.now = 0; self.words = []
        ctx.set(dut.ready, 1)

    async def tick(self, n=1, **hold):
        ctx, dut = self.ctx, self.dut
        for _ in range(n):
            stb = self.clk % 2 == 0
            ctx.set(dut.stb, int(stb)); ctx.set(dut.now, self.now & 0xFFFFFF)
            for k, v in hold.items():
                ctx.set(getattr(dut, k), v)
            await ctx.tick()
            if ctx.get(dut.valid):
                self.words.append(ctx.get(dut.word))
            if stb:
                self.now += 1
            self.clk += 1

    async def cmds(self, words):
        for w in words:
            self.ctx.set(self.dut.cmd, w); self.ctx.set(self.dut.cmd_stb, 1)
            await self.tick()
        self.ctx.set(self.dut.cmd_stb, 0)
        await self.tick()

    async def wait(self, sig, limit=200000, **hold):
        for k in range(limit):
            if self.ctx.get(sig):
                return k
            await self.tick(**hold)
        raise AssertionError(f"timeout waiting for {sig!r}")

    def decoded(self):
        d = A.ApWords()
        for w in self.words:
            d.feed(w)
        return d


def run(bench_fn, **kw):
    dut = A.ApMac(**kw)
    sim = Simulator(dut)
    sim.add_clock(1 / 120e6)
    out = {}

    async def tb(ctx):
        b = Bench(ctx, dut)
        out["r"] = await bench_fn(b, ctx, dut)
        out["b"] = b
    sim.add_testbench(tb)
    sim.run()
    return out["r"], out["b"]


def test_ofdm_ack_scheduled_at_end_plus_d():
    async def f(b, ctx, dut):
        await b.cmds(A.cmds_addr(0, MAC) + [A.cmd_ap(6, (-5) & 0xFFFF)])
        assert ctx.get(dut.addr_ok) == 1 and ctx.get(dut.mac0) == int.from_bytes(MAC, "little")
        await b.tick(10)
        end = b.now - 300
        ctx.set(dut.o_end, 1); ctx.set(dut.o_ack_req, 1); ctx.set(dut.o_ra, int.from_bytes(STA, "little"))
        ctx.set(dut.o_end_ts, end & 0xFFFFFF)
        await b.tick()
        ctx.set(dut.o_end, 0); ctx.set(dut.o_ack_req, 0)
        assert ctx.get(dut.ack_req)
        await b.tick(3)
        ctx.set(dut.ack_grant, 1)
        armed = (ctx.get(dut.ot_arm), ctx.get(dut.ot_ack), ctx.get(dut.ot_at_en), ctx.get(dut.ot_start_at),
                 ctx.get(dut.ot_ack_ra), ctx.get(dut.dt_arm))
        await b.tick()
        ctx.set(dut.ack_grant, 0)
        assert not ctx.get(dut.ack_req) and ctx.get(dut.hold)
        ctx.set(dut.ot_status_stb, 1); ctx.set(dut.ot_status, 0)
        await b.tick()
        ctx.set(dut.ot_status_stb, 0)
        await b.tick()
        assert not ctx.get(dut.hold)
        return end, armed
    (end, armed), _ = run(f)
    assert armed == (1, 1, 1, (end + A.D_OFDM - 5) & 0xFFFFFF, int.from_bytes(STA, "little"), 0)


def test_ack_disabled_and_not_doubled():
    async def f(b, ctx, dut):
        await b.cmds([A.cmd_ap(5, A.CTL_DEFAULT & ~A.CTL_ACK_OFDM)])
        ctx.set(dut.o_end, 1); ctx.set(dut.o_ack_req, 1)
        await b.tick()
        ctx.set(dut.o_end, 0)
        r = ctx.get(dut.ack_req)
        await b.cmds([A.cmd_ap(5, A.CTL_DEFAULT)])
        ctx.set(dut.o_end, 1)
        await b.tick()
        await b.tick()                     # a second end while the first ACK is pending: counted as lost
        ctx.set(dut.o_end, 0); ctx.set(dut.o_ack_req, 0)
        await b.tick()
        return r, ctx.get(dut.ack_req)
    (r0, r1), _ = run(f)
    assert r0 == 0 and r1 == 1


def test_dsss_ack_maps_y_index_to_now():
    async def f(b, ctx, dut):
        await b.cmds(A.cmds_addr(0, MAC))
        # y strobes: one every third 60 MS/s strobe, d_n counting them
        n = 0
        for k in range(600):
            ys = b.clk % 6 == 1
            ctx.set(dut.y_stb, int(ys)); ctx.set(dut.d_n, n)
            if ys:
                y_now = b.now; y_n = n; n += 1
            await b.tick()
        ctx.set(dut.y_stb, 0)
        ev = y_n - 7
        ctx.set(dut.d_ack_req, 1); ctx.set(dut.d_ev_n, ev); ctx.set(dut.d_ack_ra, int.from_bytes(STA, "little"))
        ctx.set(dut.d_ack_dur, 0)
        await b.tick()
        ctx.set(dut.d_ack_req, 0)
        ctx.set(dut.ack_grant, 1)
        got = (ctx.get(dut.dt_arm), ctx.get(dut.dt_ack), ctx.get(dut.dt_start_at), ctx.get(dut.ot_arm))
        await b.tick()
        return y_now, ev, y_n, got
    (y_now, ev, y_n, got), _ = run(f)
    # the latch keeps the `now` of the strobe clock (the value before it advanced)
    assert got == (1, 1, (y_now - 3 * (y_n - ev) + A.D_DSSS) & 0xFFFFFF, 0)


async def _grant_and_take(b, ctx, dut, dsss=False):
    k = await b.wait(dut.frm_req)
    ctx.set(dut.frm_grant, 1)
    arm = (ctx.get(dut.ot_arm), ctx.get(dut.dt_arm), ctx.get(dut.ot_length), ctx.get(dut.ot_rate),
           ctx.get(dut.ot_tsf_mode), ctx.get(dut.dt_rate), ctx.get(dut.dt_short))
    await b.tick()
    ctx.set(dut.frm_grant, 0)
    n = arm[2] - 4
    got = bytearray()
    rdy = dut.dt_byte_ready if dsss else dut.ot_byte_ready
    val = dut.dt_byte_valid if dsss else dut.ot_byte_valid
    ctx.set(rdy, 1)
    for _ in range(20 * n + 50):
        if ctx.get(val):
            got.append(ctx.get(dut.ot_byte))
            await b.tick()
            if len(got) == n:
                break
        else:
            await b.tick()
    ctx.set(rdy, 0)
    return k, arm, bytes(got)


def test_csma_difs_then_frame_bytes_and_result():
    mpdu = bytes(range(1, 40))

    async def f(b, ctx, dut):
        await b.cmds([A.cmd_ap(8, 0)] + A.cmds_frame(mpdu, rate=24, tag=0x5A))
        k, arm, got = await _grant_and_take(b, ctx, dut)
        ctx.set(dut.ot_started, 1); await b.tick(); ctx.set(dut.ot_started, 0)
        ctx.set(dut.ot_status_stb, 1); ctx.set(dut.ot_status, 0)
        await b.tick()
        ctx.set(dut.ot_status_stb, 0)
        await b.tick(20)
        return k, arm, got
    (k, arm, got), b = run(f)
    # CW 0: DIFS (28 us) of idle medium then the request
    assert A.DIFS_DEFAULT * 120 <= k <= A.DIFS_DEFAULT * 120 + 260
    assert arm == (1, 0, len(mpdu) + 4, 4, 0, 1, 0)
    assert got == mpdu
    d = b.decoded()
    assert [(r["tag"], r["status"], r["deferrals"]) for r in d.results] == [(0x5A, "sent", 0)]


def test_csma_defers_while_busy_and_backoff_bounds():
    async def f(b, ctx, dut):
        await b.cmds(A.cmds_frame(b"\x08\x00" + bytes(20), rate=6, tag=1))
        # busy medium for 50 us: no request; then DIFS + backoff (CW 15, 9 us slots)
        await b.tick(6000, o_cca=1)
        assert not ctx.get(dut.frm_req)
        k = await b.wait(dut.frm_req, o_cca=0)
        return k
    k, _ = run(f)
    assert A.DIFS_DEFAULT * 120 <= k <= (A.DIFS_DEFAULT + 15 * A.SLOT_DEFAULT) * 120 + 400


@pytest.mark.parametrize("pifs", [False, True])
def test_beacon_pifs_after_tbtt(pifs):
    """ApMac(beacon_pifs=True): a beacon (TSF insertion + start time, no ACK) asks for the medium PIFS (DIFS - slot)
    after its TBTT on an idle medium, and PIFS after a busy medium ends, with no backoff; a probe response (TSF, no
    start time) keeps DIFS + backoff. Off: the beacon waits DIFS + backoff like any frame."""
    T = 200                                     # TBTT, TSF us (the TSF counts from 0 with the bench)
    pifs_us = A.DIFS_DEFAULT - A.SLOT_DEFAULT
    bcn = b"\x80\x00" + bytes(34)

    async def f(b, ctx, dut):
        out = {}
        # CW 15 (the reset): off, the beacon waits DIFS + 0..15 slots; on, PIFS = DIFS - 1 slot and nothing more
        await b.cmds(A.cmds_frame(bcn, rate=6, tsf=True, timed=T, tag=1))
        await b.wait(dut.frm_req, limit=(T + 200) * 120)
        out["idle"] = b.clk
        ctx.set(dut.frm_deny, 1); await b.tick(); ctx.set(dut.frm_deny, 0)    # back to DEFER (counted a deferral)
        await b.tick(3000, o_cca=1)             # 25 us busy, then the medium frees
        out["busy_end"] = b.clk
        await b.wait(dut.frm_req, limit=200 * 120, o_cca=0)
        out["after_busy"] = b.clk
        return out
    out, b = run(f, beacon_pifs=True) if pifs else run(f)
    k_tbtt = T * 120                            # 120 clocks per TSF us
    if pifs:
        assert pifs_us * 120 <= out["idle"] - k_tbtt <= pifs_us * 120 + 300
        assert pifs_us * 120 <= out["after_busy"] - out["busy_end"] <= pifs_us * 120 + 300
    else:
        assert out["idle"] - k_tbtt >= A.DIFS_DEFAULT * 120                            # DIFS (+ backoff)
        assert out["after_busy"] - out["busy_end"] >= A.DIFS_DEFAULT * 120


def test_beacon_pifs_leaves_other_frames_on_difs_and_backoff():
    async def f(b, ctx, dut):
        # a probe response (TSF insertion, no start time): DIFS as before
        await b.cmds(A.cmds_frame(b"\x50\x00" + bytes(34), rate=6, tsf=True, tag=2))
        k1 = await b.wait(dut.frm_req, limit=200 * 120)
        ctx.set(dut.frm_deny, 1); await b.tick(); ctx.set(dut.frm_deny, 0)
        return k1
    k, _ = run(f, beacon_pifs=True)
    assert k >= A.DIFS_DEFAULT * 120


def test_deferral_limit_gives_cca_fail():
    async def f(b, ctx, dut):
        await b.cmds([A.cmd_ap(11, 1)] + A.cmds_frame(bytes(24), rate=6, tag=7))
        await b.tick(1100 * 120, o_cca=1)
        await b.tick(10)
        return ctx.get(dut.frm_req)
    req, b = run(f)
    d = b.decoded()
    assert not req and [(r["tag"], r["status"]) for r in d.results] == [(7, "cca-fail")]


def test_ack_wait_acked_and_noack():
    async def f(b, ctx, dut):
        await b.cmds([A.cmd_ap(8, 0), A.cmd_ap(10, 40)] + A.cmds_frame(bytes(24), rate=6, needs_ack=True, tag=1)
                     + A.cmds_frame(bytes(24), rate="dsss1", needs_ack=True, tag=2))
        for k, dsss in ((0, False), (1, True)):
            _, arm, _ = await _grant_and_take(b, ctx, dut, dsss)
            st, stb = (dut.dt_status, dut.dt_status_stb) if dsss else (dut.ot_status, dut.ot_status_stb)
            ctx.set(stb, 1); ctx.set(st, 0); await b.tick(); ctx.set(stb, 0)
            if k == 0:
                await b.tick(1000)
                ctx.set(dut.o_end, 1); ctx.set(dut.o_fcs_ok, 1); ctx.set(dut.o_to_us, 1); ctx.set(dut.o_fc, 0xD4)
                await b.tick()
                ctx.set(dut.o_end, 0)
        await b.tick(60 * 120)
        return None
    _, b = run(f)
    d = b.decoded()
    assert [(r["tag"], r["status"]) for r in d.results] == [(1, "acked"), (2, "no-ack")]


def test_third_frame_refused_and_bad_commits():
    async def f(b, ctx, dut):
        w = []
        w += A.cmds_frame(bytes(10), rate=6, tag=1, timed=1 << 30)     # held by `timed` (TSF far ahead)
        w += A.cmds_frame(bytes(10), rate=6, tag=2)
        w += A.cmds_frame(bytes(10), rate=6, tag=3)                    # both buffers full: refused
        await b.cmds(w)
        h = A.cmds_frame(bytes(10), rate=6, tag=4)
        await b.tick(5)
        return None
    _, b = run(f)
    d = b.decoded()
    assert [(r["tag"], r["status"]) for r in d.results] == [(3, "refused")]


def test_short_fill_and_tsf_on_dsss_refused():
    async def f(b, ctx, dut):
        w = A.cmds_frame(bytes(30), rate=6, tag=1)
        w = w[:2] + w[3:]                                               # one data word missing
        w += A.cmds_frame(bytes(30), rate="dsss1", tsf=True, tag=2)    # TSF insertion is OFDM only
        await b.cmds(w)
        await b.tick(5)
    _, b = run(f)
    assert [(r["tag"], r["status"]) for r in b.decoded().results] == [(1, "refused"), (2, "refused")]


def test_tsf_load_count_and_status_record():
    async def f(b, ctx, dut):
        t0 = (5 << 40) | (3 << 20) | 17
        await b.cmds([A.cmd_ap(12, t0 >> 40), A.cmd_ap(12, (t0 >> 20) & 0xFFFFF), A.cmd_ap(12, t0 & 0xFFFFF),
                      A.cmd_ap(13, 0)])
        a = ctx.get(dut.tsf)
        await b.tick(120 * 10)
        c = ctx.get(dut.tsf)
        await b.cmds([A.cmd_ap(15, 0)])
        await b.tick(40)
        return t0, a, c
    (t0, a, c), b = run(f)
    assert a == t0 and c - a in (10, 11)
    d = b.decoded()
    assert set(d.counters) == set(A.COUNTERS) and d.snapshot["tsf"] - t0 in (10, 11, 12)


def test_gate_registers_field15():
    async def f(b, ctx, dut):
        r0 = (ctx.get(dut.gate_snr), ctx.get(dut.gate_cfo))
        await b.cmds(A.cmds_gate(min_snr_db=3.0, max_cfo_khz=80))
        r1 = (ctx.get(dut.gate_snr), ctx.get(dut.gate_cfo))
        await b.cmds(A.cmds_gate(min_snr_db=-2.0, max_cfo_khz=0))
        r2 = (ctx.get(dut.gate_snr), ctx.get(dut.gate_cfo))
        n0 = len(b.words)
        await b.cmds([A.cmd_ap(15, 0)])                  # sub 0: still the status record
        await b.tick(40)
        return r0, r1, r2, len(b.words) - n0
    (r0, r1, r2, nw), b = run(f)
    assert r0 == (A.GATE_SNR_DEFAULT, A.GATE_CFO_DEFAULT) == (24, 49)
    assert r1 == (12, 31) and r2 == (-8 & 0xFF, 0)
    assert nw >= 16


def test_dsss_frame_words():
    psdu = bytes(range(17)) + b"\xAA\xBB"

    async def f(b, ctx, dut):
        ctx.set(dut.d_rx_start, 1); ctx.set(dut.d_rate, 1); ctx.set(dut.d_nbytes, len(psdu))
        await b.tick(); ctx.set(dut.d_rx_start, 0)
        for x in psdu:
            ctx.set(dut.d_byte_stb, 1); ctx.set(dut.d_byte, x); await b.tick(); ctx.set(dut.d_byte_stb, 0)
            await b.tick(7)
        ctx.set(dut.d_rx_end, 1); ctx.set(dut.d_fcs_ok, 1); ctx.set(dut.d_ra_match, 1)
        await b.tick(); ctx.set(dut.d_rx_end, 0)
        await b.tick(20)
    _, b = run(f)
    fr = b.decoded().frames
    assert len(fr) == 1 and fr[0]["bytes"] == psdu and fr[0]["rate"] == "2M" and fr[0]["fcs_ok"] and fr[0]["ra_match"]
    assert fr[0]["nbytes"] == len(psdu) and not fr[0]["trunc"]


def test_dsss_frame_after_cck_header_only():
    """The receiver's cck flag is an end flag (it holds the last frame's value): a CCK frame ended header-only, then
    a 2 Mbit/s frame, then a decoded 11 Mbit/s frame. Each header's CCK bit and the octets follow the frame's own
    rate, and only the header-only frame's EOF says so."""
    psdu = bytes(range(20))

    async def frame(b, ctx, dut, rate, data, hdr_only):
        ctx.set(dut.d_rx_start, 1); ctx.set(dut.d_rate, rate); ctx.set(dut.d_nbytes, len(psdu))
        await b.tick(); ctx.set(dut.d_rx_start, 0)
        for x in data:
            ctx.set(dut.d_byte_stb, 1); ctx.set(dut.d_byte, x); await b.tick(); ctx.set(dut.d_byte_stb, 0)
            await b.tick(7)
        ctx.set(dut.d_rx_end, 1); ctx.set(dut.d_fcs_ok, int(not hdr_only)); ctx.set(dut.d_cck, int(hdr_only))
        await b.tick(); ctx.set(dut.d_rx_end, 0)
        await b.tick(20)

    async def f(b, ctx, dut):
        await frame(b, ctx, dut, 3, b"", True)
        await frame(b, ctx, dut, 1, psdu, False)
        await frame(b, ctx, dut, 3, psdu, False)
    _, b = run(f)
    fr = b.decoded().frames
    assert [(x["rate"], x["cck"], x["header_only"], x["bytes"]) for x in fr] == [
        ("11M", True, True, b""), ("2M", False, False, psdu), ("11M", True, False, psdu)]
