"""Unit tests for amaranth_zigbee.mac (AckFilter, FrameParse, SrcMatch, MacTx) and ZigbeeRx.energy.

Frames are built field by field from 802.15.4-2006/-2015 (7.2 general MAC frame format, 7.2.2.6 / Table 7-2
PAN ID compression, 9.4 auxiliary security header); the expected values come from the construction, and the
Python reference `parse_header` and the gateware are both checked against them, then against each other on
random headers."""
import numpy as np
import pytest
from amaranth.sim import Simulator

from amaranth_zigbee import model as M
from amaranth_zigbee.mac import (AckFilter, FrameParse, SrcMatch, MacTx, parse_header, result_payload, CMD_SRC_SHORT, CMD_SRC_EXT,
                  CMD_SRC_CLEAR, ST_ACKED, ST_NO_ACK, ST_CAF, ST_SENT)
from amaranth_zigbee.rx import ZigbeeRx
from amaranth_dsp.logenc import log_encode_np

PAN, DST, CHILD_SHORT, CHILD_EXT = 0xFACE, 0x0001, 0x2A07, 0xA1B2C3D4E5F60718      # synthetic addresses


def fc(ftype, sec=0, fp=0, ar=0, comp=0, seqsup=0, ie=0, dmode=0, ver=1, smode=0):
    v = (ftype | sec << 3 | fp << 4 | ar << 5 | comp << 6 | seqsup << 8 | ie << 9 | dmode << 10
         | ver << 12 | smode << 14)
    return v.to_bytes(2, "little")


def aux(level=5, kid=1, fcsup=0):
    """Auxiliary security header: control, frame counter (unless suppressed), key identifier."""
    sc = level | kid << 3 | fcsup << 5
    return bytes([sc]) + (b"" if fcsup else (0x01020304).to_bytes(4, "little")) + bytes(range(0x40, 0x40 + [0, 1, 5, 9][kid]))


def a(v, mode):
    return v.to_bytes({2: 2, 3: 8}[mode], "little") if mode >= 2 else b""


def poll(seq, smode=3, sec=True, kid=1, ver=1, comp=1, fcsup=0, ie=0, cmd=0x04):
    """Data Request from the child to its parent (DST), as a Thread SED sends it (2006 frame, key id mode 1)."""
    src = CHILD_EXT if smode == 3 else CHILD_SHORT
    h = fc(3, sec=int(sec), ar=1, comp=comp, dmode=2, smode=smode, ver=ver, ie=ie) + bytes([seq])
    h += PAN.to_bytes(2, "little") + a(DST, 2)
    if not comp: h += PAN.to_bytes(2, "little")
    h += a(src, smode)
    if sec: h += aux(kid=kid, fcsup=fcsup)
    body = bytes([cmd]) + (b"\xde\xad\xbe\xef" if sec else b"")      # command id, then the MIC
    return M.with_fcs(h + body)


# (name, psdu, expected subset)
CASES = [
    ("thread poll, ext src, key id mode 1", poll(0x31), dict(ftype=3, seq=0x31, src_mode=3, src=CHILD_EXT, dreq=1, ar=1)),
    ("poll, short src", poll(0x32, smode=2), dict(src_mode=2, src=CHILD_SHORT, dreq=1)),
    ("poll, key id mode 0", poll(1, kid=0), dict(dreq=1)),
    ("poll, key id mode 2", poll(2, kid=2), dict(dreq=1)),
    ("poll, key id mode 3", poll(3, kid=3), dict(dreq=1)),
    ("poll, unsecured", poll(4, sec=False), dict(dreq=1, src=CHILD_EXT)),
    ("poll, no PAN ID compression", poll(5, comp=0, sec=False, smode=2), dict(dreq=1, src=CHILD_SHORT)),
    ("2015 poll, frame counter suppressed", poll(6, ver=2, fcsup=1), dict(dreq=1, src=CHILD_EXT)),
    ("2015 poll with IEs (not parsed)", poll(7, ver=2, ie=1), dict(dreq=0)),
    ("other command (association request)", poll(8, cmd=0x01), dict(dreq=0, ftype=3)),
    ("ack with frame pending", M.with_fcs(fc(2, fp=1, ver=0) + b"\x99"), dict(ftype=2, fp=1, seq=0x99, dreq=0)),
    ("data frame, ext src, PAN compressed", M.with_fcs(fc(1, ar=1, comp=1, dmode=2, smode=3) + b"\x10" + PAN.to_bytes(2, "little")
                                                      + a(DST, 2) + a(CHILD_EXT, 3) + b"\x04\x04"),
     dict(ftype=1, src=CHILD_EXT, src_mode=3, dreq=0)),
    # 2015 Table 7-2: both extended, compression 0 -> destination PAN only
    ("2015 ext/ext, comp 0", M.with_fcs(fc(3, ver=2, dmode=3, smode=3) + b"\x20" + PAN.to_bytes(2, "little")
                                        + a(0x1122334455667788, 3) + a(CHILD_EXT, 3) + b"\x04"),
     dict(src=CHILD_EXT, dreq=1)),
    # both extended, compression 1 -> no PAN at all
    ("2015 ext/ext, comp 1", M.with_fcs(fc(3, ver=2, comp=1, dmode=3, smode=3) + b"\x21"
                                        + a(0x1122334455667788, 3) + a(CHILD_EXT, 3) + b"\x04"),
     dict(src=CHILD_EXT, dreq=1)),
    # no destination, short source, compression 0 -> source PAN present
    ("2015 src only, comp 0", M.with_fcs(fc(3, ver=2, smode=2) + b"\x22" + PAN.to_bytes(2, "little") + a(CHILD_SHORT, 2) + b"\x04"),
     dict(src=CHILD_SHORT, src_mode=2, dreq=1)),
    # sequence number suppressed (2015)
    ("2015 seq suppressed", M.with_fcs(fc(3, ver=2, seqsup=1, comp=1, dmode=2, smode=2) + PAN.to_bytes(2, "little")
                                       + a(DST, 2) + a(CHILD_SHORT, 2) + b"\x04"),
     dict(seq=0, src=CHILD_SHORT, dreq=1)),
    # 2015 short/short, compression 1 -> destination PAN present, source PAN omitted
    ("2015 short/short comp 1", M.with_fcs(fc(3, ver=2, comp=1, dmode=2, smode=2) + b"\x23" + PAN.to_bytes(2, "little")
                                           + a(DST, 2) + a(CHILD_SHORT, 2) + b"\x04"),
     dict(src=CHILD_SHORT, dreq=1)),
]


def run_parse(frames, gap=3):
    dut = FrameParse()
    out = []

    async def bench(ctx):
        for f in frames:
            ctx.set(dut.sof, 1); await ctx.tick(); ctx.set(dut.sof, 0)
            for b in f:
                await ctx.tick().repeat(gap)
                ctx.set(dut.data, b); ctx.set(dut.stb, 1); await ctx.tick(); ctx.set(dut.stb, 0)
            await ctx.tick().repeat(2)
            out.append({k: ctx.get(getattr(dut, k)) for k in ("ftype", "fp", "ar", "seq", "src_mode", "src", "dreq")})

    sim = Simulator(dut); sim.add_clock(1 / 120e6); sim.add_testbench(bench); sim.run()
    return out


def test_parse_reference_on_known_frames():
    for name, psdu, want in CASES:
        got = parse_header(psdu)
        assert {k: got[k] for k in want} == want, (name, got)


def test_frame_parse_gateware_on_known_frames():
    hw = run_parse([p for _, p, _ in CASES])
    for (name, psdu, want), got in zip(CASES, hw):
        assert {k: got[k] for k in want} == want, (name, got)
        assert got == parse_header(psdu), name


def test_frame_parse_gateware_matches_reference_on_random_headers():
    rng = np.random.default_rng(3)
    frames = []
    for _ in range(150):
        f = bytearray(rng.integers(0, 256, int(rng.integers(5, 45)), dtype=np.uint8).tobytes())
        if rng.random() < 0.5:
            f[0] = (f[0] & ~7) | 3                      # many commands, so that the command id path is exercised
        if rng.random() < 0.3 and len(f) > 30:
            f[int(rng.integers(3, 30))] = 0x04
        frames.append(bytes(f))
    hw = run_parse(frames, gap=2)
    for f, got in zip(frames, hw):
        assert got == parse_header(f), (f.hex(), got, parse_header(f))


# ---- SrcMatch ------------------------------------------------------------------------------------------
def test_src_match_table():
    dut = SrcMatch()
    got = []

    async def cmd(ctx, w):
        ctx.set(dut.cmd, w); ctx.set(dut.cmd_stb, 1); await ctx.tick(); ctx.set(dut.cmd_stb, 0)

    async def ask(ctx, mode, addr, dreq=1, pend_all=0):
        ctx.set(dut.mode, mode); ctx.set(dut.addr, addr); ctx.set(dut.dreq, dreq); ctx.set(dut.pend_all, pend_all)
        ctx.set(dut.req, 1); await ctx.tick(); ctx.set(dut.req, 0)
        await ctx.tick().repeat(2)
        assert ctx.get(dut.done) == 0                   # done was a one-clock pulse
        return ctx.get(dut.pending)

    async def bench(ctx):
        await cmd(ctx, CMD_SRC_SHORT << 24 | 1 << 23 | 5 << 16 | CHILD_SHORT)
        for q in range(4):                              # extended entry 6, valid only with the last quarter
            await cmd(ctx, CMD_SRC_EXT << 24 | (q == 3) << 23 | 6 << 18 | q << 16 | (CHILD_EXT >> 16 * q) & 0xFFFF)
        got.append(await ask(ctx, 2, CHILD_SHORT))                  # 1
        got.append(await ask(ctx, 3, CHILD_EXT))                    # 1
        got.append(await ask(ctx, 2, CHILD_SHORT + 1))              # 0
        got.append(await ask(ctx, 3, CHILD_EXT ^ (1 << 63)))        # 0
        got.append(await ask(ctx, 3, CHILD_SHORT))                  # 0: a short value in extended mode
        got.append(await ask(ctx, 2, CHILD_SHORT, dreq=0))          # 0: not a data request
        got.append(await ask(ctx, 2, 0x7777, pend_all=1))           # 1: pending on all
        await cmd(ctx, CMD_SRC_EXT << 24 | 0 << 23 | 6 << 18 | 0 << 16 | 0)   # invalidate entry 6 by a write
        got.append(await ask(ctx, 3, CHILD_EXT))                    # 0
        await cmd(ctx, CMD_SRC_CLEAR << 24 | 1)
        got.append(await ask(ctx, 2, CHILD_SHORT))                  # 0
        await cmd(ctx, CMD_SRC_SHORT << 24 | 1 << 23 | 7 << 16 | CHILD_SHORT)
        got.append(await ask(ctx, 2, CHILD_SHORT))                  # 1: entry 7

    sim = Simulator(dut); sim.add_clock(1 / 120e6); sim.add_testbench(bench); sim.run()
    assert got == [1, 1, 0, 0, 0, 0, 1, 0, 0, 1]


# ---- MacTx ---------------------------------------------------------------------------------------------
SYM = 8          # clocks per symbol in these tests (1920 on the board); every time below scales with it
HS = SYM // 2


class Env:
    """Drives one MacTx; records (clock, event) for tx_req rises and results."""

    def __init__(self, **cfg):
        self.dut = MacTx(sym_clocks=SYM)
        self.cfg = dict(max_backoffs=4, min_be=3, max_be=5, ack_wait=54, cca_ed=1, cca_cs=1, cca_thresh=100)
        self.cfg.update(cfg)
        self.log = []; self.t = 0

    def run(self, script, timeout=200000):
        dut = self.dut

        async def watch(ctx):
            prev = 0
            async for _, _, req, rs, r in ctx.tick().sample(dut.tx_req, dut.res_stb, dut.res):
                self.t += 1
                if req and not prev: self.log.append((self.t, "req"))
                if rs: self.log.append((self.t, "res", r >> 16, (r >> 8) & 0xFF, (r >> 7) & 1, r & 0x1F))
                prev = req

        async def bench(ctx):
            for k, v in self.cfg.items():
                ctx.set(getattr(dut, k), v)
            await script(ctx, self)

        sim = Simulator(dut); sim.add_clock(1 / 120e6)
        sim.add_testbench(bench); sim.add_testbench(watch, background=True); sim.run()
        return self.log

    @staticmethod
    async def frame(ctx, dut, fc0, seq):
        """Write PHR, FC0, FC1, seq into the TX buffer as the top does (the MAC snoops addresses 1 and 3)."""
        for addr, v in enumerate([10, fc0, 0x88, seq]):
            ctx.set(dut.wr_en, 1); ctx.set(dut.wr_addr, addr); ctx.set(dut.wr_data, v); await ctx.tick()
        ctx.set(dut.wr_en, 0)

    @staticmethod
    async def pulse(ctx, sig):
        ctx.set(sig, 1); await ctx.tick(); ctx.set(sig, 0)

    @staticmethod
    async def wait_req(ctx, dut, limit=100000):
        for n in range(limit):
            if ctx.get(dut.tx_req): return n
            await ctx.tick()
        raise AssertionError("no tx_req")

    @staticmethod
    async def ack(ctx, dut, seq, crc_ok=1, ftype=2, fp=0):
        ctx.set(dut.rx_ftype, ftype); ctx.set(dut.rx_seq, seq); ctx.set(dut.rx_fp, fp); ctx.set(dut.rx_crc_ok, crc_ok)
        await Env.pulse(ctx, dut.rx_eof)


def results(log):
    return [e[2:] for e in log if e[1] == "res"]


def test_csma_clear_channel_backoff_is_random_within_be():
    """Idle channel: tx_req after r unit backoffs (r in [0, 2^3 - 1]) and one CCA; r varies from frame to frame."""
    waits = []

    async def script(ctx, env):
        d = env.dut
        for k in range(24):
            await Env.frame(ctx, d, 0x41, k)
            await Env.pulse(ctx, d.go)
            assert ctx.get(d.pending)
            waits.append(await Env.wait_req(ctx, d))
            await Env.pulse(ctx, d.tx_start)
            await ctx.tick().repeat(5)
            await Env.pulse(ctx, d.tx_done)
            await ctx.tick().repeat(3)
            assert not ctx.get(d.pending)
            await ctx.tick().repeat(int(np.random.default_rng(k).integers(1, 50)))

    log = Env().run(script)
    rs = [(w - 16 * HS) / (40 * HS) for w in waits]
    units = sorted(set(round(r) for r in rs))
    assert all(abs(r - round(r)) * 40 * HS < 8 for r in rs), waits          # whole unit periods plus a few clocks
    assert units[0] >= 0 and units[-1] <= 7 and len(units) >= 5, units
    assert results(log) == [(ST_SENT, k, 0, 0) for k in range(24)]           # no AR (0x41): sent, no wait


def test_csma_busy_channel_gives_channel_access_failure_after_five_ccas():
    """Carrier sense busy throughout: macMaxCSMABackoffs = 4 -> five CCAs then failure, NB = 5. With BE fixed at 0
    every backoff is zero, so the total time is exactly five CCAs plus a few clocks each."""
    t = {}

    async def script(ctx, env):
        d = env.dut
        ctx.set(d.rx_busy, 1)
        await Env.frame(ctx, d, 0x61, 0x42)
        t0 = env.t
        await Env.pulse(ctx, d.go)
        while not ctx.get(d.res_stb): await ctx.tick()
        t["dt"] = env.t - t0
        await ctx.tick().repeat(3)

    log = Env(min_be=0, max_be=0).run(script)
    assert results(log) == [(ST_CAF, 0x42, 0, 5)]
    assert not [e for e in log if e[1] == "req"]
    assert 5 * 16 * HS <= t["dt"] <= 5 * (16 * HS + 6), t


def test_csma_backoff_exponent_grows_to_max_be():
    """Busy throughout with default BE 3..5: the five backoffs are bounded by 7, 15, 31, 31, 31 unit periods."""
    t = {}

    async def script(ctx, env):
        d = env.dut
        ctx.set(d.rx_busy, 1)
        await Env.frame(ctx, d, 0x61, 1)
        t0 = env.t
        await Env.pulse(ctx, d.go)
        while not ctx.get(d.res_stb): await ctx.tick()
        t["dt"] = env.t - t0
        await ctx.tick().repeat(3)

    log = Env().run(script, timeout=10 ** 6)
    assert results(log) == [(ST_CAF, 1, 0, 5)]
    assert t["dt"] <= (7 + 15 + 31 * 3) * 40 * HS + 5 * (16 * HS + 8), t


def test_cca_energy_threshold_and_mode_bits():
    """Energy mean above the threshold is busy, equal is clear; with energy detection off it is ignored; carrier
    sense off ignores rx_busy."""
    out = {}

    def case(name, energy, thresh, ed=1, cs=1, busy=0):
        async def script(ctx, env):
            d = env.dut
            ctx.set(d.energy, energy); ctx.set(d.rx_busy, busy)
            await Env.frame(ctx, d, 0x41, 9)
            await Env.pulse(ctx, d.go)
            for _ in range(3000):
                if ctx.get(d.tx_req) or ctx.get(d.res_stb): break
                await ctx.tick()
            out[name] = "clear" if ctx.get(d.tx_req) else "busy"
        Env(min_be=0, max_be=0, max_backoffs=0, cca_thresh=thresh, cca_ed=ed, cca_cs=cs).run(script)

    case("above", 101, 100); case("equal", 100, 100); case("ed off", 200, 100, ed=0)
    case("cs busy", 0, 100, busy=1); case("cs off", 0, 100, cs=0, busy=1)
    assert out == {"above": "busy", "equal": "clear", "ed off": "clear", "cs busy": "busy", "cs off": "clear"}


def test_busy_then_clear_reports_one_busy_cca():
    async def script(ctx, env):
        d = env.dut
        ctx.set(d.rx_busy, 1)
        await Env.frame(ctx, d, 0x61, 0x10)
        await Env.pulse(ctx, d.go)
        await ctx.tick().repeat(16 * HS + 2)           # first CCA (BE 0: no backoff) sees busy, the second not
        ctx.set(d.rx_busy, 0)
        await Env.wait_req(ctx, d)
        await Env.pulse(ctx, d.tx_start)
        await Env.pulse(ctx, d.tx_done)
        await ctx.tick().repeat(20 * SYM)
        await Env.ack(ctx, d, 0x10)
        await ctx.tick().repeat(3)

    log = Env(min_be=0, max_be=0).run(script)
    assert results(log) == [(ST_ACKED, 0x10, 0, 1)]


def test_ack_wait():
    """Frames sent without CSMA (go_direct): AR set -> wait for the ACK with the same sequence number; a wrong
    sequence number, a bad CRC or a non-ACK frame are ignored; no ACK in 54 symbols -> no-ack exactly then; a new
    frame during the wait ends it; no AR -> sent at once."""
    t = {}

    async def script(ctx, env):
        d = env.dut
        await Env.frame(ctx, d, 0x61, 0x55)              # AR set (0x20)
        await Env.pulse(ctx, d.go_direct)
        assert ctx.get(d.pending)
        await ctx.tick().repeat(100)
        await Env.pulse(ctx, d.tx_done)
        assert not ctx.get(d.pending)
        await ctx.tick().repeat(30 * SYM)
        await Env.ack(ctx, d, 0x54)                       # wrong seq
        await Env.ack(ctx, d, 0x55, crc_ok=0)             # bad CRC
        await Env.ack(ctx, d, 0x55, ftype=1)              # a data frame
        await Env.ack(ctx, d, 0x55, fp=1)                 # the ACK, frame pending set
        await ctx.tick().repeat(3)

        await Env.frame(ctx, d, 0x61, 0x56)               # nobody answers
        await Env.pulse(ctx, d.go_direct)
        await Env.pulse(ctx, d.tx_done)
        t["done"] = env.t
        while not ctx.get(d.res_stb): await ctx.tick()
        t["res"] = env.t

        await Env.frame(ctx, d, 0x61, 0x57)               # superseded by the next frame
        await Env.pulse(ctx, d.go_direct)
        await Env.pulse(ctx, d.tx_done)
        await ctx.tick().repeat(10)
        await Env.frame(ctx, d, 0x41, 0x58)               # no AR
        await Env.pulse(ctx, d.go_direct)
        await ctx.tick().repeat(10)
        await Env.pulse(ctx, d.tx_done)
        await ctx.tick().repeat(3)

    log = Env().run(script)
    assert results(log) == [(ST_ACKED, 0x55, 1, 0), (ST_NO_ACK, 0x56, 0, 0), (ST_NO_ACK, 0x57, 0, 0), (ST_SENT, 0x58, 0, 0)]
    assert 54 * SYM <= t["res"] - t["done"] <= 54 * SYM + 4, t


def test_result_payload_layout():
    assert result_payload(ST_CAF, 0x42, 5) == 0x024205
    assert result_payload(ST_ACKED, 0x10, 1, ack_fp=1) == 0x001081


# ---- ZigbeeRx.energy -----------------------------------------------------------------------------------
def test_rx_energy_follows_the_rssi_filter():
    """energy after each sample = log_encode(acc >> 6) of the receiver's RSSI filter (model._Rssi), so the CCA
    sees the same quantity, sample by sample, as the frame RSSI."""
    rng = np.random.default_rng(4)
    psdu = M.make_psdu(rng, 6)
    i, q, _ = M.make_rx_samples(rng, [M.ppdu(psdu)], ecn0_db=12, gap_before=200, gap_after=50)
    i, q = i[:900], q[:900]                               # noise, then the start of the frame
    dut = ZigbeeRx(); got = []

    async def bench(ctx):
        for a, b in zip(i, q):
            ctx.set(dut.i_in, int(a)); ctx.set(dut.q_in, int(b)); ctx.set(dut.stb_in, 1); await ctx.tick()
            ctx.set(dut.stb_in, 0); await ctx.tick().repeat(15)
            got.append(ctx.get(dut.energy))

    sim = Simulator(dut); sim.add_clock(1 / 120e6); sim.add_testbench(bench); sim.run()
    ref = M._Rssi(i, q)
    want = [ref.at(n) for n in range(len(i))]
    assert got == want
    assert max(want[300:]) > max(want[:150]) + 16        # the frame is at least 6 dB above the noise


@pytest.mark.slow
def test_rx_carrier_ignores_false_acquisitions_but_covers_a_frame():
    """Carrier sense for CCA: noise that makes the receiver acquire (busy) must not raise `carrier`; a real frame
    raises it within the preamble and holds it to the end of the frame."""
    rng = np.random.default_rng(16)
    for _ in range(50):
        ni, nq = M.noise_only(rng, 6_000)
        trace = []
        M.rx_model(ni, nq, trace)
        if sum(t[1] == "acq" for t in trace) >= 1:
            break
    psdu = M.make_psdu(rng, 5, seq=7)
    fi, fq, _ = M.make_rx_samples(rng, [M.ppdu(psdu)], ecn0_db=12, gap_before=100, gap_after=100)
    i = np.concatenate([ni, fi]); q = np.concatenate([nq, fq])
    dut = ZigbeeRx(); busy, carrier, eof = [], [], []

    async def bench(ctx):
        for a, b in zip(i, q):
            ctx.set(dut.i_in, int(a)); ctx.set(dut.q_in, int(b)); ctx.set(dut.stb_in, 1); await ctx.tick()
            ctx.set(dut.stb_in, 0); await ctx.tick().repeat(3)
            busy.append(ctx.get(dut.busy)); carrier.append(ctx.get(dut.carrier)); eof.append(ctx.get(dut.eof))

    sim = Simulator(dut); sim.add_clock(1 / 120e6); sim.add_testbench(bench); sim.run()
    n0 = len(ni)
    assert any(busy[:n0]) and not any(carrier[:n0])
    c = np.flatnonzero(carrier[n0:])
    frame_start = 100                                         # gap_before, at 10 MS/s
    assert c[0] - frame_start < 4 * 160, c[0]                 # within the 8-symbol preamble (1280 samples)
    assert np.all(np.diff(c) == 1)                            # one continuous span
    e = int(np.flatnonzero(eof[n0:])[0])
    assert abs(c[-1] - e) <= 2, (c[-1], e)                   # to the end of the frame


# ---- FrameParseBank ------------------------------------------------------------------------------------------

def test_frame_parse_bank_matches_one_frame_parse_per_slot():
    """FrameParseBank(5) against five FrameParse, each behind a ResetInserter on its clear bit, fed the same events:
    random headers interleaved over the slots (one event per clock, a slot's bytes 3-12 clocks apart, sof and byte
    together now and then), random clears (mid-frame too). In every clock, each reader port at a random slot number
    (out-of-range ones included) equals the outputs of that slot's FrameParse, or 0."""
    from amaranth import Module, Signal, Array, ResetInserter, Cat
    from amaranth_zigbee.mac import FrameParseBank, FIELDS
    rng = np.random.default_rng(11)
    N = 5
    readers = {"all": tuple(FIELDS), "few": ("ftype", "seq", "fp"), "addr": ("src_mode", "src", "dreq")}
    m = Module()
    m.submodules.bank = bank = FrameParseBank(N, readers)
    refs = []
    for s in range(N):
        fp = FrameParse()
        m.submodules[f"ref{s}"] = ResetInserter(bank.clear[s])(fp)
        m.d.comb += [fp.sof.eq(bank.sof & (bank.slot == s)), fp.stb.eq(bank.stb & (bank.slot == s)), fp.data.eq(bank.data)]
        refs.append(fp)

    def frame():
        f = bytearray(rng.integers(0, 256, int(rng.integers(3, 40)), dtype=np.uint8).tobytes())
        if rng.random() < 0.5:
            f[0] = (f[0] & ~7) | 3
        if rng.random() < 0.3 and len(f) > 25:
            f[int(rng.integers(3, 25))] = 0x04
        if rng.random() < 0.3:                          # a known header (whole, or cut short)
            f = bytearray(CASES[int(rng.integers(len(CASES)))][1][:len(f)])
        return bytes(f)

    # per slot: a queue of events (sof, then bytes), each with the earliest clock it may go
    T = 9000
    plan = [[] for _ in range(N)]
    for s in range(N):
        t = int(rng.integers(0, 50))
        while t < T:
            plan[s].append((t, "sof", 0))
            for b in frame():
                t += int(rng.integers(3, 13))
                plan[s].append((t, "stb", b))
            t += int(rng.integers(5, 200))
    mismatches = []

    async def bench(ctx):
        heads = [0] * N
        last = [-10] * N
        for clk in range(T):
            ctx.set(bank.sof, 0); ctx.set(bank.stb, 0)
            ready = [s for s in range(N) if heads[s] < len(plan[s]) and plan[s][heads[s]][0] <= clk and clk - last[s] >= 3]
            if ready:
                s = ready[int(rng.integers(len(ready)))]
                _, kind, b = plan[s][heads[s]]; heads[s] += 1; last[s] = clk
                both = kind == "sof" and rng.random() < 0.1
                ctx.set(bank.slot, s); ctx.set(bank.data, b if kind == "stb" else int(rng.integers(256)))
                ctx.set(bank.sof, kind == "sof"); ctx.set(bank.stb, kind == "stb" or both)
            clr = 0
            for s in range(N):
                if rng.random() < 0.002 or (clk % 2000 < 40 and s == (clk // 2000) % N):
                    clr |= 1 << s
            ctx.set(bank.clear, clr)
            for name, fs in readers.items():
                sl = int(rng.integers(0, N + 3))
                ctx.set(bank.rd_slot[name], sl)
            for name, fs in readers.items():
                sl = ctx.get(bank.rd_slot[name])
                for f in fs:
                    got = ctx.get(bank.rd[name][f])
                    want = ctx.get(getattr(refs[sl], f)) if sl < N else 0
                    if got != want and len(mismatches) < 10:
                        mismatches.append((clk, name, sl, f, got, want))
            await ctx.tick()

    sim = Simulator(m); sim.add_clock(1 / 120e6); sim.add_testbench(bench); sim.run()
    assert not mismatches, mismatches


# ---- AckFilter ------------------------------------------------------------------------------------------------

def run_ack_filter(frame, pan=0x1234, short=0xBEEF, ext=0x0011223344556677, crc_ok=1):
    """Feed one frame (bytes 4 clocks apart) and read `ack` / `seq` in the clock of eof."""
    dut = AckFilter()
    sim = Simulator(dut)
    sim.add_clock(1 / 120e6)
    res = {}

    async def bench(ctx):
        ctx.set(dut.pan, pan); ctx.set(dut.short, short); ctx.set(dut.ext, ext); ctx.set(dut.enable, 1)
        ctx.set(dut.sof, 1); await ctx.tick(); ctx.set(dut.sof, 0)
        for b in frame:
            await ctx.tick().repeat(3)
            ctx.set(dut.data, b); ctx.set(dut.stb, 1); await ctx.tick(); ctx.set(dut.stb, 0)
        await ctx.tick()
        ctx.set(dut.eof, 1); ctx.set(dut.crc_ok, crc_ok)
        res["ack"] = ctx.get(dut.ack); res["seq"] = ctx.get(dut.seq)
        await ctx.tick()

    sim.add_testbench(bench)
    sim.run()
    return res


def ack_data_frame(seq, pan, dst, ar=True, ext=False):
    """A 2006 data frame, PAN ID compression set, short source address."""
    fcf = 0x0001 | (0x20 if ar else 0) | 0x0040 | ((3 if ext else 2) << 10) | (2 << 14)
    d = dst.to_bytes(8 if ext else 2, "little")
    return bytes([fcf & 0xFF, fcf >> 8, seq]) + pan.to_bytes(2, "little") + d + b"\x01\x00payload"


def frame_v2(seq, dmode, smode, comp, seqsup=False, dpan=None, dst=b"", span=None, src=b"", ar=True):
    """A frame-version-2 data frame laid out by the caller (Table 7-2)."""
    fcf = 0x0001 | (0x20 if ar else 0) | (0x40 if comp else 0) | (0x100 if seqsup else 0) | (dmode << 10) | (2 << 12) | (smode << 14)
    b = bytes([fcf & 0xFF, fcf >> 8]) + (b"" if seqsup else bytes([seq]))
    b += (dpan.to_bytes(2, "little") if dpan is not None else b"") + dst
    b += (span.to_bytes(2, "little") if span is not None else b"") + src
    return b + b"payload"


def test_ack_filter():
    assert run_ack_filter(ack_data_frame(7, 0x1234, 0xBEEF)) == {"ack": 1, "seq": 7}
    assert run_ack_filter(ack_data_frame(8, 0x1234, 0x0011223344556677, ext=True)) == {"ack": 1, "seq": 8}
    assert run_ack_filter(ack_data_frame(9, 0x1234, 0xBEEF), crc_ok=0)["ack"] == 0
    assert run_ack_filter(ack_data_frame(9, 0x1234, 0xBEEF, ar=False))["ack"] == 0
    assert run_ack_filter(ack_data_frame(9, 0x1234, 0xBEEE))["ack"] == 0
    assert run_ack_filter(ack_data_frame(9, 0x4321, 0xBEEF))["ack"] == 0
    assert run_ack_filter(ack_data_frame(9, 0xFFFF, 0xBEEF))["ack"] == 1          # broadcast PAN, our address
    assert run_ack_filter(ack_data_frame(9, 0x1234, 0xFFFF))["ack"] == 0          # broadcast address: no ACK
    assert run_ack_filter(ack_data_frame(9, 0x1234, 0x0011223344556678, ext=True))["ack"] == 0
    assert run_ack_filter(bytes([0x02, 0x00, 5]))["ack"] == 0                    # an ACK frame itself
    assert run_ack_filter(ack_data_frame(9, 0x1234, 0xBEEF)[:6])["ack"] == 0     # cut inside the address


def test_ack_filter_frame_version_2_layouts():
    """Frame version 2: no destination PAN, and sequence number suppression, as Table 7-2 lays them out."""
    ours = (0x0011223344556677).to_bytes(8, "little"); other = (0x0011223344556678).to_bytes(8, "little")
    peer = bytes(range(8)); short = (0xBEEF).to_bytes(2, "little")
    # both extended, PAN ID compression: no PAN at all; destination at byte 3
    assert run_ack_filter(frame_v2(4, 3, 3, 1, dst=ours, src=peer)) == {"ack": 1, "seq": 4}
    assert run_ack_filter(frame_v2(4, 3, 3, 1, dst=other, src=peer))["ack"] == 0
    # both extended, no compression: destination PAN only
    assert run_ack_filter(frame_v2(5, 3, 3, 0, dpan=0x1234, dst=ours, src=peer))["ack"] == 1
    assert run_ack_filter(frame_v2(5, 3, 3, 0, dpan=0x4321, dst=ours, src=peer))["ack"] == 0
    # short destination + extended source, compression: destination PAN present as in 2006
    assert run_ack_filter(frame_v2(6, 2, 3, 1, dpan=0x1234, dst=short, src=peer)) == {"ack": 1, "seq": 6}
    # destination only, compression set: no PAN
    assert run_ack_filter(frame_v2(7, 2, 0, 1, dst=short)) == {"ack": 1, "seq": 7}
    # sequence number suppressed: everything one byte earlier; seq reads 0
    assert run_ack_filter(frame_v2(8, 2, 3, 1, seqsup=True, dpan=0x1234, dst=short, src=peer)) == {"ack": 1, "seq": 0}
    assert run_ack_filter(frame_v2(8, 3, 3, 1, seqsup=True, dst=ours, src=peer))["ack"] == 1
    assert run_ack_filter(frame_v2(8, 3, 3, 1, seqsup=True, dst=other, src=peer))["ack"] == 0
    # FC bit 8 on a 2006 frame is reserved, not suppression: the 2006 layout still applies
    f = bytearray(ack_data_frame(9, 0x1234, 0xBEEF)); f[1] |= 0x01
    assert run_ack_filter(bytes(f)) == {"ack": 1, "seq": 9}


# ---- AckFilterBank: the filter for a folded receiver bank ------------------------------------------------------------

def _ack_frames(rng, n, pan, short, ext):
    """Headers that exercise AckFilter: random frame control (all versions, address modes, compression, seq
    suppression), destination PAN ours / broadcast / other, destination address ours / broadcast / other."""
    out = []
    for _ in range(n):
        fc = int(rng.integers(0, 1 << 16))
        if rng.random() < 0.6:
            fc = (fc & ~0x7) | int(rng.choice([1, 3]))            # data / command mostly
        if rng.random() < 0.7:
            fc |= 1 << 5                                          # AR
        b = bytearray(fc.to_bytes(2, "little"))
        if not ((fc >> 12) & 3 == 2 and fc & (1 << 8)):
            b.append(int(rng.integers(256)))
        b += int(rng.choice([pan, pan, 0xFFFF, int(rng.integers(1 << 16))])).to_bytes(2, "little")
        dmode = (fc >> 10) & 3
        if dmode == 3:
            b += int(rng.choice([ext, ext, int(rng.integers(1 << 63))])).to_bytes(8, "little")
        else:
            b += int(rng.choice([short, short, 0xFFFF, int(rng.integers(1 << 16))])).to_bytes(2, "little")
        b += bytes(int(v) for v in rng.integers(0, 256, int(rng.integers(0, 14))))
        out.append(bytes(b[:int(rng.integers(1, len(b) + 1))]) if rng.random() < 0.3 else bytes(b))
    return out


def test_ackfilterbank_matches_one_ackfilter_per_slot():
    """AckFilterBank(5) against five AckFilter, each behind a ResetInserter on its clear bit: the same tagged
    events (one main-lane event per clock, each slot's eof on its own lane one clock after its last byte, random CRC
    verdicts and enables, random clears mid-frame). In the clock of every eof the bank's ack / seq / ack_req equal
    that slot's AckFilter's, and the bank never acks without an eof."""
    import numpy as np
    from amaranth import Module, ResetInserter
    from amaranth.sim import Simulator
    from amaranth_zigbee.mac import AckFilterBank
    rng = np.random.default_rng(5)
    N, PAN, SHORT, EXT = 5, 0x1234, 0xBEEF, 0x0102030405060708
    m = Module()
    m.submodules.bank = bank = AckFilterBank(N)
    refs = []
    for s in range(N):
        af = AckFilter()
        m.submodules[f"ref{s}"] = ResetInserter(bank.clear[s])(af)
        m.d.comb += [af.sof.eq(bank.m_sof & (bank.m_slot == s)), af.stb.eq(bank.m_stb & (bank.m_slot == s)),
                     af.data.eq(bank.m_data), af.eof.eq(bank.e_eof & (bank.e_slot == s)), af.crc_ok.eq(bank.e_crc_ok),
                     af.enable.eq(bank.e_enable), af.pan.eq(bank.pan), af.short.eq(bank.short), af.ext.eq(bank.ext)]
        refs.append(af)
    T = 40000
    plan = [[] for _ in range(N)]
    for s in range(N):
        t = int(rng.integers(0, 40))
        for f in _ack_frames(rng, 2000, PAN, SHORT, EXT):
            if t >= T:
                break
            plan[s].append((t, "sof", 0))
            for k, byte in enumerate(f):
                t += int(rng.integers(3, 12))
                plan[s].append((t, "stb", byte, k == len(f) - 1))
            t += int(rng.integers(5, 120))
    bad, n_ack = [], [0]

    async def bench(ctx):
        ctx.set(bank.pan, PAN); ctx.set(bank.short, SHORT); ctx.set(bank.ext, EXT)
        heads, last, eof_next = [0] * N, [-10] * N, None
        for clk in range(T):
            ctx.set(bank.m_sof, 0); ctx.set(bank.m_stb, 0); ctx.set(bank.e_eof, 0)
            if eof_next is not None:
                ctx.set(bank.e_slot, eof_next); ctx.set(bank.e_eof, 1)
                ctx.set(bank.e_crc_ok, int(rng.random() < 0.8)); ctx.set(bank.e_enable, int(rng.random() < 0.8))
            e_now, eof_next = eof_next, None
            ready = [s for s in range(N) if heads[s] < len(plan[s]) and plan[s][heads[s]][0] <= clk
                     and clk - last[s] >= 3 and s != e_now]
            if ready:
                s = ready[int(rng.integers(len(ready)))]
                ev = plan[s][heads[s]]; heads[s] += 1; last[s] = clk
                ctx.set(bank.m_slot, s); ctx.set(bank.m_data, ev[2] if ev[1] == "stb" else int(rng.integers(256)))
                ctx.set(bank.m_sof, ev[1] == "sof"); ctx.set(bank.m_stb, ev[1] == "stb")
                if ev[1] == "stb" and ev[3]:
                    eof_next = s
            clr = 0
            for s in range(N):
                if rng.random() < 0.002:
                    clr |= 1 << s
            ctx.set(bank.clear, clr)
            if e_now is not None:
                r = refs[e_now]
                got = (ctx.get(bank.ack), ctx.get(bank.seq), ctx.get(bank.ack_req))
                want = (ctx.get(r.ack), ctx.get(r.seq), ctx.get(r.ack_req))
                n_ack[0] += want[0]
                if got != want and len(bad) < 10:
                    bad.append((clk, e_now, got, want))
            elif ctx.get(bank.ack) and len(bad) < 10:
                bad.append((clk, "ack without eof"))
            await ctx.tick()

    sim = Simulator(m); sim.add_clock(1 / 120e6); sim.add_testbench(bench); sim.run()
    assert not bad, bad
    assert n_ack[0] > 50, n_ack
