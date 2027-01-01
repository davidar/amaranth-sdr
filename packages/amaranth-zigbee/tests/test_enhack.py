"""EnhAck and CslSchedule in Amaranth simulation against enhack_model: the ACK's bytes for secured and unsecured
frames, short and extended sources, the PAN cases, per-peer IE bytes with RSSI look-ups, the CSL IE with the phase
for the real grant time, the MIC against an independent AES-CCM, every refusal, and the session's endings."""
import pytest
from amaranth import *
from amaranth.sim import Simulator

from amaranth_zigbee import enhack_model as M
from amaranth_zigbee.enhack import EnhAck, CslSchedule, ENH_NAMES

EXT = 0x0211223344556677          # our extended address (as printed); the frame carries it little-endian
PAN = 0xFACE
KEY = bytes(range(0x40, 0x50))
KEY_PREV = bytes(range(0x60, 0x70))
UNIT = 9600                       # samples per CSL unit at 60 MS/s
MHR_OFFSET = 9700                 # grant -> first MHR symbol, an arbitrary transmitter


def fc(ftype, sec=0, fp=0, ar=1, comp=0, seqsup=0, iep=0, dmode=2, ver=2, smode=3):
    return (ftype | sec << 3 | fp << 4 | ar << 5 | comp << 6 | seqsup << 8 | iep << 9 | dmode << 10 | ver << 12
            | smode << 14).to_bytes(2, "little")


def frame(seq=0x33, ftype=1, sec=True, smode=3, src=0xA1B2C3D4E5F60718, comp=1, ver=2, seqsup=0, level=5, kim=1,
          kix=2, dmode=2, dst=0x0001, span=None, payload=b"hello"):
    """A frame to us (PAN, short 0x0001 or our extended address)."""
    h = fc(ftype, sec=int(sec), comp=comp, seqsup=seqsup, dmode=dmode, ver=ver, smode=smode)
    h += b"" if (seqsup and ver == 2) else bytes([seq])
    h += PAN.to_bytes(2, "little")
    h += dst.to_bytes(2, "little") if dmode == 2 else EXT.to_bytes(8, "little")
    if span is not None:
        h += span.to_bytes(2, "little")
    h += src.to_bytes(8 if smode == 3 else 2, "little") if smode >= 2 else b""
    if sec:
        h += bytes([level | kim << 3]) + (0x01020304).to_bytes(4, "little") + bytes([kix])
    return h + payload + b"\x00\x00"                 # FCS bytes: not looked at


class Top(Elaboratable):
    """EnhAck + CslSchedule + the two frame counters a caller keeps."""

    def __init__(self, nz=2, **kw):
        self.e = EnhAck(nz, csl_unit=UNIT, ack_mhr_offset=MHR_OFFSET, **kw)
        self.c = CslSchedule()
        self.fcnt = Signal(32); self.fcnt2 = Signal(32)
        self.before = Signal(26); self.after = Signal(26)

    def elaborate(self, platform):
        m = Module()
        m.submodules.e = e = self.e
        m.submodules.c = c = self.c
        with m.If(e.fcnt_inc): m.d.sync += self.fcnt.eq(self.fcnt + 1)
        with m.If(e.fcnt2_inc): m.d.sync += self.fcnt2.eq(self.fcnt2 + 1)
        m.d.comb += [e.fcnt.eq(self.fcnt), e.fcnt2.eq(self.fcnt2), e.t_next.eq(c.t_next), e.win.eq(c.win),
                     c.t32.eq(e.t32), c.pt.eq(e.period * UNIT), c.before_s.eq(self.before), c.after_s.eq(self.after),
                     c.enable.eq(e.csl_en), e.pt.eq(e.period * UNIT), c.tick.eq(1)]
        return m


class Bench:
    def __init__(self, nz=2, **kw):
        self.top = Top(nz, **kw)
        self.events = []

    def run(self, body):
        top, e = self.top, self.top.e
        sim = Simulator(top)
        sim.add_clock(1e-8)

        async def clock(ctx):                        # t32 advances every clock
            async for _ in ctx.tick():
                ctx.set(e.t32, ctx.get(e.t32) + 1)

        async def events(ctx):
            async for _, _, stb, st, slot, seq, fl, ext, fcnt, kix in ctx.tick().sample(
                    e.ev_stb, e.ev_status, e.ev_slot, e.ev_seq, e.ev_flags, e.ev_ext, e.ev_fcnt, e.ev_kix):
                if stb:
                    self.events.append(dict(status=ENH_NAMES[st], slot=slot, seq=seq, flags=fl,
                                            fcnt=fcnt if ext else None, kix=kix if ext else None))
        sim.add_testbench(clock, background=True)
        sim.add_testbench(events, background=True)
        sim.add_testbench(body)
        sim.run()

    def setup(self, ctx, enh=1, sec=1, csl=0, csl_all=0, period=0, fcnt=0x00ABCDEF, fcnt2=0x100):
        top, e = self.top, self.top.e
        for s, v in ((e.enh_en, enh), (e.sec_en, sec), (e.csl_en, csl), (e.csl_all, csl_all), (e.period, period),
                     (e.ext, EXT), (e.keys[1], int.from_bytes(KEY, "little")), (e.kidx[1], 2),
                     (e.keys[0], int.from_bytes(KEY_PREV, "little")), (e.kidx[0], 1), (e.kval, 0b011),
                     (top.fcnt, fcnt), (top.fcnt2, fcnt2)):
            ctx.set(s, v)

    async def peer(self, ctx, entry, mode, addr, csl=False, blob=b"", patches=()):
        e = self.top.e
        p = list(patches) + [(0, 0)] * (2 - len(patches))
        ctx.set(e.ie_mode[entry], mode); ctx.set(e.ie_addr[entry], addr); ctx.set(e.ie_csl[entry], int(csl))
        ctx.set(e.ie_len[entry], len(blob))
        ctx.set(e.ie_patch[entry], p[0][0] | p[0][1] << 4 | p[1][0] << 8 | p[1][1] << 12)
        for k, v in enumerate(blob):
            ctx.set(e.blob_w_addr, entry * 16 + k); ctx.set(e.blob_w_data, v); ctx.set(e.blob_w_en, 1)
            await ctx.tick()
        ctx.set(e.blob_w_en, 0)

    async def lut(self, ctx, sel, table):
        e = self.top.e
        for k, v in enumerate(table):
            ctx.set(e.lut_w_addr, sel * 256 + k); ctx.set(e.lut_w_data, v); ctx.set(e.lut_w_en, 1)
            await ctx.tick()
        ctx.set(e.lut_w_en, 0)

    async def rx(self, ctx, slot, psdu, rssi=100):
        e = self.top.e
        ctx.set(e.rx_rssi[slot], rssi)
        ctx.set(e.rx_sof, 1 << slot); await ctx.tick(); ctx.set(e.rx_sof, 0)
        for b in psdu:
            ctx.set(e.rx_data[slot], b); ctx.set(e.rx_stb, 1 << slot); await ctx.tick()
            ctx.set(e.rx_stb, 0); await ctx.tick().repeat(3)

    async def ack(self, ctx, slot, psdu, pending=0, rssi=100, go=True, sent=True, wait=700):
        """One frame and its ACK as a caller schedules it. Returns (drop, enh, t32 at the grant, ACK bytes or None)."""
        e = self.top.e
        await self.rx(ctx, slot, psdu, rssi)
        ctx.set(e.ack_slot, slot); ctx.set(e.pending, pending)
        ctx.set(e.ack_start, 1); await ctx.tick(); ctx.set(e.ack_start, 0)
        await ctx.tick().repeat(300)                 # parse + build: well inside a 192 us turnaround at 120 MHz
        drop, enh = ctx.get(e.ack_drop), ctx.get(e.ack_enh)
        t_go = ctx.get(e.t32)
        ctx.set(e.ack_fire, 1); ctx.set(e.ack_go, int(go and enh)); await ctx.tick()
        ctx.set(e.ack_fire, 0); ctx.set(e.ack_go, 0)
        if not enh:
            return drop, enh, t_go, None
        await ctx.tick().repeat(wait)                # CSL phase + MIC
        got = []
        for k in range(ctx.get(e.ack_count)):
            ctx.set(e.ack_rd, k); got.append(ctx.get(e.ack_byte))
        if go and sent:
            ctx.set(e.ack_sent, 1); await ctx.tick(); ctx.set(e.ack_sent, 0)
            await ctx.tick().repeat(5)
        return drop, enh, t_go, bytes(got)


def ref(psdu, fcnt, key, fp=0, csl=None, blob=b""):
    return M.enh_ack(psdu, fp=fp, ext_addr=EXT, fcnt=fcnt, key=key, csl_ie=csl, blob=blob)


def test_ack_bytes_match_the_model():
    b = Bench()
    cases = [
        dict(psdu=frame(), fcnt=0x00ABCDEF, key=KEY),                                     # secured, ext src, comp
        dict(psdu=frame(seq=0x34, sec=False, smode=2, src=0x2A07), fcnt=None, key=None),  # unsecured, short src
        dict(psdu=frame(seq=0x35, comp=0, span=0xBEEF, smode=2, src=0x1234), fcnt=0x00ABCDF0, key=KEY),   # src PAN
        dict(psdu=frame(seq=0x36, kix=1), fcnt=0x100, key=KEY_PREV, fp=1),                # the other key slot, FP
        dict(psdu=frame(seq=0x37, ftype=3, sec=False, payload=b"\x04"), fcnt=None, key=None, fp=1),  # a command
        dict(psdu=frame(seq=0x38, dmode=3, comp=0), fcnt=0x00ABCDF1, key=KEY),            # both extended: one PAN id
    ]
    got = []

    async def body(ctx):
        b.setup(ctx)
        for c in cases:
            got.append(await b.ack(ctx, 0, c["psdu"], pending=c.get("fp", 0)))
    b.run(body)
    for c, (drop, enh, _, ack) in zip(cases, got):
        assert not drop and enh
        want = ref(c["psdu"], c["fcnt"] or 0, c["key"], fp=c.get("fp", 0))
        assert ack == want, (c["psdu"].hex(), ack.hex(), want.hex())
    assert [e["status"] for e in b.events] == ["sent"] * len(cases)
    assert [e["seq"] for e in b.events] == [0x33, 0x34, 0x35, 0x36, 0x37, 0x38]
    assert [e["fcnt"] for e in b.events] == [0x00ABCDEF, None, 0x00ABCDF0, 0x100, None, 0x00ABCDF1]
    assert [e["kix"] for e in b.events] == [2, None, 2, 1, None, 2]
    assert [e["flags"] for e in b.events] == [8, 0, 8, 8 | 2, 2, 8]       # [3] secured, [1] Frame Pending


def test_mic_is_aes_ccm():
    """The MIC against the cryptography package's AES-CCM (M = 4, L = 2, empty payload)."""
    aead = pytest.importorskip("cryptography.hazmat.primitives.ciphers.aead")
    b = Bench()
    out = []

    async def body(ctx):
        b.setup(ctx)
        out.append(await b.ack(ctx, 1, frame(seq=0x51)))
    b.run(body)
    ack = out[0][3]
    assert aead.AESCCM(KEY, tag_length=4).encrypt(M.ccm_nonce(EXT, 0x00ABCDEF), b"", ack[1:-4]) == ack[-4:]


def test_peer_ie_bytes_with_rssi_lookups_and_the_csl_ie():
    b = Bench()
    src = 0xA1B2C3D4E5F60718
    blob = bytes([0x05, 0x10, 0x9B, 0xB8, 0xEA, 0x00, 0xEE, 0xEE])       # a vendor IE with two bytes to fill in
    patches = [(6, 1), (7, 3)]
    luts = {1: [(k * 3) & 0xFF for k in range(256)], 3: [255 - k for k in range(256)]}
    period = 3125                                     # 500 ms
    res = {}

    async def body(ctx):
        c = b.top.c
        b.setup(ctx, csl=1, period=period)
        await b.peer(ctx, 1, 3, src, csl=True, blob=blob, patches=patches)
        for sel, t in luts.items():
            await b.lut(ctx, sel, t)
        ctx.set(c.set_t, ctx.get(b.top.e.t32) + 50_000); ctx.set(c.set_stb, 1); await ctx.tick(); ctx.set(c.set_stb, 0)
        res["first"] = await b.ack(ctx, 0, frame(seq=0x61, src=src), rssi=77)
        res["tn"] = ctx.get(c.t_next)
        res["other"] = await b.ack(ctx, 0, frame(seq=0x62, src=src + 1), rssi=77)   # not a listed peer
    b.run(body)
    _, _, t_go, ack = res["first"]
    sent_blob = M.blob_with_patches(blob, patches, luts, 77)
    wants = [ref(frame(seq=0x61, src=src), 0x00ABCDEF, KEY, blob=sent_blob,
                 csl=(M.csl_phase(t_go + dt + MHR_OFFSET, res["tn"], period, UNIT), period)) for dt in (0, 1)]
    assert ack in wants, (ack.hex(), wants[0].hex())
    assert res["other"][3] == ref(frame(seq=0x62, src=src + 1), 0x00ABCDF0, KEY)    # no CSL IE, no peer bytes
    assert [e["flags"] for e in b.events] == [8 | 4 | 1, 8]


def test_csl_phase_for_sample_times_around_the_ack():
    """Phase = the model's for sample times before, just after and far after the ACK; always above one unit."""
    b = Bench()
    period = 100
    offs = [5_000, 200, 12_000, 95_000, -3_000, 2_000_000]
    got = []

    async def body(ctx):
        c = b.top.c
        b.setup(ctx, sec=0, csl=1, csl_all=1, period=period)
        ctx.set(b.top.after, 20 * 960)
        for k, off in enumerate(offs):
            ctx.set(c.set_t, (ctx.get(b.top.e.t32) + off) & 0xFFFFFFFF); ctx.set(c.set_stb, 1); await ctx.tick()
            ctx.set(c.set_stb, 0)
            r = await b.ack(ctx, 0, frame(seq=k, sec=False, smode=2, src=0x2222))
            got.append((r, ctx.get(c.t_next)))
    b.run(body)
    for (_, _, t_go, ack), tn in got:
        ph = ack[-4] | ack[-3] << 8
        tn = tn - (1 << 32) if tn >= 1 << 31 else tn
        assert ph in [M.csl_phase(t_go + dt + MHR_OFFSET, tn, period, UNIT) for dt in (0, 1)]
        assert 1 < ph <= period


def test_refusals_withhold_the_ack_and_say_why():
    b = Bench()
    cases = [("no_seq", frame(seqsup=1)), ("no_src", frame(smode=0)), ("sec_level", frame(level=6)),
             ("no_key", frame(kix=9))]
    got = []

    async def body(ctx):
        b.setup(ctx)
        for _, p in cases:
            got.append(await b.ack(ctx, 0, p))
        got.append(await b.ack(ctx, 0, frame(ver=1, sec=False)))       # a 2006 frame: not enhanced, not withheld
        ctx.set(b.top.e.sec_en, 0)                                      # secured ACKs off: no ACK to a secured frame
        got.append(await b.ack(ctx, 0, frame()))
    b.run(body)
    assert [(d, e) for d, e, _, _ in got] == [(1, 0)] * 4 + [(0, 0), (1, 0)]
    assert [e["status"] for e in b.events] == ["no_seq", "no_src", "sec_level", "no_key", "no_key"]


def test_frame_pending_eligibility():
    """fp_elig after the parse = the model's rule, for 2015 and 2006 frames, with and without fp_data."""
    b = Bench()
    cases = [(frame(ftype=1, sec=False), 0, 0), (frame(ftype=3, sec=False), 0, 0), (frame(ftype=0, sec=False), 0, 0),
             (frame(ver=1, sec=False), 0, 0), (frame(ver=1, sec=False), 1, 0), (frame(ver=1, sec=False), 0, 1)]
    got = []

    async def body(ctx):
        e = b.top.e
        b.setup(ctx)
        for psdu, dreq, fpd in cases:
            ctx.set(e.fp_data, fpd); ctx.set(e.ack_dreq, dreq)
            await b.ack(ctx, 0, psdu)
            got.append(ctx.get(e.fp_elig))
    b.run(body)
    assert got == [int(M.fp_eligible(M.parse_mhr(p), d, f)) for p, d, f in cases] == [1, 1, 0, 0, 1, 1]


def test_session_endings():
    """An ACK that fired and was not granted waits: the caller giving up ends it LATE; while it waits the next frame
    is refused BUSY, and that frame's fire supersedes it. A newer frame before the fire supersedes a built ACK; a
    chain reset kills one on the air."""
    b = Bench()
    got = []

    async def body(ctx):
        e = b.top.e
        b.setup(ctx, sec=0)
        f = lambda s: frame(seq=s, sec=False)
        await b.ack(ctx, 0, f(1), go=False)                             # fired, not granted
        ctx.set(e.ack_deny, 1); await ctx.tick(); ctx.set(e.ack_deny, 0); await ctx.tick()      # -> late
        await b.ack(ctx, 0, f(2), go=False)                             # fired, not granted, left waiting
        got.append(await b.ack(ctx, 0, f(3)))                           # busy; its fire supersedes 2
        await b.rx(ctx, 0, f(4))                                        # built, then a newer frame takes the timer
        ctx.set(e.ack_slot, 0); ctx.set(e.ack_start, 1); await ctx.tick(); ctx.set(e.ack_start, 0)
        await ctx.tick().repeat(300)
        ctx.set(e.ack_start, 1); await ctx.tick(); ctx.set(e.ack_start, 0)
        await ctx.tick().repeat(300)
        ctx.set(e.ack_fire, 1); ctx.set(e.ack_go, 1); await ctx.tick(); ctx.set(e.ack_fire, 0); ctx.set(e.ack_go, 0)
        await ctx.tick().repeat(50)
        ctx.set(e.kill, 1); await ctx.tick(); ctx.set(e.kill, 0); await ctx.tick().repeat(3)
    b.run(body)
    assert [(e["status"], e["seq"]) for e in b.events] == [("late", 1), ("busy", 3), ("superseded", 2),
                                                           ("superseded", 4), ("killed", 4)]
    assert got[0][:2] == (1, 0)


def test_csl_schedule_and_the_ack_gate():
    b = Bench()
    seen = {}

    async def body(ctx):
        e, c = b.top.e, b.top.c
        b.setup(ctx, enh=0, csl=1, period=2)
        ctx.set(e.gate, 1); ctx.set(b.top.before, 300); ctx.set(b.top.after, 300)
        t0 = ctx.get(e.t32) + 5_000
        ctx.set(c.set_t, t0); ctx.set(c.set_stb, 1); await ctx.tick(); ctx.set(c.set_stb, 0)
        wins, last = [], 0
        for _ in range(3 * 2 * UNIT):
            w = ctx.get(c.win)
            if w != last:
                wins.append((ctx.get(e.t32), w)); last = w
            await ctx.tick()
        seen.update(t0=t0, wins=wins)
        ctx.set(e.rx_sof, 1); await ctx.tick(); ctx.set(e.rx_sof, 0); await ctx.tick()
        seen["outside"] = ctx.get(e.ack_ok)
        while not ctx.get(c.win):
            await ctx.tick()
        ctx.set(e.rx_sof, 1); await ctx.tick(); ctx.set(e.rx_sof, 0); await ctx.tick()
        seen["inside"] = ctx.get(e.ack_ok)
    b.run(body)
    t0, pt = seen["t0"], 2 * UNIT
    opens = [t for t, w in seen["wins"] if w]; closes = [t for t, w in seen["wins"] if not w]
    assert [o - t0 for o in opens] == [-300 + k * pt for k in range(len(opens))] and len(opens) >= 3
    assert [c - t0 for c in closes] == [301 + k * pt for k in range(len(closes))]
    assert seen["outside"] & 1 == 0 and seen["inside"] & 1 == 1


def test_csl_phase_model_is_above_one_unit():
    """Thread 1.4.1 3.2.6.3.5: CslPhase > 1 and <= CslPeriod. A sample 0.6-1.4 units after the MHR rounds to 1 and is
    reported as one period."""
    P, t = 100, 1_000_000
    for frac in (0.6, 1.0, 1.4):
        assert M.csl_phase(t, t + int(frac * UNIT), P, UNIT) == P
    assert M.csl_phase(t, t + int(1.6 * UNIT), P, UNIT) == 2 and M.csl_phase(t, t + int(0.3 * UNIT), P, UNIT) == P
    for d in range(1, P * UNIT + 1, 997):
        assert 1 < M.csl_phase(t, t + d, P, UNIT) <= P
