# amaranth: UnusedElaboratable=no
# SPDX-License-Identifier: MIT
"""amaranth_ad9361.loseq.LoSeq on the chain it is built for (docs/CONTROL.md section 4): host SPI messages -> LoSeq
(skid, insertion) -> SpiMaster (snoop) -> an AD9361 SPI model on the pins; the host side of the replies is a minimal
consumer that reads each reply's status word and tag, so the tests see what the host would see."""
from amaranth.hdl import ClockDomain, Elaboratable, Module, Signal
from amaranth.sim import Simulator

from amaranth_ad9361 import loseq as L
from amaranth_ad9361.spi import SpiMaster, spi_write, spi_wait
from spimodel import Ad9361SpiModel

HOME_MHZ = 2440
LO_KW = dict(gate_lead=16, settle_log2=8, timeout_log2=14, dwell_unit_log2=8)
SPI_DIV = 3
SRC = 48


class Top(Elaboratable):
    def __init__(self, lo_kw=None):
        self.lo = L.LoSeq(HOME_MHZ, **{**LO_KW, **(lo_kw or {})})
        self.spi = SpiMaster(op_depth=64, snoop=True)
        self.sclk = Signal(); self.mosi = Signal(); self.miso = Signal(); self.sen = Signal(2, init=3)

    def elaborate(self, platform):
        m = Module()
        m.domains.sync = ClockDomain("sync")
        lo, spi = self.lo, self.spi
        m.submodules += [lo, spi]
        m.d.comb += [spi.op_valid.eq(lo.op_valid), spi.op_data.eq(lo.op_data), spi.op_last.eq(lo.op_last),
                     spi.op_tag.eq(lo.op_tag), spi.div.eq(SPI_DIV), spi.miso.eq(self.miso),
                     self.sclk.eq(spi.sclk), self.mosi.eq(spi.mosi), self.sen.eq(spi.sen),
                     lo.s_r_valid.eq(spi.r_valid), lo.s_r_data.eq(spi.r_data), spi.r_idx.eq(lo.s_r_idx),
                     spi.r_done.eq(lo.s_r_done), lo.wr_stb.eq(spi.wr_stb), lo.wr_word.eq(spi.wr_word)]
        return m


def decode_events(words):
    """Event words (source SRC) -> [{kind: go|done|lo, t24, epoch, ...}]."""
    out, t = [], None
    for w in words:
        if (w >> 26) != SRC: continue
        k, pl = (w >> 24) & 3, w & 0xFFFFFF
        if k == 3: t = pl; continue
        if k == 1:
            out.append(dict(kind="go", t24=t, epoch=pl >> 16, row=L.decode_row((pl >> 5) & 0x7FF), cause=pl & 0x1F))
        elif (pl >> 13) & 7 == L.RES_LO:
            out.append(dict(kind="lo", epoch=pl >> 16, mhz=(pl & 0x1FFF) or None)); continue
        else:
            out.append(dict(kind="done", t24=t, epoch=pl >> 16, result=(pl >> 13) & 7, gate=pl & 0x1FFF))
        t = None
    return out


def gd(ev): return [e for e in ev if e["kind"] != "lo"]


def host_setup(port=0x4C, rx_fl=0x01, tx_fl=0x01):
    """What the host does before the sequencer may move: 0x004, and fast-lock mode entered both ways (profile 0)."""
    w = [(0x004, port)]
    if rx_fl is not None: w += [(0x25A, rx_fl)]
    if tx_fl is not None: w += [(0x29A, tx_fl)]
    return w


def run(script, n_tail=2000, lo_kw=None, max_clocks=200000):
    """script steps: ("spi", pairs[, tag]), ("raw", ops[, tag]), ("cmd", word), ("cmdf", fn(clock) -> word),
    ("set", name, v), ("wait", n), ("until", fn(sample) -> bool, limit), ("mark", name).
    Returns (samples per clock, marks, model, replies, events)."""
    top = Top(lo_kw)
    lo, spi = top.lo, top.spi
    model = Ad9361SpiModel()
    sim = Simulator(top)
    sim.add_clock(1e-8)
    log, marks, replies, events = [], {}, [], []
    st = dict(n=0)

    def sample(ctx):
        return dict(t=st["n"], gate=ctx.get(lo.gate), moving=ctx.get(lo.moving), stat=ctx.get(lo.stat),
                    cnt=ctx.get(lo.cnt), busy_wr=ctx.get(spi.busy_wr), cur=ctx.get(spi.cur_word),
                    away=ctx.get(lo.away_hold), band=(ctx.get(lo.band_ovr), ctx.get(lo.band_bits)),
                    lo_ble=ctx.get(lo.lo_ble), freq=ctx.get(lo.freq), aux=ctx.get(lo.aux), rx_mhz=ctx.get(lo.rx_mhz))

    async def send(ctx, ws, tag):
        for i, w in enumerate(ws):
            ctx.set(lo.h_valid, 1); ctx.set(lo.h_data, w); ctx.set(lo.h_last, i == len(ws) - 1); ctx.set(lo.h_tag, tag)
            await ctx.tick()
        ctx.set(lo.h_valid, 0); ctx.set(lo.h_last, 0)

    async def cmd(ctx, w):
        ctx.set(lo.cmd, w); ctx.set(lo.cmd_stb, 1); await ctx.tick(); ctx.set(lo.cmd_stb, 0)

    async def bench(ctx):
        ctx.set(lo.resetb, 1)
        for s in script:
            k = s[0]
            if k == "spi": await send(ctx, [spi_write(r, v) for r, v in s[1]], s[2] if len(s) > 2 else 1)
            elif k == "raw": await send(ctx, s[1], s[2] if len(s) > 2 else 1)
            elif k == "cmd": await cmd(ctx, s[1])
            elif k == "cmdf":
                w = s[1](st["n"]); marks.setdefault("cmdf", []).append((st["n"], w)); await cmd(ctx, w)
            elif k == "set": ctx.set(getattr(lo, s[1]), s[2])
            elif k == "wait":
                for _ in range(s[1]): await ctx.tick()
            elif k == "until":
                n = 0
                while not s[1](log[-1] if log else {}):
                    await ctx.tick(); n += 1
                    assert n < s[2], "timeout waiting at step %r (t=%d)" % (s, st["n"])
            elif k == "mark": marks[s[1]] = st["n"]
        for _ in range(n_tail): await ctx.tick()

    async def chip(ctx):
        sclk_p = 0; sen_p = 1; sh = 0; nr = 0; nf = 0; addr = None; rd = False; regs = model.regs
        while True:
            await ctx.tick()
            st["n"] += 1
            ctx.set(lo.time24, st["n"] & 0xFFFFFF)
            sen = ctx.get(top.sen) & 1; sclk = ctx.get(top.sclk); mosi = ctx.get(top.mosi)
            if sen_p and not sen: sh = 0; nr = 0; nf = 0; rd = False
            if not sen:
                if sclk and not sclk_p:
                    nr += 1
                    if rd and 17 <= nr <= 24: ctx.set(top.miso, (regs.get(addr, 0) >> (24 - nr)) & 1)
                if sclk_p and not sclk:
                    sh = (sh << 1) | mosi; nf += 1
                    if nf == 16: rd = not (sh >> 15) & 1; addr = sh & 0x3FF
            if not sen_p and sen and nf == 24:
                a, v = sh >> 8 & 0x3FF, sh & 0xFF
                if not rd: regs[a] = v
                model.log.append(("r" if rd else "w", a, v, st["n"]))
            sen_p, sclk_p = sen, sclk
            log.append(sample(ctx))
            if st["n"] > max_clocks: raise AssertionError("bench ran past %d clocks" % max_clocks)

    async def arb(ctx):
        while True:
            await ctx.tick()
            if ctx.get(lo.a_r_valid):
                ctx.set(lo.a_r_idx, 0)
                await ctx.tick()
                replies.append(dict(t=st["n"], status=ctx.get(spi.r_data), tag=ctx.get(spi.r_arg)))
                ctx.set(lo.a_r_done, 1); await ctx.tick(); ctx.set(lo.a_r_done, 0)

    async def evs(ctx):
        while True:
            ctx.set(lo.ev_ready, 1)
            await ctx.tick()
            if ctx.get(lo.ev_valid): events.append(ctx.get(lo.ev_word))

    sim.add_testbench(bench)
    for f in (chip, arb, evs): sim.add_testbench(f, background=True)
    sim.run()
    return log, marks, model, replies, decode_events(events)


def writes(model, a=None):
    return [(r, v, t) for k, r, v, t in model.log if k == "w" and (a is None or r == a)]


def ready(s):
    return (s.get("stat", 0) >> 11) & 1 and (s["stat"] >> 15) & 1 and (s["stat"] >> 16) & 1


def released(s): return s.get("gate") == 0 and s.get("stat", 0) >> 17 & 7 == 0


def gated(s): return s.get("gate")


HOME_ROW = L.go_word(rx=0, tx=0, port=L.PORT_B, op=L.OPCODES["home"])
CTL = L.OPCODES["ctl"] << 24


def test_hop_gate_and_dwell_home():
    """Home -> profile 1 both ways + RX port C with a dwell -> back home by the dwell. The gate is up gate_lead clocks
    before our first op is on the wire and stays up through the settle; band bits follow the port; events GO/DONE with
    epochs 1, 2; our SPI replies never reach the host."""
    go = L.go_word(rx=1, tx=1, port=L.PORT_C, hold=True, dwell=40)
    log, marks, model, replies, ev = run([("spi", host_setup()), ("until", ready, 60000), ("cmd", HOME_ROW),
                                          ("mark", "go"), ("cmd", go), ("until", gated, 400), ("until", released, 40000),
                                          ("mark", "rel"), ("until", lambda s: s.get("cnt", 0) & 0xFFFF == 2, 60000),
                                          ("until", released, 40000)])
    go_t, rel_t = marks["go"], marks["rel"]
    assert [v for _, v, _ in writes(model, 0x29A)] == [0x01, 0x21, 0x01]
    assert [v for _, v, _ in writes(model, 0x25A)] == [0x01, 0x21, 0x01]
    assert [v for _, v, _ in writes(model, 0x004)] == [0x4C, 0x70, 0x4C]     # TX B kept, RX C, then RX B
    first_wire = next(s["t"] for s in log if s["t"] > go_t and s["busy_wr"] and (s["cur"] >> 8) & 0x3FF == 0x25A)
    up = next(s["t"] for s in log if s["t"] >= go_t and s["gate"])
    assert first_wire - up >= LO_KW["gate_lead"]
    last_ours = max(t for _, _, t in writes(model, 0x004) if go_t < t < rel_t)
    assert rel_t - last_ours >= (1 << LO_KW["settle_log2"])
    by_t = {s["t"]: s for s in log}
    assert by_t[rel_t + 5]["band"] == (1, 4) and log[-1]["band"] == (1, 2)
    e = gd(ev)
    assert [(x["kind"], x.get("result"), x["epoch"]) for x in e] == [("go", None, 1), ("done", L.RES_OK, 1),
                                                                     ("go", None, 2), ("done", L.RES_OK, 2)]
    assert e[0]["row"] == dict(rx=1, tx=1, port="C", hold=True) and e[2]["cause"] == L.CAUSE_DWELL
    assert all(x["t24"] is not None for x in e) and e[1]["gate"] > 0
    assert [r["tag"] for r in replies] == [1]
    st = L.decode_stat(log[-1]["stat"])
    assert st["at_home"] and not st["gate"] and st["epoch"] == 2 and st["rx_profile"] == 0


def test_refusals_change_nothing():
    """Refused: fast-lock mode not entered (RX / TX), port unknown, nothing to do, home not set, busy. No gate, no
    SPI op, counted, a DONE word with result refused for each."""
    log, marks, model, _, ev = run([("wait", 200), ("mark", "s"),
                                    ("cmd", L.go_word(rx=1)), ("wait", 20),
                                    ("cmd", L.go_word(tx=1)), ("wait", 20),
                                    ("spi", [(0x25A, 0x01)]), ("until", lambda s: (s["stat"] >> 11) & 1, 30000),
                                    ("cmd", L.go_word(rx=1, port=L.PORT_C)), ("wait", 20),
                                    ("cmd", L.go_word()), ("wait", 20),
                                    ("cmd", CTL | L.CTL_HOME), ("wait", 20),
                                    ("cmd", L.go_word(rx=1)), ("cmd", L.go_word(rx=2)),
                                    ("until", gated, 400), ("until", released, 40000)])
    assert [x["result"] for x in gd(ev) if x["kind"] == "done"] == [L.RES_REFUSED] * 6 + [L.RES_OK]
    cnt = log[-1]["cnt"]
    assert (cnt >> 16) & 0xFF == 6 and cnt & 0xFFFF == 1
    assert [v for _, v, _ in writes(model, 0x25A)] == [0x01, 0x21]


def test_reply_timeout_latches_the_gate_until_cleared():
    """A host wait ahead of our ops longer than the timeout: fault, gate stays up until our reply has been taken AND
    CTL [0] clears it; the host's reply arrives as usual."""
    log, marks, model, replies, ev = run([("spi", host_setup()), ("until", ready, 60000),
                                          ("raw", [spi_wait(400)], 7), ("cmd", L.go_word(rx=1)),
                                          ("until", lambda s: s.get("stat", 0) & 4, 40000), ("mark", "f"),
                                          ("wait", 45000), ("mark", "w"), ("cmd", CTL | L.CTL_CLEAR), ("wait", 300)])
    assert all(s["gate"] for s in log if marks["f"] <= s["t"] < marks["w"])
    assert [r["tag"] for r in replies] == [1, 7]
    assert not log[-1]["gate"]
    assert [x["result"] for x in gd(ev) if x["kind"] == "done"] == [L.RES_TIMEOUT]
    assert log[-1]["cnt"] >> 24 == 1 and not log[-1]["stat"] & 4


def test_host_message_racing_our_burst_is_not_split():
    msg = [(0x0A0, k) for k in range(5)]
    log, marks, model, replies, ev = run([("spi", host_setup()), ("until", ready, 60000),
                                          ("cmd", L.go_word(rx=1, tx=1, port=L.PORT_C)),
                                          ("wait", LO_KW["gate_lead"] - 1), ("spi", msg, 5), ("spi", msg, 6),
                                          ("until", gated, 400), ("until", released, 60000), ("wait", 3000)])
    assert [r["tag"] for r in replies] == [1, 5, 6]
    assert [r["status"] & 0xFFFF for r in replies] == [len(host_setup()), 5, 5]
    ws = [(r, v) for k, r, v, t in model.log if k == "w"]
    i = ws.index((0x25A, 0x21))
    assert ws[i:i + 3] == [(0x25A, 0x21), (0x29A, 0x21), (0x004, 0x70)]


def test_watchdog_trip_goes_home_once():
    log, marks, model, _, ev = run([("spi", host_setup()), ("until", ready, 60000), ("cmd", HOME_ROW),
                                    ("cmd", L.go_word(rx=1, tx=1, port=L.PORT_C)), ("until", gated, 400),
                                    ("until", released, 40000), ("set", "wdt_tripped", 1), ("wait", 50),
                                    ("until", gated, 400), ("until", released, 40000), ("wait", 2000)])
    assert [x["cause"] for x in gd(ev) if x["kind"] == "go"] == [L.CAUSE_HOST, L.CAUSE_WDT]
    assert [v for _, v, _ in writes(model, 0x29A)] == [0x01, 0x21, 0x01]
    assert L.decode_stat(log[-1]["stat"])["at_home"]


def test_chip_reset_aborts_and_forgets():
    log, marks, model, _, ev = run([("spi", host_setup()), ("until", ready, 60000),
                                    ("cmd", L.go_word(rx=1, dwell=5000)), ("wait", 4), ("set", "resetb", 0),
                                    ("wait", 50), ("set", "resetb", 1), ("wait", 3000)])
    st = L.decode_stat(log[-1]["stat"])
    assert not st["gate"] and st["at_home"] and not st["home_set"] and not st["rx_ready"] and not st["port_known"]
    assert [x["result"] for x in gd(ev) if x["kind"] == "done"] == [L.RES_ABORT]


def test_foreign_write_hands_the_lo_back_to_the_host():
    log, marks, model, _, ev = run([("spi", host_setup()), ("until", ready, 60000), ("cmd", HOME_ROW),
                                    ("cmd", L.go_word(rx=1, port=L.PORT_C, dwell=4000)), ("until", gated, 400),
                                    ("until", released, 40000), ("wait", 50), ("spi", [(0x004, 0x4C)]), ("wait", 600)])
    st = L.decode_stat(log[-1]["stat"])
    assert st["at_home"] and not st["dwell_running"] and not st["band_override"]


def test_freq_window_shift_and_announcement():
    """FREQ says RX profile 1 holds home + 40 MHz (shift 20). After the move lo_ble = valid | 20, rx_mhz follows, the
    RES_LO word carries the MHz, and with slots_ok a hold row away does not raise away_hold. A profile without FREQ:
    lo_ble 0 (unknown) and away_hold on the hold row. Home again: lo_ble 0x80, rx_mhz = home."""
    log, marks, model, _, ev = run([("spi", host_setup()), ("until", ready, 60000), ("cmd", HOME_ROW),
                                    ("set", "slots_ok", 1), ("cmd", L.freq_word(1, (HOME_MHZ + 40) * 1e6)),
                                    ("cmd", L.go_word(rx=1, hold=True)), ("until", gated, 400),
                                    ("until", released, 40000), ("mark", "a"), ("wait", 600), ("mark", "a2"),
                                    ("cmd", L.go_word(rx=2, hold=True)), ("until", gated, 400),
                                    ("until", released, 40000), ("mark", "b"), ("wait", 600), ("mark", "b2"),
                                    ("cmd", CTL | L.CTL_HOME), ("until", gated, 400), ("until", released, 40000),
                                    ("wait", 600)])
    a = [s for s in log if marks["a"] + 5 < s["t"] < marks["a2"]]
    assert a and all(s["lo_ble"] == 0x80 | 20 and s["rx_mhz"] == HOME_MHZ + 40 and not s["away"] for s in a)
    assert a[-1]["freq"] & 0x1FFF == HOME_MHZ + 40 and a[-1]["freq"] >> 24 == 0b10
    b = [s for s in log if marks["b"] + 5 < s["t"] < marks["b2"]]
    assert b and all(s["lo_ble"] == 0 and s["away"] and s["rx_mhz"] == 0 for s in b)
    assert log[-1]["lo_ble"] == 0x80 and log[-1]["rx_mhz"] == HOME_MHZ
    assert [(x["kind"], x["epoch"], x.get("mhz")) for x in ev] == [
        ("go", 1, None), ("done", 1, None), ("lo", 1, HOME_MHZ + 40), ("go", 2, None), ("done", 2, None),
        ("lo", 2, None), ("go", 3, None), ("done", 3, None), ("lo", 3, HOME_MHZ)]


def test_shift_range_limits_lo_ble():
    log, marks, model, _, ev = run([("spi", host_setup()), ("until", ready, 60000),
                                    ("cmd", L.freq_word(1, (HOME_MHZ + 40) * 1e6)), ("cmd", L.go_word(rx=1)),
                                    ("until", gated, 400), ("until", released, 40000), ("wait", 100)],
                                   lo_kw=dict(shift_range=(-10, 10)))
    assert log[-1]["rx_mhz"] == HOME_MHZ + 40 and log[-1]["lo_ble"] == 0          # shift 20 is outside (-10, 10)


def test_timed_go_starts_at_its_time():
    lead1, lead2 = 4000, 9000
    log, marks, model, _, ev = run([("spi", host_setup()), ("until", ready, 60000), ("mark", "s"),
                                    ("cmdf", lambda n: L.at_word(n + lead1)), ("cmdf", lambda n: L.go_word(rx=1)),
                                    ("cmdf", lambda n: L.at_word(n + lead2)), ("cmdf", lambda n: L.go_word(rx=2)),
                                    ("wait", 20), ("mark", "q"),
                                    ("until", lambda s: s.get("stat", 0) >> 24 == 2, 40000),
                                    ("until", released, 40000), ("wait", 200)])
    (_, w1), _, (_, w2), _ = marks["cmdf"]
    T1, T2 = w1 & 0xFFFFFF, w2 & 0xFFFFFF
    gate_up = [s["t"] for s in log if s["gate"] and s["t"] > marks["s"]]
    assert T1 <= gate_up[0] <= T1 + 4
    second = next(t for t in gate_up if t > T2 - 1)
    assert T2 <= second <= T2 + 4
    q = next(s for s in log if s["t"] == marks["q"])
    assert (q["aux"] >> 13) & 7 == 2
    gos = [x for x in gd(ev) if x["kind"] == "go"]
    assert [x["cause"] for x in gos] == [L.CAUSE_TIMED] * 2 and gos[0]["t24"] >= T1 and gos[1]["t24"] >= T2


def test_hold_timed_keeps_a_due_go_queued():
    """hold_timed high: a timed GO whose time passes stays queued (no gate, no refusal) and starts when the hold falls;
    an immediate GO still runs during the hold."""
    lead = 3000
    log, marks, model, _, ev = run([("spi", host_setup()), ("until", ready, 60000), ("set", "hold_timed", 1),
                                    ("cmdf", lambda n: L.at_word(n + lead)), ("cmd", L.go_word(rx=1)),
                                    ("wait", lead + 2000), ("mark", "held"),
                                    ("cmd", L.go_word(rx=2)), ("until", gated, 400), ("until", released, 40000),
                                    ("wait", 200), ("mark", "rel"), ("set", "hold_timed", 0),
                                    ("until", gated, 400), ("until", released, 40000), ("wait", 100)])
    by_t = {s["t"]: s for s in log}
    assert (by_t[marks["held"]]["aux"] >> 13) & 7 == 1                  # still queued past its time
    gos = [x for x in gd(ev) if x["kind"] == "go"]
    assert [x["cause"] for x in gos] == [L.CAUSE_HOST, L.CAUSE_TIMED]
    assert [x["result"] for x in gd(ev) if x["kind"] == "done"] == [L.RES_OK, L.RES_OK]
    assert gos[1]["t24"] >= marks["rel"] & 0xFFFFFF


def test_timed_go_refusals_and_flush():
    far = 1 << 20
    script = [("spi", host_setup()), ("until", ready, 60000),
              ("cmdf", lambda n: L.at_word(n - 10)), ("cmd", L.go_word(rx=1)), ("wait", 10)]
    for k in range(5):
        script += [("cmdf", lambda n, k=k: L.at_word(n + far + k)), ("cmd", L.go_word(rx=1))]
    script += [("wait", 10), ("mark", "full"), ("cmd", CTL | L.CTL_FLUSH), ("wait", 20), ("mark", "fl"),
               ("cmd", L.go_word(rx=2)), ("until", gated, 400), ("until", released, 40000), ("wait", 100)]
    log, marks, model, _, ev = run(script)
    by_t = {s["t"]: s for s in log}
    assert (by_t[marks["full"]]["aux"] >> 13) & 7 == 4 and (by_t[marks["fl"]]["aux"] >> 13) & 7 == 0
    assert [x["result"] for x in gd(ev) if x["kind"] == "done"] == [L.RES_REFUSED, L.RES_REFUSED, L.RES_OK]
    assert [x["cause"] for x in gd(ev) if x["kind"] == "go"] == [L.CAUSE_HOST]
    assert [v for _, v, _ in writes(model, 0x25A)] == [0x01, 0x41]


def test_epoch_tags_off():
    """epoch_tags=False: AT / FREQ ignored (a GO after AT is immediate), no RES_LO word, lo_ble stays home, freq 0."""
    log, marks, model, _, ev = run([("spi", host_setup()), ("until", ready, 60000),
                                    ("cmd", L.freq_word(1, (HOME_MHZ + 40) * 1e6)),
                                    ("cmdf", lambda n: L.at_word(n + 5000)), ("cmd", L.go_word(rx=1)),
                                    ("until", gated, 400), ("until", released, 40000), ("wait", 100)],
                                   lo_kw=dict(epoch_tags=False))
    assert [x["kind"] for x in ev] == ["go", "done"] and ev[0]["cause"] == L.CAUSE_HOST
    assert log[-1]["lo_ble"] == 0x80 and log[-1]["freq"] == 0


def test_opcodes_and_source_are_parameters():
    top = Top(dict(opcodes=dict(go=0x10, home=0x11, ctl=0x12, at=0x13, freq=0x14), src=5))
    assert (top.lo.op_go, top.lo.op_freq, top.lo.src) == (0x10, 0x14, 5)
