"""ZigbeeRxBank against one ZigbeeRx per bin, on the same bank bus, every event compared.

Each test builds per-bin 10 MS/s streams (frames from the model's channel, noise, silence), plays them on a 12-bin
bus (amaranth_dsp.foldsim: bin b of frame f in clock 12f + b, the zigbee bank's schedule), runs N single-channel
ZigbeeRx and one ZigbeeRxBank side by side, and checks, per bin: the same sof / byte / eof events in the same order
with the same length, rssi, data, crc_ok, ack_req and seq, each a constant number of clocks later than the
reference's (one constant per kind of event, the same for every bin and every frame), and the busy / carrier edges
and energy values likewise. Frames on several bins overlap in time throughout.

The ZigbeeRx simulation is slow (a few thousand clocks per second per receiver), so the bigger random test checks
the bank against model.rx_model (which ZigbeeRx equals bit for bit, tests/test_rx.py) instead, with the sample
index of every decision from the model's trace.
"""
import numpy as np
import pytest
from amaranth import *

from amaranth_ieee802154 import model as M
from amaranth_ieee802154.rx import ZigbeeRx
from amaranth_ieee802154.fold import ZigbeeRxBank, LATENCY, EARLY_CARRIER_LEAD
from amaranth_dsp.foldsim import BankBus, run_bank, compare_events

MB = 12
EVENTS = ("sof", "stb", "eof")
# bank event clock minus the clock of the deciding symbol end's sample on the bus (model_events)
MODEL_LATENCY = {"sof": 606, "stb": 606, "eof": 607}


def bench(streams, refs=None, hold=None, tail=60, levels=False, fold_kw=None):
    """streams: {bin: (i, q)} int arrays (bins without a stream carry zeros). refs: bins that get a ZigbeeRx
    (default: every bin with a stream; None of them when refs=()). hold: optional {bin: (first_frame, last_frame)}
    held on the bank. levels: also record busy / carrier edges and energy changes. fold_kw: ZigbeeRxBank options.
    Returns (ref events, bank events) per bin, indices in clocks."""
    refs = sorted(streams) if refs is None else list(refs)
    n = max(len(i) for i, _ in streams.values())
    frames = np.zeros((n, MB), complex)
    for b, (i, q) in streams.items():
        frames[:len(i), b] = np.asarray(i) + 1j * np.asarray(q)
    bus = BankBus(MB)
    top = Module()
    fold = ZigbeeRxBank(MB, **(fold_kw or {}))
    top.submodules.fold = fold
    rx = {}
    for b in refs:
        r = ZigbeeRx()
        rx[b] = r
        top.submodules[f"ref{b}"] = r
        top.d.comb += [r.i_in.eq(bus.i), r.q_in.eq(bus.q), r.stb_in.eq(bus.sel[b])]
    top.d.comb += [fold.i_in.eq(bus.i), fold.q_in.eq(bus.q), fold.stb_in.eq(bus.stb), fold.bin_in.eq(bus.bin)]
    unused = sum(1 << b for b in range(MB) if b not in streams)
    hold_sig = Signal(MB)
    top.d.comb += fold.hold.eq(C(unused, MB) | hold_sig)

    ref_ev = {b: [] for b in refs}
    fold_ev = {b: [] for b in range(MB)}

    def ref_watch(b, r):
        async def w(ctx, clock):
            last = [0, 0, 0]
            async for vals in ctx.tick().sample(r.sof, r.stb, r.eof, r.length, r.rssi, r.data, r.crc_ok, r.ack_req,
                                                r.seq, r.busy, r.carrier, r.energy):
                sof, stb, eof, ln, rssi, data, ok, ar, seq, busy, car, en = vals[2:]
                ni = clock()
                if sof: ref_ev[b].append((ni, "sof", (ln, rssi)))
                if stb: ref_ev[b].append((ni, "stb", data))
                if eof: ref_ev[b].append((ni, "eof", (ok, ar, seq)))
                if levels:
                    for k, (name, val) in enumerate((("busy", busy), ("carrier", car), ("energy", en))):
                        if val != last[k]:
                            ref_ev[b].append((ni, name, val))
                            last[k] = val
        return w

    async def fold_watch(ctx, clock):
        last = {b: [0, 0, 0] for b in range(MB)}
        sigs = [fold.tag, fold.sof, fold.stb, fold.length, fold.rssi, fold.data,
                fold.eof_tag, fold.eof, fold.crc_ok, fold.ack_req, fold.seq, fold.busy, fold.carrier, fold.energy]
        async for vals in ctx.tick().sample(*sigs):
            tag, sof, stb, ln, rssi, data, etag, eof, ok, ar, seq, busy, car, en = vals[2:]
            ni = clock()
            assert sof + stb <= 1, "one event per record"
            if sof: fold_ev[tag].append((ni, "sof", (ln, rssi)))
            if stb: fold_ev[tag].append((ni, "stb", data))
            if eof: fold_ev[etag].append((ni, "eof", (ok, ar, seq)))
            if levels:
                for b in range(MB):
                    for k, (name, val) in enumerate((("busy", (busy >> b) & 1), ("carrier", (car >> b) & 1),
                                                     ("energy", en[b]))):
                        if val != last[b][k]:
                            fold_ev[b].append((ni, name, val))
                            last[b][k] = val

    async def hold_proc(ctx, clock):
        if not hold:
            return
        async for _ in ctx.tick():
            f = clock() // MB
            ctx.set(hold_sig, sum(1 << b for b, (a, z) in hold.items() if a <= f <= z))

    run_bank(top, bus, frames, [fold_watch, hold_proc] + [ref_watch(b, r) for b, r in rx.items()], tail_frames=tail)
    return ref_ev, fold_ev


def split(ev):
    """{bin: events} -> {(bin, group): events}: the frame events (sof / stb / eof, in order) as one stream, and each
    level (busy, carrier, energy) as its own, since each kind has its own constant latency."""
    out = {}
    for b, es in ev.items():
        out[(b, "frame")] = [e for e in es if e[1] in EVENTS]
        for k in ("busy", "carrier", "energy"):
            # busy and carrier: rising and falling edges are separate kinds (a rise can come from the search, a
            # fall from a symbol decision, and those two latencies differ by a clock)
            ls = [(n, k if k == "energy" else f"{k}_{'up' if p else 'down'}", p) for n, kk, p in es if kk == k]
            if ls:
                out[(b, k)] = ls
    return out


def check(ref_ev, fold_ev, offsets=None):
    """Per bin with a reference: kinds and payloads one for one, one constant clock offset per kind (LATENCY unless
    given). Bins without a reference must be silent (no frame events)."""
    for b, ev in fold_ev.items():
        if b not in ref_ev:
            assert [e for e in ev if e[1] in EVENTS] == [], (b, ev)
    r = split(ref_ev)
    f = split({b: fold_ev[b] for b in ref_ev})
    for key in r:
        f.setdefault(key, [])
    return compare_events(r, f, offsets=(LATENCY or None) if offsets is None else offsets)


def frame_stream(rng, psdus, n=None, dbfs=None, ecn0=None, cfo=None, ppm=None, gap=(150, 400), lead=None):
    """Several frames on one bin, as int 10 MS/s I/Q, padded (or cut) to n samples."""
    i, q, _ = M.make_rx_samples(rng, [M.ppdu(p) for p in psdus],
                                gap_before=int(rng.integers(20, 400)) if lead is None else lead,
                                gap_after=int(rng.integers(*gap)),
                                cfo=float(rng.uniform(-200e3, 200e3)) if cfo is None else cfo,
                                ppm=float(rng.uniform(-80, 80)) if ppm is None else ppm,
                                dbfs=float(rng.uniform(-30, -4)) if dbfs is None else dbfs,
                                ecn0_db=float(rng.uniform(8, 20)) if ecn0 is None else ecn0)
    if n is not None:
        i = np.concatenate([i, np.zeros(max(0, n - len(i)), np.int64)])[:n]
        q = np.concatenate([q, np.zeros(max(0, n - len(q)), np.int64)])[:n]
    return i, q


def model_events(i, q, b, base=0):
    """rx_model's events for bin b as (clock, kind, payload), clock = the clock in which the deciding symbol end's
    sample (index t + base) is on the bus, t * MB + b: the bank decides every symbol a fixed number of visits after
    its end, so its clocks differ from these by one constant per kind (MODEL_LATENCY)."""
    trace = []
    ev = M.rx_model(i, q, trace)
    dec = [t for t in trace if t[1] != "acq"]
    # each event comes from a decision: sof from a phr1 decision, bytes from d1, eof from the d1 that completes it
    # (or a zero-length phr1); walk the two lists together
    out = []
    k = 0
    for t in dec:
        st = t[1]
        c = (t[0] + base) * MB + b
        if st == "phr1":
            e = ev[k]; assert e[0] == "sof"
            out.append((c, "sof", (e[1], e[2]))); k += 1
            if e[1] == 0:
                e = ev[k]; out.append((c, "eof", tuple(e[1:]))); k += 1
        elif st == "d1":
            e = ev[k]; assert e[0] == "byte"
            out.append((c, "stb", e[1])); k += 1
            if k < len(ev) and ev[k][0] == "eof":
                e = ev[k]; out.append((c, "eof", tuple(e[1:]))); k += 1
    assert k == len(ev)
    return out


def test_one_bin_equals_zigbeerx():
    """One bin, two frames with an ACK request, noise acquisitions in between: events and levels, clock for clock up
    to the constant latency."""
    rng = np.random.default_rng(1)
    psdus = [M.make_psdu(rng, 5, ack_req=1, seq=0x5A), M.make_psdu(rng, 7, ack_req=0, seq=3)]
    s = frame_stream(rng, psdus, dbfs=-12, ecn0=14, lead=300, gap=(200, 201))
    ref, fold = bench({7: s}, levels=True)
    off = check(ref, fold)
    good = [e for e in ref[7] if e[1] == "eof" and e[2][0]]
    assert len(good) == 2, ref[7]
    compare_events({7: model_events(*s, 7)}, {7: [e for e in fold[7] if e[1] in EVENTS]}, offsets=MODEL_LATENCY)


def noise_with_acquisitions(rng, n, dbfs=-12):
    """Noise that does trigger the search (so the search -> sync -> abort -> resume path runs), as test_rx picks it."""
    for _ in range(50):
        i, q = M.noise_only(rng, n, dbfs=dbfs)
        trace = []
        M.rx_model(i, q, trace)
        if sum(t[1] == "acq" for t in trace) >= 2:
            return i, q
    raise AssertionError("no acquisition found in noise")


def test_overlapping_frames_on_several_bins():
    """Four bins with a ZigbeeRx each: frames overlapping across bins (one cut by a bad CRC, one a minimal 5-byte ACK
    frame), a noise bin whose noise acquires and aborts, the rest held. Every event against the references."""
    rng = np.random.default_rng(2)
    n = 6000
    bad = bytearray(M.make_psdu(rng, 6)); bad[3] ^= 0x10
    streams = {
        0: frame_stream(rng, [M.make_psdu(rng, 5, ack_req=1, seq=1)], n=n, lead=100),
        3: frame_stream(rng, [bytes(bad)], n=n, lead=180),
        7: frame_stream(rng, [M.make_psdu(rng, 6, ack_req=1, seq=0xA5)], n=n, lead=40),
        11: noise_with_acquisitions(rng, n),
    }
    ref, fold = bench(streams)
    check(ref, fold)
    eofs = [e[2] for b in ref for e in ref[b] if e[1] == "eof"]
    assert sum(1 for e in eofs if e[0]) == 2 and any(not e[0] for e in eofs), eofs
    assert any(e[1] == "sof" for e in ref[7])


def test_hold_clears_the_bin_and_it_restarts_like_a_fresh_zigbeerx():
    """A bin held in the middle of a frame (from frame 1500 to 2999), then released before a second frame: from the
    release on its events equal rx_model's on the samples after the release (a fresh ZigbeeRx). Another bin decodes
    through it all."""
    rng = np.random.default_rng(3)
    n = 11000
    a = frame_stream(rng, [M.make_psdu(rng, 6, seq=7), M.make_psdu(rng, 6, seq=8)], n=n, lead=200, gap=(2000, 2001),
                     ecn0=16, dbfs=-10)
    other = frame_stream(rng, [M.make_psdu(rng, 5, seq=9), M.make_psdu(rng, 5, seq=10)], n=n, lead=900, ecn0=16)
    rel = 3000
    _, fold = bench({4: a, 9: other}, refs=(), hold={4: (1500, rel - 1)})
    late = [e for e in fold[4] if e[0] >= MB * rel and e[1] in EVENTS]
    early = [e for e in fold[4] if e[0] < MB * 1500 + 600 and e[1] in EVENTS]
    ref_late = model_events(a[0][rel:], a[1][rel:], 4, base=rel)
    assert any(e[1] == "eof" and e[2][0] for e in ref_late), ref_late          # the second frame decodes
    assert not any(e[1] == "eof" for e in early), early                           # the first was cut by the hold
    compare_events({4: ref_late, 9: model_events(*other, 9)},
                   {4: late, 9: [e for e in fold[9] if e[1] in EVENTS]}, offsets=MODEL_LATENCY)


@pytest.mark.slow
def test_random_traffic_on_every_bin():
    """The 11 bins of the 802.15.4 bank at once (bin 6 unused, as in ChannelBank("zigbee")): random frames, levels,
    CFOs, clock errors and noise, frames overlapping on every bin, against rx_model per bin."""
    rng = np.random.default_rng(4)
    n = 16000
    streams = {}
    for b in [7, 8, 9, 10, 11, 0, 1, 2, 3, 4, 5]:
        if b in (2, 9):
            streams[b] = noise_with_acquisitions(rng, n, dbfs=float(rng.uniform(-20, -6)))
            continue
        k = int(rng.integers(1, 4))
        psdus = [M.make_psdu(rng, int(rng.integers(5, 14)), ack_req=int(rng.integers(0, 2))) for _ in range(k)]
        streams[b] = frame_stream(rng, psdus, n=n, ecn0=float(rng.uniform(4, 20)), gap=(100, 900))
    _, fold = bench(streams, refs=())
    ref = {b: model_events(*s, b) for b, s in streams.items()}
    compare_events(ref, {b: [e for e in fold[b] if e[1] in EVENTS] for b in streams}, offsets=MODEL_LATENCY)
    for b in range(MB):
        if b not in streams:
            assert fold[b] == [], (b, fold[b])
    good = sum(1 for b in ref for e in ref[b] if e[1] == "eof" and e[2][0])
    nev = sum(len(v) for v in ref.values())
    print(f"{nev} events, {good} good frames on {len(ref)} bins")
    assert good >= 10, good


def _edges(ev, kind):
    """(clock, up) edges of level `kind` from a bench event list."""
    return [(c, v) for c, k, v in ev if k == kind]


@pytest.mark.parametrize("early", [False, True])
def test_early_carrier_rises_with_zigbeerx(early):
    """Carrier-sense CCA reads `carrier`. On the plain bank it rises LATENCY["carrier_up"] (4.42 us) after a
    ZigbeeRx's; with early_carrier it rises EARLY_CARRIER_LEAD clocks BEFORE it, at every frame. Everything else
    (frame events, busy, energy, carrier's fall) is unchanged, and a carrier the bank raises where ZigbeeRx does not
    (the note does not check that symbol 0 is the best of 16) lasts at most the 48 visits to the symbol decision and
    only while busy. One bin with two frames, one bin of noise that acquires and aborts."""
    rng = np.random.default_rng(11)
    n = 7000
    psdus = [M.make_psdu(rng, 5, ack_req=1, seq=0x21), M.make_psdu(rng, 6, seq=0x22)]
    streams = {7: frame_stream(rng, psdus, n=n, dbfs=-14, ecn0=12, lead=300, gap=(400, 401)),
               11: noise_with_acquisitions(rng, n)}
    ref, fold = bench(streams, levels=True, fold_kw={"early_carrier": True} if early else None)
    # everything but carrier exactly as the plain bank (LATENCY)
    r = split(ref); f = split({b: fold[b] for b in ref})
    for key in r:
        f.setdefault(key, [])
    keep = [k for k in r if k[1] != "carrier"]
    compare_events({k: r[k] for k in keep}, {k: f[k] for k in keep}, offsets=LATENCY)
    period = MB * 48 + 60                                    # the 48 visits to the decision, plus the pipeline
    leads = []
    for b in ref:
        rc, fc = _edges(ref[b], "carrier"), _edges(fold[b], "carrier")
        rdown = [c for c, v in rc if not v]
        fdown = [c for c, v in fc if not v]
        # the fall: exactly LATENCY later, one for one where ZigbeeRx had a carrier
        for c in rdown:
            assert c + LATENCY["carrier_down"] in fdown, (b, c, fdown)
        fbusy = _edges(fold[b], "busy")
        for c, v in fc:
            if not v:
                continue
            match = [rcl for rcl, rv in rc if rv and abs(c - rcl) <= LATENCY["carrier_up"] + 100]
            if match:
                leads.append(match[0] - c)
            else:                                            # a bank-only carrier: short, and only while busy
                assert early, (b, c)
                end = min(d for d in fdown if d > c)
                assert end - c <= period, (b, c, end)
                last_busy = [bv for bc, bv in fbusy if bc <= c]
                assert last_busy and last_busy[-1], (b, c)
    sofs = sum(1 for b in ref for e in ref[b] if e[1] == "sof")
    assert sofs == 2 and len(leads) >= 2, (sofs, leads)
    if early:
        assert all(EARLY_CARRIER_LEAD[0] <= x <= EARLY_CARRIER_LEAD[1] for x in leads), leads
    else:
        assert leads == [-LATENCY["carrier_up"]] * len(leads), leads
    print("carrier lead over ZigbeeRx (clocks):", leads)
