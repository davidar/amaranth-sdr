"""BleRxBank against one BleRx (or GuardedBleRx) per bin, on the same bank bus, every event compared.

Each test builds per-bin 4 MS/s streams (frames from the model's channel, noise, silence), plays them on a 30-bin bus
(amaranth_dsp.foldsim: bin b of frame f in clock 30f + b), runs N single-channel references and one BleRxBank side
by side, and checks, per bin: the same sof / byte / eof events in the same order, with the same rssi, data, crc_ok
and abort flags, each in the same clock. Frames on several bins overlap in time throughout;
nothing is shared over time in the fold, so nothing may be lost.
"""
import numpy as np
import pytest
from amaranth import *

from amaranth_ble import model as M
from amaranth_ble.rx import BleRx, AA_ADV
from amaranth_ble.guard import GuardedBleRx, adv_len_ok, aux_type_ok
from amaranth_ble.fold import BleRxBank
from amaranth_dsp.foldsim import BankBus, run_bank, compare_events

MB = 30


def bench(streams, cfg, guard=True, aux_only=True, aux_ext=None, max_len=251, hold=None, tail=40):
    """streams: {bin: (i, q)} int arrays (all bins without a stream carry zeros); cfg: {bin: dict(aa, ch, ci, adv)}.
    hold: optional {bin: (first_frame, last_frame)} held on the fold (references get a fresh instance instead: not
    used here). Returns (ref events, fold events) per bin with a reference."""
    n = max(len(i) for i, _ in streams.values())
    frames = np.zeros((n, MB), complex)
    for b, (i, q) in streams.items():
        frames[:len(i), b] = np.asarray(i) + 1j * np.asarray(q)
    bus = BankBus(MB)
    top = Module()
    fold = BleRxBank(MB, guard=guard, aux_only=aux_only, aux_ext=aux_ext)
    top.submodules.fold = fold
    refs = {}
    for b in cfg:
        r = GuardedBleRx(aux_only=aux_only, aux_ext=aux_ext) if guard else BleRx()
        refs[b] = r
        top.submodules[f"ref{b}"] = r
        top.d.comb += [r.i_in.eq(bus.i), r.q_in.eq(bus.q), r.stb_in.eq(bus.sel[b])]
    top.d.comb += [fold.i_in.eq(bus.i), fold.q_in.eq(bus.q), fold.stb_in.eq(bus.stb), fold.bin_in.eq(bus.bin)]
    # configuration lookups: constant tables by bin (what an integrator's LUT RAM would hold)
    get = lambda b, k, dflt: cfg.get(b, {}).get(k, dflt)
    top.d.comb += [
        fold.aa.eq(Array([C(get(b, "aa", AA_ADV), 32) for b in range(MB)])[fold.aa_bin]),
        fold.crc_init.eq(Array([C(get(b, "ci", 0x555555), 24) for b in range(MB)])[fold.cfg_bin]),
        fold.channel_index.eq(Array([C(get(b, "ch", 37), 6) for b in range(MB)])[fold.cfg_bin]),
        fold.adv.eq(Array([C(get(b, "adv", 1), 1) for b in range(MB)])[fold.cfg_bin]),
        fold.max_len.eq(max_len),
    ]
    unused = sum(1 << b for b in range(MB) if b not in streams and b not in cfg)
    hold_sig = Signal(MB)
    top.d.comb += fold.hold.eq(C(unused, MB) | hold_sig)

    ref_ev = {b: [] for b in cfg}
    fold_ev = {b: [] for b in range(MB)}

    async def before(ctx):
        for b, r in refs.items():
            ctx.set(r.access_address, get(b, "aa", AA_ADV)); ctx.set(r.channel_index, get(b, "ch", 37))
            ctx.set(r.crc_init, get(b, "ci", 0x555555))
            if guard:
                ctx.set(r.adv, get(b, "adv", 1)); ctx.set(r.max_len, max_len)
        await ctx.tick().repeat(4)

    def ref_watch(b, r):
        async def w(ctx, clock):
            sigs = [r.sof, r.stb, r.eof, r.data, r.crc_ok, r.rssi] + ([r.aborted, r.aborted_type] if guard else [])
            async for vals in ctx.tick().sample(*sigs):
                sof, stb, eof, data, ok, rssi = vals[2:8]
                ab, abt = (vals[8], vals[9]) if guard else (0, 0)
                ni = clock()
                if sof: ref_ev[b].append((ni, "sof", rssi))
                if stb: ref_ev[b].append((ni, "stb", data))
                if eof: ref_ev[b].append((ni, "eof", (ok, ab, abt)))
        return w

    async def fold_watch(ctx, clock):
        async for vals in ctx.tick().sample(fold.sof_tag, fold.sof, fold.rssi, fold.tag, fold.stb, fold.eof,
                                            fold.data, fold.crc_ok, fold.abort_tag, fold.aborted, fold.aborted_type):
            stag, sof, rssi, tag, stb, eof, data, ok, atag, ab, abt = vals[2:]
            assert stb + eof <= 1, "one event per record and lane"
            ni = clock()
            if sof: fold_ev[stag].append((ni, "sof", rssi))
            if stb: fold_ev[tag].append((ni, "stb", data))
            if eof: fold_ev[tag].append((ni, "eof", (ok, 0, 0)))
            if ab: fold_ev[atag].append((ni, "eof", (0, 1, abt)))

    async def hold_proc(ctx, clock):
        if not hold:
            return
        async for _ in ctx.tick():
            f = clock() // MB
            ctx.set(hold_sig, sum(1 << b for b, (a, z) in hold.items() if a <= f <= z))

    run_bank(top, bus, frames, [fold_watch, hold_proc] + [ref_watch(b, r) for b, r in refs.items()],
             tail_frames=tail, before=before)
    return ref_ev, fold_ev


EXACT = {"sof": 0, "stb": 0, "eof": 0}       # same clock as the reference, every event


def check(ref_ev, fold_ev, guard=True):
    """Compare per bin, clock for clock. Bins without a reference must be silent."""
    for b, ev in fold_ev.items():
        if b not in ref_ev:
            assert ev == [], (b, ev)
    return compare_events(ref_ev, {b: fold_ev[b] for b in ref_ev}, offsets=EXACT)


def frame_stream(rng, pdus, aa=AA_ADV, ch=37, ci=0x555555, gap_us=(30, 200), level=-15, cfo=None, ebn0=20,
                 lead=None, n=None, crc_bad=()):
    """Several frames back to back on one bin, as int16 4 MS/s I/Q, padded to n samples."""
    parts = []
    for k, p in enumerate(pdus):
        crc = None
        if k in crc_bad:
            good = M.crc24_bytes(p, ci)
            crc = bytes([good[0] ^ 0x01]) + good[1:]
        parts.append(M.gfsk(M.frame_bits(p, aa, ch, ci, crc=crc), 60))
        parts.append(np.zeros(int(rng.integers(*gap_us)) * 60, complex))
    x = np.concatenate(parts)
    i, q = M.channel(x, rng, ebn0_db=ebn0, cfo_hz=rng.uniform(-120e3, 120e3) if cfo is None else cfo,
                     level_dbfs=level, lead=int(rng.integers(5, 60)) if lead is None else lead, tail=20)
    if n is not None:
        i = np.concatenate([i, np.zeros(max(0, n - len(i)), np.int64)])[:n]
        q = np.concatenate([q, np.zeros(max(0, n - len(q)), np.int64)])[:n]
    return i, q


def test_plain_fold_equals_blerx_on_overlapping_frames():
    """guard off: BleRxBank = BleRx per bin. Six bins, frames overlapping across bins, two configurations."""
    rng = np.random.default_rng(1)
    cfg = {0: dict(ch=37), 3: dict(aa=0x50654E5D, ch=1, ci=0x6B3C1A), 7: dict(ch=5),
           12: dict(ch=38), 20: dict(aa=0x71764129, ch=18, ci=0x123456), 29: dict(ch=27)}
    streams = {}
    for b, c in cfg.items():
        pdus = [M.make_pdu(rng, int(rng.integers(0, 20))) for _ in range(2)]
        streams[b] = frame_stream(rng, pdus, aa=c.get("aa", AA_ADV), ch=c["ch"], ci=c.get("ci", 0x555555),
                                  level=float(rng.uniform(-30, -6)), n=1800, crc_bad=(1,) if b == 7 else ())
    ref, fold = bench(streams, cfg, guard=False)
    off = check(ref, fold, guard=False)
    good = sum(1 for b in ref for e in ref[b] if e[1] == "eof" and e[2][0])
    assert good >= 8, good                                 # most frames decode (n cuts some last frames short)
    print("offsets", off)


def test_guarded_fold_equals_guarded_blerx():
    """guard on: length rule on advertising bins, data limit, the type rule on data bins left on the advertising AA,
    a data bin following a connection AA (no type rule there), plus noise bins producing false syncs."""
    rng = np.random.default_rng(2)
    conn = 0x50654E5D
    cfg = {0: dict(ch=37, adv=1), 12: dict(ch=38, adv=1), 5: dict(ch=4, adv=0), 9: dict(ch=8, adv=0),
           14: dict(aa=conn, ch=13, ci=0x6B3C1A, adv=0), 22: dict(ch=20, adv=0), 25: dict(ch=23, adv=0)}
    n = 3000
    streams = {
        # advertising: a legal ADV_IND (type 0, 6..37), an illegal length for type 1 (must be 12), legal SCAN_REQ
        0: frame_stream(rng, [M.make_pdu(rng, 8, 0x40), M.make_pdu(rng, 5, 0x01), M.make_pdu(rng, 12, 0x03)],
                        ch=37),
        # advertising: reserved type 9 aborts at the length byte; CONNECT_IND length 34
        12: frame_stream(rng, [M.make_pdu(rng, 10, 0x09), M.make_pdu(rng, 34, 0x05)], ch=38, n=n, gap_us=(20, 40)),
        # data bin on the adv AA: ADV_IND (type 0) -> type abort; AUX_ADV_IND (7) passes; type 2 -> abort
        # (its extended header is empty: AdvMode 0, Extended Header Length 0, so the extended-header rule passes it)
        5: frame_stream(rng, [M.make_pdu(rng, 9, 0x00), bytes([0x07, 9, 0x00]) + bytes(8), M.make_pdu(rng, 4, 0x02)],
                        ch=4),
        # data bin on the adv AA: length 40 > max_len 30 -> length abort (type 7 passes the type rule)
        9: frame_stream(rng, [M.make_pdu(rng, 40, 0x07), M.make_pdu(rng, 3, 0x03)], ch=8),
        # connection AA: type 0 is legal here (no type rule), length 31 > 30 aborts, then a short one
        14: frame_stream(rng, [M.make_pdu(rng, 6, 0x00), M.make_pdu(rng, 31, 0x01), M.make_pdu(rng, 2, 0x0E)],
                         aa=conn, ch=13, ci=0x6B3C1A),
        22: M.noise_only(rng, n, level_dbfs=-8),
        25: M.noise_only(rng, n, level_dbfs=-20),
    }
    ref, fold = bench(streams, cfg, guard=True, max_len=30)
    off = check(ref, fold)
    kinds = [e[2] for b in ref for e in ref[b] if e[1] == "eof"]
    assert any(p[1] and p[2] for p in kinds), "a type abort happened"
    assert any(p[1] and not p[2] for p in kinds), "a length abort happened"
    assert sum(1 for p in kinds if p[0]) >= 5, kinds
    print("offsets", off, "eofs", kinds)


def test_hold_clears_the_bin_and_it_restarts_like_a_fresh_blerx():
    """A bin held for a while (frames arriving during the hold are ignored) then released: from the release on, its
    events equal a fresh BleRx fed only the samples after the release. The other bins run on, unaffected."""
    rng = np.random.default_rng(3)
    n = 1500
    a = frame_stream(rng, [M.make_pdu(rng, 10, 0x40) for _ in range(3)], ch=37, n=n, gap_us=(100, 101), lead=20)
    other = frame_stream(rng, [M.make_pdu(rng, 6, 0x42) for _ in range(3)], ch=38, n=n)
    rel = 700                                              # released at frame 700, held from 400
    _, fold = bench({4: a, 12: other}, {12: dict(ch=38)}, guard=True, hold={4: (400, rel - 1)})
    # reference for bin 4: a fresh BleRx run on the samples from the release on (its index base = rel)
    ref4, _ = bench({4: (a[0][rel:], a[1][rel:])}, {4: dict(ch=37)}, guard=True)
    ref12, _ = bench({12: other}, {12: dict(ch=38)}, guard=True)
    late = [(ni - MB * rel, k, p) for ni, k, p in fold[4] if ni >= MB * rel]
    early = [e for e in fold[4] if e[0] < MB * 400]
    assert late and early, (fold[4])
    compare_events({4: ref4[4], 12: ref12[12]}, {4: late, 12: fold[12]}, offsets=EXACT)


@pytest.mark.slow
def test_random_traffic_on_every_bin():
    """29 bins at once (one bin unused, as in a 30-bin bank serving 29 channels): random frames, levels, CFOs and
    configurations, noise between frames, guard on. Every frame on every bin is compared."""
    rng = np.random.default_rng(4)
    n = 2400
    cfg, streams = {}, {}
    for b in range(MB):
        if b == 29:
            continue
        ch = int(rng.integers(0, 40))
        adv = int(ch >= 37)
        aa = AA_ADV if rng.random() < 0.7 else int(rng.integers(0, 1 << 32))
        ci = 0x555555 if aa == AA_ADV else int(rng.integers(0, 1 << 24))
        cfg[b] = dict(aa=aa, ch=ch, ci=ci, adv=adv)
        hdrs = [int(rng.choice([0x00, 0x40, 0x03, 0x05, 0x07, 0x01, 0x09]))for _ in range(3)]
        pdus = [M.make_pdu(rng, int(rng.integers(0, 40)), h) for h in hdrs]
        streams[b] = frame_stream(rng, pdus, aa=aa, ch=ch, ci=ci, level=float(rng.uniform(-35, -4)),
                                  ebn0=float(rng.uniform(12, 25)), n=n, gap_us=(10, 120))
    ref, fold = bench(streams, cfg, guard=True, max_len=int(rng.integers(20, 252)))
    off = check(ref, fold)
    nev = sum(len(v) for v in ref.values())
    good = sum(1 for b in ref for e in ref[b] if e[1] == "eof" and e[2][0])
    print(f"offsets {off}, {nev} events, {good} good frames on {len(ref)} bins")
    assert good >= 20


def test_guarded_fold_extended_header_rule():
    """The extended-header rule (aux_ext, on by default with aux_only) in the fold against GuardedBleRx: AUX PDUs
    on data bins on the advertising access address cut after octet 1, 2 or 3, PDUs that pass, a connection bin whose
    type-7 header is not checked, an advertising bin with a broken extended header (advertising rule only). Then the
    same streams with aux_ext off on both sides: nothing but the legacy type is cut."""
    from amaranth_ble.guard import aux_ext_ok

    def ext(flags, eh, ad=b"", length=None):
        body = bytes([eh]) + (bytes([flags]) + bytes(range(1, eh)) if eh else b"") + ad
        return bytes([0x07, len(body) if length is None else length]) + body

    rng = np.random.default_rng(6)
    conn = 0x50654E5D
    good = ext(0x18, 6, bytes(12))                    # ADI + AuxPtr in 6 octets
    cut1 = bytes([0x07, 0])
    cut2 = ext(0x00, 30, length=10)
    cut3 = ext(0x30, 5, bytes(8))                     # AuxPtr + SyncInfo do not fit in 5
    rsp = bytes([0x08, 14, 0x0D, 0x03]) + bytes(12)   # AUX_CONNECT_RSP, AdvA + TargetA (14 octets)
    assert [aux_ext_ok(p) for p in (good, cut1, cut2, cut3, rsp)] == [
        (True, None), (False, 1), (False, 2), (False, 3), (True, None)]
    cfg = {2: dict(ch=1, adv=0), 6: dict(ch=6, adv=0), 15: dict(aa=conn, ch=14, ci=0x6B3C1A, adv=0),
           27: dict(ch=39, adv=1)}
    n = 5200                                          # 1.3 ms: bin 2 needs about 1 ms of air
    streams = {
        2: frame_stream(rng, [good, cut1, cut2, rsp], ch=1, n=n, gap_us=(20, 60)),
        6: frame_stream(rng, [cut3, good, M.make_pdu(rng, 6, 0x40)], ch=6, n=n, gap_us=(20, 60)),
        15: frame_stream(rng, [cut3, cut2], aa=conn, ch=14, ci=0x6B3C1A, n=n),
        27: frame_stream(rng, [cut3], ch=39, n=n),
    }
    ref, fold = bench(streams, cfg, guard=True)
    check(ref, fold)
    kinds = {b: [e[2] for e in ref[b] if e[1] == "eof"] for b in ref}
    assert kinds[2] == [(1, 0, 0), (0, 1, 1), (0, 1, 1), (1, 0, 0)], kinds
    assert kinds[6] == [(0, 1, 1), (1, 0, 0), (0, 1, 1)], kinds
    assert kinds[15][0] == (1, 0, 0) and kinds[27] == [(1, 0, 0)], kinds
    ref, fold = bench(streams, cfg, guard=True, aux_ext=False)
    check(ref, fold)
    ends = [e[2] for e in ref[2] if e[1] == "eof"]
    assert len(ends) == 4 and not any(ab for ok, ab, abt in ends), ends   # cut2 now ends on a bad CRC instead
