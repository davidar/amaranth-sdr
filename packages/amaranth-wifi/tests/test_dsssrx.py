"""DsssRx (Amaranth, pysim) against the bit-exact model dsss_fixed.DsssRxModel: identical event streams (kind,
sample index, fields) and counters, at 1 and 2 Mbit/s, long and short preamble, CCK header-only, a bad CRC, and a
frame not for us."""
import numpy as np
import pytest
from amaranth.sim import Simulator

from amaranth_wifi import dsss_fixed as D
from amaranth_wifi import dsss_eval as E
from amaranth_wifi.dsssrx import DsssRx

MAC = E.MAC


def run_rx(yr, yi, mac=MAC, gap=6, tail=400, blank_until=-1):
    dut = DsssRx()
    sim = Simulator(dut)
    sim.add_clock(1 / 120e6)
    ev = []

    async def bench(ctx):
        ctx.set(dut.mac, int.from_bytes(mac, "little"))
        k = 0
        n = len(yr)
        total = n + tail
        for s in range(total):
            for c in range(gap):
                if c == 0 and s < n:
                    ctx.set(dut.y_i, int(yr[s])); ctx.set(dut.y_q, int(yi[s])); ctx.set(dut.y_stb, 1)
                    ctx.set(dut.blank, int(s <= blank_until))
                else:
                    ctx.set(dut.y_stb, 0)
                await ctx.tick()
                en = ctx.get(dut.ev_n)
                if ctx.get(dut.rx_start):
                    ev.append(("start", en, ctx.get(dut.rate), "short" if ctx.get(dut.short) else "long",
                               ctx.get(dut.length_us), ctx.get(dut.nbytes), ctx.get(dut.service)))
                if ctx.get(dut.byte_stb):
                    ev.append(("byte", en, ctx.get(dut.byte)))
                if ctx.get(dut.rx_end):
                    ev.append(("end", en, ctx.get(dut.fcs_ok), ctx.get(dut.ra_match), ctx.get(dut.ack), ctx.get(dut.cck),
                               ctx.get(dut.lost)))
                if ctx.get(dut.ack_req):
                    ev.append(("ack", en, ctx.get(dut.ack_ra), ctx.get(dut.ack_dur)))
        cnt = {k: ctx.get(getattr(dut, "cnt_" + k)) for k in D.CNT}
        ev.append(("cnt", cnt))
    sim.add_testbench(bench)
    sim.run()
    return ev


def model_events(yr, yi, mac=MAC, blank_until=-1):  # noqa: D103
    rx = D.DsssRxModel(mac=mac)
    if blank_until >= 0:
        rx.blank(blank_until)
    rx.feed(yr, yi)
    return rx.events + [("cnt", dict(rx.cnt))], rx


def stream(parts, snr=12, seed=3, cfo=20e3):
    """Concatenate PPDUs (60 MS/s complex) with gaps, add noise/CFO, front end -> y at 20 MS/s."""
    rng = np.random.default_rng(seed)
    xs = []
    for x, gap in parts:
        xs += [np.zeros(gap, complex), x]
    x = np.concatenate(xs + [np.zeros(1500, complex)])
    i, q = E.channel(x, snr, rng, cfo, 0, pre=1200, post=600)
    return D.front60(i, q, 0)


def _ppdu(psdu, rate, short=False):
    oi, oq = D.tx_frame(psdu, rate, short)
    return oi + 1j * oq


def _cmp(yr, yi, **kw):
    ref, rx = model_events(yr, yi, **kw)
    got = run_rx(yr, yi, **kw)
    assert got == ref
    return ref, rx


def test_rx_bit_exact_1m_and_2m():
    rng = np.random.default_rng(1)
    p1 = E.data_frame(6, rng)                      # 34-octet data frame to us
    p2 = E.data_frame(10, rng, ra=bytes.fromhex("020000000099"))   # not for us
    yr, yi = stream([(_ppdu(p1, 0), 600), (_ppdu(p2, 1), 900)])
    ref, rx = _cmp(yr, yi)
    ends = [e for e in ref if e[0] == "end"]
    assert len(ends) == 2 and ends[0][2:5] == (1, 1, 1) and ends[1][2:5] == (1, 0, 0)
    assert [e for e in ref if e[0] == "ack"][0][2] == int.from_bytes(E.STA, "little")


def test_rx_bit_exact_short_preamble_and_cck_header():
    rng = np.random.default_rng(2)
    p = E.data_frame(4, rng)
    # a CCK 11 Mbit/s header (rate 0x6E): built from the 1 Mbit/s path with the SIGNAL field patched, payload
    # random DBPSK (the receiver only reads the header)
    pre, hdr, data = D.ppdu_bits(p, 0)
    hdr = D._bits(0x6E, 8) + D._bits(0x04, 8) + D._bits(40, 16)
    hdr = hdr + D.crc16_bits(hdr)
    sc = D.scramble(pre + hdr + list(rng.integers(0, 2, 40)), D.SEED_LONG)
    q = list(np.cumsum(2 * np.array(sc)) % 4)
    oi, oq = D.golden_tx(q)
    yr, yi = stream([(_ppdu(p, 1, short=True), 600), (oi + 1j * oq, 900)], seed=5)
    ref, rx = _cmp(yr, yi)
    starts = [e for e in ref if e[0] == "start"]
    assert [s[3] for s in starts] == ["short", "long"] and starts[1][2] == 3
    assert [e for e in ref if e[0] == "end"][1][5] == 1


def test_rx_bit_exact_bad_header_and_blank():
    rng = np.random.default_rng(4)
    p = E.data_frame(4, rng)
    pre, hdr, data = D.ppdu_bits(p, 0)
    hdr = hdr[:32] + [1 - b for b in hdr[32:48]]  # broken CRC
    sc = D.scramble(pre + hdr + data, D.SEED_LONG)
    oi, oq = D.golden_tx(list(np.cumsum(2 * np.array(sc)) % 4))
    good = _ppdu(p, 0)
    yr, yi = stream([(good, 600), (oi + 1j * oq, 900), (good, 900)], seed=6)
    blank_until = (1200 + 600 + len(good)) // 3 + 60     # the receiver is blanked over the first frame
    ref, rx = _cmp(yr, yi, blank_until=blank_until)
    c = ref[-1][1]
    assert c["hdr_crc"] == 1 and c["fcs_ok"] == 1 and c["frames"] == 1


def test_rx_bit_exact_carrier_lost():
    """A frame cut off mid-PSDU ends with rx_end(lost) at most LOST_N symbols after the carrier goes; the next
    frame, 30 us later, is received."""
    rng = np.random.default_rng(7)
    p = E.data_frame(30, rng)
    x = _ppdu(p, 0)
    cut = x[:60 * (192 + 8 * 20)]                        # header + 20 octets, then silence
    yr, yi = stream([(cut, 600), (_ppdu(E.data_frame(4, rng), 1), 60 * 30)], seed=8, snr=15)
    ref, rx = _cmp(yr, yi)
    ends = [e for e in ref if e[0] == "end"]
    assert [e[6] for e in ends] == [1, 0] and ends[1][2] == 1
    assert ref[-1][1]["lost"] == 1
