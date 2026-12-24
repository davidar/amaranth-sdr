"""DsssRx (Amaranth, pysim) against the bit-exact model dsss_fixed.DsssRxModel: identical event streams (kind,
sample index, fields) and counters, at 1 and 2 Mbit/s, long and short preamble, CCK header-only, a bad CRC, and a
frame not for us; with cck=True also CCK PSDUs at 5.5 and 11 Mbit/s, and cck=False elaborating to the netlist of
the receiver without the option."""
import numpy as np
import pytest
from amaranth.sim import Simulator

from amaranth_wifi import dsss_fixed as D
from amaranth_wifi import dsss_eval as E
from amaranth_wifi.dsssrx import DsssRx

MAC = E.MAC


def run_rx(yr, yi, mac=MAC, gap=6, tail=400, blank_until=-1, cck=False, capture=False):
    dut = DsssRx(cck=cck, capture=capture)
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


def model_events(yr, yi, mac=MAC, blank_until=-1, cck=False, capture=False):  # noqa: D103
    rx = D.DsssRxModel(mac=mac, cck=cck, capture=capture)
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


def _ppdu_any(psdu, rate, short=False, ppm=0):
    return D.tx_frame_any(psdu, rate, short, ppm=ppm)


def test_cck_off_netlist_unchanged():
    """DsssRx(cck=False) is DsssRx(): same RTLIL; cck=True adds the chip engine."""
    from amaranth.back import rtlil
    a = rtlil.convert(DsssRx(), name="dsssrx")
    b = rtlil.convert(DsssRx(cck=False), name="dsssrx")
    assert a == b
    assert "ccorr0" not in a and "ccorr0" in rtlil.convert(DsssRx(cck=True), name="dsssrx")
    assert rtlil.convert(DsssRx(capture=False), name="dsssrx") == a
    assert "capn" not in a and "capn" in rtlil.convert(DsssRx(capture=True), name="dsssrx")


def _overlap(weak, strong, at60, strong_db=10, snr=12, seed=21):
    """A weak PPDU with a stronger one starting at+60 MS/s sample `at60` inside it (both 60 MS/s complex), noise
    relative to the weak one -> y at 20 MS/s."""
    rng = np.random.default_rng(seed)
    x = np.zeros(max(len(weak), at60 + len(strong)) + 1500, complex)
    x[:len(weak)] += weak
    x[at60:at60 + len(strong)] += strong * 10 ** (strong_db / 20)
    p = np.mean(np.abs(weak) ** 2)
    x = np.concatenate([np.zeros(1200, complex), x]) * np.exp(1j * rng.uniform(0, 2 * np.pi))
    sig2 = p / 10 ** (snr / 10) * 60 / 11
    x = x + np.sqrt(sig2 / 2) * (rng.standard_normal(len(x)) + 1j * rng.standard_normal(len(x)))
    i = np.clip(np.round(x.real), -2048, 2047).astype(np.int64)
    q = np.clip(np.round(x.imag), -2048, 2047).astype(np.int64)
    return D.front60(i, q, 0)


@pytest.mark.parametrize("off", (33, 0))
def test_rx_bit_exact_capture(off):
    """capture=True: an ACK that starts 10 dB stronger inside a frame's PSDU, at another timing (off 33 = 11
    samples: the peak rule) or the same one (off 0: the energy rule), ends that frame (lost) and is received (FCS
    good) by the RTL exactly as by the model; without the option it is not."""
    rng = np.random.default_rng(31)
    weak = D.tx_frame_any(E.data_frame(40, rng), 0, scale=120.0)
    ack = D.tx_frame_any(D.ack_psdu(E.MAC, 0), 0, scale=120.0)
    yr, yi = _overlap(weak, ack, 400 * 60 + off)
    ref, rx = _cmp(yr, yi, capture=True)
    ends = [e for e in ref if e[0] == "end"]
    assert [e[2:7] for e in ends] == [(0, 1, 0, 0, 1), (1, 1, 0, 0, 0)]
    assert [f.end_reason for f in rx.frames][:2] == ["capture", "ok"]
    ref0, _ = model_events(yr, yi)
    assert not [e for e in ref0 if e[0] == "end" and e[2]]


@pytest.mark.parametrize("rate,short", ((3, False), (2, True)))
def test_rx_bit_exact_cck_psdu(rate, short):
    """CCK frames decoded (FCS good, ACK to us) identically by the RTL and the model; a Barker frame after them
    still decodes, and the header-only path stays as it was in a build without the option (rx_end cck=1 only
    there)."""
    rng = np.random.default_rng(11 + rate)
    p1 = E.data_frame(8, rng)
    p2 = E.data_frame(4, rng)
    yr, yi = stream([(_ppdu_any(p1, rate, short, ppm=20), 600), (_ppdu(p2, 1), 900)], seed=12, snr=14)
    ref, rx = _cmp(yr, yi, cck=True)
    ends = [e for e in ref if e[0] == "end"]
    assert len(ends) == 2 and all(e[2:6] == (1, 1, 1, 0) for e in ends)
    assert sum(1 for e in ref if e[0] == "byte") == len(p1) + len(p2)


def test_rx_bit_exact_cck_blank():
    """A CCK frame whose samples fall under blank ends without bytes after the blank point, as in the model."""
    rng = np.random.default_rng(21)
    p = E.data_frame(8, rng)
    x = _ppdu_any(p, 3)
    yr, yi = stream([(x, 600), (_ppdu(E.data_frame(4, rng), 0), 900)], seed=22, snr=14)
    blank_until = (1200 + 600) // 3 + (192 + 10) * 20      # the blank reaches into the CCK PSDU
    ref, rx = _cmp(yr, yi, blank_until=blank_until, cck=True)
    assert ref[-1][1]["fcs_ok"] == 1
