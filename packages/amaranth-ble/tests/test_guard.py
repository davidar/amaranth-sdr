"""GuardedBleRx: BleRx behind the header rules (guard.py), one channel at a time."""
import numpy as np
import pytest
from amaranth import *
from amaranth.lib import wiring
from amaranth.lib.wiring import In, Out
from amaranth.sim import Simulator

from amaranth_ble import model as M
from amaranth.back import rtlil

from amaranth_ble.guard import (GuardedBleRx, adv_len_ok, aux_type_ok, aux_ext_ok, ext_hdr_need, AUX_TYPES, ADV_LEN,
                                EXT_FIELD_SIZES)


def run(i, q, aa=M.AA_ADV, ch=37, ci=0x555555, adv=1, max_len=251, aux_only=True, aux_ext=None):
    dut = GuardedBleRx(aux_only=aux_only, aux_ext=aux_ext)
    sim = Simulator(dut); sim.add_clock(1 / 120e6)
    frames = []

    async def drive(ctx):
        ctx.set(dut.access_address, aa); ctx.set(dut.channel_index, ch); ctx.set(dut.crc_init, ci)
        ctx.set(dut.adv, adv); ctx.set(dut.max_len, max_len)
        for a, b in zip(i, q):
            ctx.set(dut.i_in, int(a)); ctx.set(dut.q_in, int(b)); ctx.set(dut.stb_in, 1)
            await ctx.tick(); ctx.set(dut.stb_in, 0); await ctx.tick().repeat(29)
        await ctx.tick().repeat(60)

    async def watch(ctx):
        cur = None
        async for v in ctx.tick().sample(dut.sof, dut.stb, dut.data, dut.eof, dut.crc_ok, dut.aborted, dut.aborted_type):
            sof, stb, data, eof, ok, ab, abt = v[2:]
            if sof: cur = bytearray()
            if stb and cur is not None: cur.append(data)
            if eof and cur is not None:
                frames.append((bytes(cur), ok, ab, abt)); cur = None

    sim.add_testbench(drive); sim.add_testbench(watch, background=True); sim.run()
    return frames


def burst(rng, pdu, aa=M.AA_ADV, ch=37, ci=0x555555):
    return M.channel(M.gfsk(M.frame_bits(pdu, aa, ch, ci), 60), rng, ebn0_db=25, cfo_hz=20e3, level_dbfs=-12,
                     lead=40, tail=30)


def test_rules_as_tables():
    assert adv_len_ok(0, 6) and adv_len_ok(0, 37) and not adv_len_ok(0, 38) and not adv_len_ok(0, 5)
    assert adv_len_ok(5, 34) and not adv_len_ok(5, 33) and adv_len_ok(7, 64) and not adv_len_ok(7, 65)
    assert not any(adv_len_ok(t, n) for t in range(8, 16) for n in range(256))
    assert [t for t in range(16) if aux_type_ok(t)] == list(AUX_TYPES) and set(ADV_LEN) == set(range(8))


def test_advertising_length_rule():
    rng = np.random.default_rng(1)
    good = M.make_pdu(rng, 12, 0x03)                       # SCAN_REQ, 12
    bad = M.make_pdu(rng, 13, 0x03)
    assert run(*burst(rng, good)) == [(good, 1, 0, 0)]
    assert run(*burst(rng, bad)) == [(bad[:2], 0, 1, 0)]   # cut after the length byte


@pytest.mark.parametrize("hdr,cut", [(0x00, True), (0x07, False), (0x09, True), (0x03, False)])
def test_type_rule_on_a_data_channel_on_the_advertising_aa(hdr, cut):
    rng = np.random.default_rng(2 + hdr)
    pdu = M.make_pdu(rng, 10, hdr)
    if hdr == 0x07:
        pdu = pdu[:2] + bytes([0]) + pdu[3:]                # AdvMode 0, no extended header: passes aux_ext too
    got = run(*burst(rng, pdu, ch=5), ch=5, adv=0)
    assert got == ([(pdu[:1], 0, 1, 1)] if cut else [(pdu, 1, 0, 0)])


def test_connection_aa_has_only_the_length_rule():
    rng = np.random.default_rng(3)
    aa, ci = 0x50654E5D, 0x6B3C1A
    ok_pdu = M.make_pdu(rng, 10, 0x00)                     # type 0 is legal on a connection
    long_pdu = M.make_pdu(rng, 31, 0x02)
    assert run(*burst(rng, ok_pdu, aa, 5, ci), aa=aa, ch=5, ci=ci, adv=0, max_len=30) == [(ok_pdu, 1, 0, 0)]
    assert run(*burst(rng, long_pdu, aa, 5, ci), aa=aa, ch=5, ci=ci, adv=0, max_len=30) == [(long_pdu[:2], 0, 1, 0)]


# ---- the extended-header rule (aux_ext) -------------------------------------------------------------------------

def ext_pdu(t, eh_len, flags, ad=b"", length=None, mode=0, seed=0):
    """A Common Extended Advertising Payload PDU of type t: header, length, AdvMode | eh_len, flags + random field
    octets (eh_len in all), AdvData. `length` overrides the length octet (to break the rule)."""
    rng = np.random.default_rng(seed + eh_len * 7 + flags)
    eh = (bytes([flags]) + bytes(rng.integers(0, 256, eh_len - 1, dtype=np.uint8).tolist())) if eh_len else b""
    body = bytes([mode << 6 | eh_len]) + eh + ad
    return bytes([t, len(body) if length is None else length]) + body


def bursts(rng, pdus, aa=M.AA_ADV, ch=5, ci=0x555555, gap_us=60):
    """Several frames on one channel, back to back with gaps."""
    parts = []
    for p in pdus:
        parts += [M.gfsk(M.frame_bits(p, aa, ch, ci), 60), np.zeros(gap_us * 60, complex)]
    return M.channel(np.concatenate(parts), rng, ebn0_db=25, cfo_hz=15e3, level_dbfs=-12, lead=40, tail=30)


def test_ext_rule_as_a_table():
    """aux_ext_ok: a receiving link layer's checks before it parses an extended header (length 0; Extended Header
    Length > length - 1; the flagged fields + the flags octet > Extended Header Length); only types 7 and 8."""
    assert EXT_FIELD_SIZES == (6, 6, 1, 2, 3, 18, 1) and ext_hdr_need(0x7F) == 38 and ext_hdr_need(0) == 1
    assert aux_ext_ok(bytes([7, 0])) == (False, 1)
    assert aux_ext_ok(bytes([7, 1, 0x00])) == (True, None)              # Extended Header Length 0 in a 1-octet payload
    assert aux_ext_ok(bytes([7, 1, 0x01])) == (False, 2)                # 1 > 0
    assert aux_ext_ok(bytes([7, 5, 0x44])) == (True, None)              # AdvMode 1, length 4 = 5 - 1: flags next
    assert aux_ext_ok(bytes([7, 5, 0x05])) == (False, 2)
    assert aux_ext_ok(bytes([7, 4, 0x03, 0x18])) == (False, 3)          # flags 1 + ADI 2 + AuxPtr 3 = 6 > 3
    assert aux_ext_ok(bytes([7, 7, 0x06, 0x18])) == (True, None)        # 6 <= 6
    assert aux_ext_ok(bytes([7, 7, 0x05, 0x18])) == (False, 3)
    assert aux_ext_ok(bytes([8, 14, 0x0D, 0x03])) == (True, None)       # AUX_CONNECT_RSP: AdvA + TargetA = 13
    assert aux_ext_ok(bytes([8, 14, 0x0C, 0x03])) == (False, 3)
    assert aux_ext_ok(bytes([7, 40, 0x27, 0x80])) == (True, None)       # flag bit 7 (reserved) is not checked
    assert aux_ext_ok(bytes([3, 0])) == (True, None) and aux_ext_ok(bytes([5, 1, 0x3F])) == (True, None)
    assert aux_ext_ok(bytes([0x47, 0])) == (False, 1)                   # header bits above the type do not matter
    assert aux_ext_ok(bytes([7])) == (True, None) and aux_ext_ok(bytes([7, 9])) == (True, None)


def test_ext_rule_cuts_after_the_failing_octet():
    """A data channel on the advertising access address: AUX PDUs that pass decode; length 0 ends after the length
    octet, an Extended Header Length beyond the payload after octet 2, flags naming more than it after octet 3, each
    a type abort; the next frame decodes. Every frame's fate is the one aux_ext_ok gives. aux_ext off: only the
    legacy type is cut."""
    rng = np.random.default_rng(77)
    good7 = ext_pdu(7, 6, 0x18, ad=bytes(range(20)))                     # ADI + AuxPtr, 20 octets of AdvData
    good8 = ext_pdu(8, 13, 0x03)                                         # AUX_CONNECT_RSP
    good3 = M.make_pdu(rng, 12, 0x43)                                    # AUX_SCAN_REQ: no extended header
    bad_len0 = bytes([7, 0])
    bad_eh = ext_pdu(7, 30, 0x00, length=10)                             # Extended Header Length 30 > 9
    bad_flags = ext_pdu(7, 5, 0x30, ad=bytes(8))                         # 1 + AuxPtr 3 + SyncInfo 18 > 5
    legacy = M.make_pdu(rng, 20, 0x40)
    pdus = [good7, bad_len0, good8, bad_eh, good3, bad_flags, legacy, good7]
    i, q = bursts(rng, pdus)
    want = []
    for p in pdus:
        if not aux_type_ok(p[0]):
            want.append((p[:1], 0, 1, 1))
        else:
            ok, k = aux_ext_ok(p)
            want.append((p[:2 + p[1]], 1, 0, 0) if ok else (p[:k + 1], 0, 1, 1))
    assert [w[1] for w in want] == [1, 0, 1, 0, 1, 0, 0, 1]
    assert run(i, q, ch=5, adv=0) == want                               # aux_ext follows aux_only: on
    old = run(i, q, ch=5, adv=0, aux_ext=False)
    assert [f[2] for f in old] == [0, 0, 0, 0, 0, 0, 1, 0]


def test_ext_rule_not_on_a_connection_or_an_advertising_channel():
    """A connection's access address: LL data PDUs whose header reads type 7 or 8 decode untouched. An advertising
    channel: the advertising rule only (ADV_EXT_IND's 1..64 length), no extended-header check."""
    rng = np.random.default_rng(5)
    aa, ci = 0x50654E5D, 0x6B3C1A
    data = [bytes([0x07, 9, 0x3F]) + bytes(8), bytes([0x08, 3, 0x30, 1, 2])]
    i, q = bursts(rng, data, aa=aa, ch=12, ci=ci)
    assert run(i, q, aa=aa, ch=12, ci=ci, adv=0) == [(p, 1, 0, 0) for p in data]
    bad = ext_pdu(7, 5, 0x30, ad=bytes(8))
    assert not aux_ext_ok(bad)[0]
    i, q = bursts(rng, [bad], ch=37)
    assert run(i, q, ch=37, adv=1) == [(bad, 1, 0, 0)]


def test_ext_option():
    """aux_ext needs aux_only, follows it by default; off builds the receiver without the rule's registers."""
    def il(**kw):
        g = GuardedBleRx(**kw)
        return "\n".join(l for l in rtlil.convert(g).splitlines() if "attribute \\src" not in l)
    assert GuardedBleRx().aux_ext and not GuardedBleRx(aux_only=False).aux_ext
    with pytest.raises(AssertionError):
        GuardedBleRx(aux_only=False, aux_ext=True)
    off, on = il(aux_ext=False), il()
    assert "ehl" not in off and "ehl" in on
    assert il(aux_only=False) != off


# ---- header.py (the rules without Amaranth) and guard_rx (the rules around a BleRx in another component) --------

def test_header_module_needs_no_amaranth():
    """amaranth_ble.header imports nothing from Amaranth (host software uses it); guard re-exports its names."""
    import subprocess, sys
    code = ("import sys, amaranth_ble.header as h; assert not any(n.split('.')[0] == 'amaranth' for n in sys.modules);"
            "print(h.header_cut(bytes([7, 0]), adv=False))")
    out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=True).stdout
    assert out.strip() == "(1, True)"
    from amaranth_ble import guard, header
    assert guard.header_cut is header.header_cut and guard.ADV_LEN is header.ADV_LEN


def test_header_cut_predicts_the_receiver():
    """header_cut gives every frame's fate on a data channel on the advertising access address, on a connection's
    access address and on an advertising channel, as GuardedBleRx decodes it."""
    from amaranth_ble.header import header_cut
    rng = np.random.default_rng(31)
    aux = [ext_pdu(7, 6, 0x18, ad=bytes(10)), bytes([7, 0]), ext_pdu(7, 30, 0x00, length=10)[:12],
           ext_pdu(7, 5, 0x30, ad=bytes(8)), M.make_pdu(rng, 12, 0x43), M.make_pdu(rng, 20, 0x40),
           M.make_pdu(rng, 40, 0x47)]
    adv = [M.make_pdu(rng, 12, 0x03), M.make_pdu(rng, 13, 0x03), M.make_pdu(rng, 20, 0x09)]

    def fate(p, cut):
        return (p[:2 + p[1]], 1, 0, 0) if cut is None else (p[:cut[0] + 1], 0, 1, int(cut[1]))
    for pdus, kw, model in [(aux, dict(ch=5, adv=0, max_len=30), dict(adv=False, max_len=30)),
                            (aux, dict(ch=5, adv=0, aa=0x50654E5D, ci=0x6B3C1A, max_len=30),
                             dict(adv=False, max_len=30, on_adv_aa=False)),
                            (adv, dict(ch=37, adv=1), dict(adv=True))]:
        bk = {k: kw[k] for k in ("aa", "ch", "ci") if k in kw}
        i, q = bursts(rng, pdus, **bk)
        assert run(i, q, **kw) == [fate(p, header_cut(p, **model)) for p in pdus]


class _FixedDataChannel(wiring.Component):
    """A component with its own port set around guard_rx: data rule fixed when building, no `adv` port, the
    advertising-access-address flag as an input."""
    def __init__(self):
        from amaranth_ble.rx import BleRx
        self.rx = BleRx()
        super().__init__({"i_in": In(signed(16)), "q_in": In(signed(16)), "stb_in": In(1),
                          "access_address": In(32, init=M.AA_ADV), "channel_index": In(6, init=37),
                          "crc_init": In(24, init=0x555555), "max_len": In(8, init=251), "on_adv_aa": In(1, init=1),
                          "data": Out(8), "stb": Out(1), "sof": Out(1), "eof": Out(1), "crc_ok": Out(1),
                          "rssi": Out(16), "aborted": Out(1), "aborted_type": Out(1)})

    def elaborate(self, platform):
        from amaranth_ble.guard import guard_rx
        m = Module()
        m.submodules.rx = self.rx
        guard_rx(m, self.rx, self, adv=False, on_adv_aa=self.on_adv_aa, aux_only=True, aux_ext=True)
        return m


def test_guard_rx_with_a_fixed_channel_kind():
    """guard_rx(adv=False) in a component of its own decodes like GuardedBleRx(adv 0), and builds no advertising
    rule (no adv register, no length table); on_adv_aa low = a connection's channel: no type rule."""
    rng = np.random.default_rng(41)
    pdus = [ext_pdu(7, 6, 0x18, ad=bytes(10)), M.make_pdu(rng, 20, 0x40), ext_pdu(7, 5, 0x30, ad=bytes(8))]
    i, q = bursts(rng, pdus)
    want = run(i, q, ch=5, adv=0)
    for flag, exp in ((1, want), (0, [(p, 1, 0, 0) for p in pdus])):
        dut = _FixedDataChannel(); sim = Simulator(dut); sim.add_clock(1 / 120e6); frames = []

        async def drive(ctx, flag=flag):
            ctx.set(dut.channel_index, 5); ctx.set(dut.on_adv_aa, flag)
            for a, b in zip(i, q):
                ctx.set(dut.i_in, int(a)); ctx.set(dut.q_in, int(b)); ctx.set(dut.stb_in, 1)
                await ctx.tick(); ctx.set(dut.stb_in, 0); await ctx.tick().repeat(29)
            await ctx.tick().repeat(60)

        async def watch(ctx):
            cur = None
            async for v in ctx.tick().sample(dut.sof, dut.stb, dut.data, dut.eof, dut.crc_ok, dut.aborted,
                                             dut.aborted_type):
                sof, stb, data, eof, ok, ab, abt = v[2:]
                if sof: cur = bytearray()
                if stb and cur is not None: cur.append(data)
                if eof and cur is not None:
                    frames.append((bytes(cur), ok, ab, abt)); cur = None
        sim.add_testbench(drive); sim.add_testbench(watch, background=True); sim.run()
        assert frames == exp
    il = rtlil.convert(_FixedDataChannel(), name="g")
    assert "\\adv " not in il and "\\ok_adv" not in il
