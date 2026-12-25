# SPDX-License-Identifier: MIT
"""The cheap proofs (each well under a minute; all of them in a few minutes), plus one mutant per property file that
must FAIL, so a vacuous harness cannot pass silently.

    python -m pytest -m formal formal -q        # from the repository root, with the packages installed

The expensive ones (fft30_ctrl ~15 min, halfband widths other than 16, the off-grid sof bounds) run
with `python -m formal.proofs NAME`; README.md has their times.
"""
import re
from pathlib import Path

import pytest

from . import cryptol, sby
from .proofs import (PROOFS, run_proof, _pfb, _logenc, _crc16, _halfband, _fft, _premix, _nco, _blerx_budget,
                     _blerxbank_link, _blerxbank_sched,
                     _blerx_link, BLE_LINK, FCS, HALFBAND, LOGENC, NCO, PREMIX,
                     _zbank_frame, _zbank_eval, _zbank_count, _zbank_sched, _zrx_eval, _zrx_count, FRAME)

pytestmark = pytest.mark.formal

CHEAP = [p for p in PROOFS if p.cheap]
needs_saw = pytest.mark.skipif(not cryptol.have_saw(), reason="saw not found on PATH")


@pytest.mark.parametrize("p", CHEAP, ids=[p.name for p in CHEAP])
def test_proof(p, tmp_path):
    if "saw" in p.needs and not cryptol.have_saw():
        pytest.skip("saw not found on PATH")
    r = run_proof(p, workdir=tmp_path / p.name, timeout=600)
    assert r.status == p.expect, f"{p.name}: {r.status} after {r.seconds:.0f} s\n{r.tail[-1500:]}"


def _mut(name, ils, props, top, defines, mode="prove", engine="abc pdr", depth=20, tmp_path=None):
    r = sby.run(name, ils, props, top, mode=mode, engine=engine, depth=depth, defines=defines,
                workdir=tmp_path / name, timeout=600)
    assert r.status == "FAIL", f"mutant {name} was not caught: {r.status}"


def test_mutant_pfb_latency(tmp_path):
    ils, d = _pfb("zigbee")()
    _mut("pfb_lat", ils, "pfb_ctrl.sv", "pfb_ctrl", dict(d, LAT=d["LAT"] + 1), tmp_path=tmp_path)


def test_mutant_fft_latency(tmp_path):
    ils, d = _fft(12)()
    _mut("fft_lat", ils, "fft_ctrl.sv", "fft_ctrl", dict(d, LAT=d["LAT"] - 1), engine="abc bmc3", mode="bmc",
         depth=60, tmp_path=tmp_path)


@needs_saw
def test_mutant_logenc(tmp_path):
    ils, d, v = _logenc(21, replace=("&& 7", "&& 3"))()         # the specification with two bits of mantissa
    r = sby.run("le", ils, "logenc.sv", "logenc_chk", mode="bmc", engine="smtbmc z3", depth=1, defines=d, verilog=v,
                workdir=tmp_path / "le", timeout=600)
    assert r.status == "FAIL", r.status


@needs_saw
def test_mutant_crc16(tmp_path):
    ils, d, v = _crc16(replace=("x^^12 + x^^5", "x^^12 + x^^4"))   # the specification with another generator
    r = sby.run("crc", ils, "crc16.sv", "crc16_chk", mode="bmc", engine="smtbmc z3", depth=1, defines=d, verilog=v,
                workdir=tmp_path / "crc", timeout=600)
    assert r.status == "FAIL", r.status


HALFBAND_MUTANTS = {
    "weight": ("weights = [4972, -1131, 282, -27]", "weights = [4972, -1130, 282, -27]"),
    "rounding": ("finish total = clamp (total >>$ 13)", "finish total = clamp ((total + 4096) >>$ 13)"),
    "clamp": ("where most  = zext (~zero : [n - 1])", "where most  = zext (~zero : [n - 2])"),
    "delay": ("i = s.i @ 3, q = s.q @ 3", "i = s.i @ 4, q = s.q @ 4"),
    "phase": ("else if s.odd  then", "else if ~ s.odd then"),
}


@needs_saw
@pytest.mark.parametrize("name", HALFBAND_MUTANTS)
def test_mutant_halfband(name, tmp_path):
    """Halfband.md with one thing changed: Halfband2 must no longer match it."""
    ils, d, v = _halfband(8, replace=HALFBAND_MUTANTS[name])()
    r = sby.run("hb_" + name, ils, "halfband.sv", "halfband_chk", mode="bmc", engine="smtbmc boolector", depth=24,
                defines=d, verilog=v, workdir=tmp_path / "m", timeout=600)
    assert r.status == "FAIL", f"mutant {name} was not caught: {r.status}"


@needs_saw
def test_cryptol_introduction_is_true():
    """CRYPTOL.md's examples are properties; Cryptol proves all of them."""
    out = cryptol.run(Path(__file__).with_name("CRYPTOL.md"), [":prove"])
    assert sum(line.strip() == "Q.E.D." for line in out) == 18 and not any("Counterexample" in line for line in out)


@needs_saw
def test_shaped_circuit_is_checked_against_the_spec():
    """halfband.sv's weighted_ref is written in the gateware's shape, not exported by SAW. It is still proved
    equal to the specification's `weighted`: with the samples paired differently there, it is refused."""
    with pytest.raises(RuntimeError, match="weighted_ref"):
        _halfband(8, replace=("older = drop`{4} history", "older = reverse (drop`{4} history)"))()


@needs_saw
def test_halfband_spec_matches_the_filter_design():
    """Halfband.md's weights against halfband_taps (the odd taps on one side of the centre), and its properties."""
    from amaranth_dsp.interp import halfband_taps
    taps = halfband_taps()
    centre = len(taps) // 2
    got = cryptol.evaluate(HALFBAND, [f"weights @ {k}" for k in range(4)])
    assert [int(g, 16) - (int(g, 16) >> 15 << 16) for g in got] == taps[centre + 1::2]
    assert taps[centre] == 8192 and not any(taps[centre + 2::2])            # the rest: pass-through, and zeros
    out = cryptol.run(HALFBAND, [":prove constantStays", ":prove alternationAverages"])
    assert sum(line.strip() == "Q.E.D." for line in out) == 2


PREMIX_MUTANTS = {
    "table_entry": ("[  2047,  2036,  2002", "[  2047,  2035,  2002"),
    "late_table_entry": (",  1773,  1870,  1947,  2002,  2036,  2047,  2036",
                         ",  1773,  1870,  1947,  2002,  2036,  2046,  2036"),
    "conjugate": ("times q c - times i s", "times q c + times i s"),
    "scale": ("drop (re >>$ 8)", "drop (re >>$ 7)"),
    "wrap": ("next >= 60", "next > 60"),
}


@needs_saw
@pytest.mark.parametrize("name", [*PREMIX_MUTANTS, "step"])
def test_mutant_premix(name, tmp_path):
    """Premix.md with one thing changed, or the reference stepped at another frequency: Premix must not match."""
    ils, d, v = _premix(replace=PREMIX_MUTANTS.get(name))
    if name == "step":
        d = dict(d, STEP="6'd59")
    r = sby.run("premix_" + name, ils, "premix.sv", "premix_chk", mode="bmc", engine="smtbmc yices", depth=70,
                defines=d, verilog=v, workdir=tmp_path / "m", timeout=600)
    assert r.status == "FAIL", f"mutant {name} was not caught: {r.status}"


@needs_saw
def test_premix_spec_matches_the_python_model():
    """Premix.md's tables against osc_table, its mix against premix_model, and its own overflow property."""
    import random
    import numpy as np
    from amaranth_dsp.ddc import osc_table
    from amaranth_dsp.premix import premix_model
    cos, sin = cryptol.evaluate(PREMIX, ["join oscCos", "join oscSin"])       # 60 entries of 12 bits, as one number
    table = lambda word: [int(word, 16) >> 12 * (59 - k) & 4095 for k in range(60)]
    assert (table(cos), table(sin)) == tuple([x % 4096 for x in t] for t in osc_table(12))
    rng = random.Random(5)
    n = 130
    i = [rng.randrange(-2048, 2048) for _ in range(n)]; q = [rng.randrange(-2048, 2048) for _ in range(n)]
    i[:4] = [2047, -2048, -2048, 2047]; q[:4] = [2047, -2048, 2047, -2048]
    for shift in (-1, 7):
        step = (-shift) % 60
        wi, wq = premix_model(np.array(i), np.array(q), shift)
        got = cryptol.evaluate(PREMIX, [f"(a # b where (a, b) = mix {k * step % 60} ({i[k]}, {q[k]}))" for k in range(n)])
        assert [int(g, 16) for g in got] == [(int(a) % 65536) << 16 | int(b) % 65536 for a, b in zip(wi, wq)]
    assert any(line.strip() == "Q.E.D." for line in cryptol.run(PREMIX, [":prove fits"]))


@needs_saw
def test_split_proofs_cover_the_whole_step(tmp_path):
    """premix.sv and halfband.sv claim the output in two steps, against pieces of the specification, and not
    against `tick`'s output directly. That `tick`'s output is those pieces composed is proved here, by Cryptol."""
    premix = (r":prove \(p : [6]) (x : In) -> (p < 60 ==> o.valid == x.valid /\ "
              r"(o.i, o.q) == rotate (oscillator p) (x.i, x.q) where (_, o) = tick { phase = p } x)")
    halfband = (r":prove \(s : State 16) (x : In 16) -> (x.request ==> o.valid /\ (if s.odd "
                r"then (o.i, o.q) == (finish (weighted s.i), finish (weighted s.q)) "
                r"else (o.i, o.q) == (s.i @ 3, s.q @ 3)) where (_, o) = tick s x)")
    for spec, claim in ((PREMIX, premix), (HALFBAND, halfband)):
        assert any(line.strip() == "Q.E.D." for line in cryptol.run(spec, [claim])), spec.name
    # and the check is not vacuous: a wrong composition is refuted
    with pytest.raises(RuntimeError, match="Counterexample"):
        cryptol.run(PREMIX, [premix.replace("rotate (oscillator p) (x.i, x.q)", "rotate (oscillator p) (x.q, x.i)")])
    # nor blind to the specification composing its pieces differently
    cryptol._stage(HALFBAND, tmp_path, ("between history = finish (weighted history)",
                                        "between history = finish (weighted history + 4096)"))
    with pytest.raises(RuntimeError, match="Counterexample"):
        cryptol.run(tmp_path / HALFBAND.name, [halfband])


NCO_MUTANTS = {
    "table_entry": ("zext (quarterWave @ position)", "zext (quarterWave @ position) + (if position == 234 then 1 else 0)"),
    "table_backwards": ("quarterWave @ (1023 - position)", "quarterWave @ (1022 - position)"),
    "quarter_sign": ("then (-rising,   falling)", "then ( rising,   falling)"),
    "quarter_swap": ("else                      ( rising,  -falling)", "else                      (-falling,  rising)"),
    "first_angle": ("where (c, v) = oscillator s.angle", "where (c, v) = oscillator (s.angle + x.inc)"),
}


@needs_saw
@pytest.mark.parametrize("name", NCO_MUTANTS)
def test_mutant_nco(name, tmp_path):
    """Nco.md with one thing changed: TunableDdc's oscillator must no longer match it."""
    ils, d, v = _nco(replace=NCO_MUTANTS[name])
    r = sby.run("nco_" + name, ils, "nco.sv", "nco_chk", mode="bmc", engine="smtbmc yices", depth=10, defines=d,
                verilog=v, pre_script="proc -norom", workdir=tmp_path / "m", timeout=600)
    assert r.status == "FAIL", f"mutant {name} was not caught: {r.status}"


@needs_saw
def test_nco_spec_matches_the_python_model():
    """QuarterWave.cry against quarter_table, Nco.md's oscillator against nco_table, and its own properties."""
    import random
    from amaranth_dsp.nco import nco_table
    from amaranth_dsp.tunable_ddc import quarter_table
    word, = cryptol.evaluate(NCO, ["join quarterWave"])                       # 1024 entries of 16 bits, as one number
    assert [int(word, 16) >> 16 * (1023 - k) & 0xFFFF for k in range(1024)] == quarter_table()
    rng = random.Random(6)
    angles = [0, 0xFFFFF, 0x100000, 0x3FFFFFFF, 0x40000000, 0x80000000, 0xC0000000, 0xFFFFFFFF]
    angles += [rng.getrandbits(32) for _ in range(120)]
    got = cryptol.evaluate(NCO, [f"(c # s where (c, s) = oscillator {a})" for a in angles])
    cos, sin = nco_table(angles)
    assert [int(g, 16) for g in got] == [(int(c) % 2**17) << 17 | int(s) % 2**17 for c, s in zip(cos, sin)]
    out = cryptol.run(NCO, [":prove quarterTurn", ":prove onTheCircle"])
    assert sum(line.strip() == "Q.E.D." for line in out) == 2


def test_blerx_budget_is_tight(tmp_path):
    ils, d = _blerx_budget(26)()
    r = sby.run("bud26", ils, "blerx_budget.sv", "blerx_budget", defines=d, workdir=tmp_path / "b", timeout=600)
    assert r.status == "FAIL", r.status


# Each mutant with the claim it must break: the test checks that the failed assertion is that one, so a mutant
# cannot pass for an unrelated reason (a free input the specification does not model, say).
LINK_MUTANTS = {
    "crc_polynomial": (("x^^6 + x^^4", "x^^6 + x^^5"), "h_crc == rev24(s_crc)"),
    "whitening_tap": (("then 0b0010001", "then 0b0100001"), "h_wl == s_lfsr"),
    "length_rule": (("nbyte' == 2 + zext length'", "nbyte' == 3 + zext length'"), "s_ok"),
    "bit_order": (("(zext [bit]) << s.nbit", "(zext [bit]) << (7 - s.nbit)"), "s_part"),
    "abort_ignored": (("if i.abort /\\ s''.inFrame then", "if False then"), "searching == !(sof | s_inf)"),
    "abort_reports_end": (("({ s'' | inFrame = False }, e)", "({ s'' | inFrame = False }, { e | endValid = True })"),
                          "eof == s_end_v"),
}


@needs_saw
@pytest.mark.parametrize("name", LINK_MUTANTS)
def test_mutant_blerx_link(name, tmp_path):
    """The Cryptol specification with one thing changed: BleRx must no longer match it, at the expected claim."""
    replace, claim = LINK_MUTANTS[name]
    ils, d, v = _blerx_link(replace=replace)
    r = sby.run("link_" + name, ils, "blerx_link.sv", "blerx_link", mode="bmc", engine="smtbmc z3", depth=40,
                defines=d, verilog=v, workdir=tmp_path / "m", timeout=600)
    assert r.status == "FAIL", f"mutant {name} was not caught: {r.status}"
    lines = (sby.PROPS / "blerx_link.sv").read_text().splitlines()
    where = re.findall(r"[Aa]ssert[^\n]*?blerx_link\.sv:(\d+)\.(\d+)-\d+\.(\d+)", r.tail)   # sby's summary or engine line
    failed = {lines[int(n) - 1][int(c0) - 1:int(c1)] for n, c0, c1 in where}
    assert any(claim in f for f in failed), f"mutant {name} failed {failed}, expected the claim {claim!r}"


@needs_saw
def test_reference_circuit_is_checked_against_the_spec(tmp_path):
    """A reference circuit is proved equal to its specification before use. That check must notice a circuit
    that is not: here with two registers swapped in the wrapper, and with one constant changed in SAW's Verilog."""
    path = cryptol.step_circuit(BLE_LINK, "tick", "ble_ref", tmp_path, invariant="valid")
    good = path.read_text()
    swapped = good.replace("s_inCrc, s_ncrc, s_mismatch, o_byteValid, o_byte, o_endValid, o_crcOk} <= next",
                           "s_inCrc, s_ncrc, s_mismatch, o_byteValid, o_byte, o_crcOk, o_endValid} <= next")
    constant = good.replace("9'h101", "9'h100", 1)
    for bad in (swapped, constant):
        assert bad != good
        path.write_text(bad)
        with pytest.raises(RuntimeError):
            cryptol.check_circuit(BLE_LINK.name, "tick", "ble_ref", tmp_path, invariant="valid")
    path.write_text(good)
    cryptol.check_circuit(BLE_LINK.name, "tick", "ble_ref", tmp_path, invariant="valid")


@needs_saw
def test_cryptol_spec_matches_the_numpy_model():
    """Link.md's transmit against amaranth_ble.model.frame_bits (the framing code that was checked on air), and
    its own round-trip property on random packets."""
    import random
    from amaranth_ble import model
    rng = random.Random(3)
    cases = []
    for ch, init in [(37, 0x555555), (0, 1), (39, 0x800000), (12, 0xA5C3F1), (21, 0xFFFFFF)]:
        for length in (0, 1, 6, 37):
            cases.append((ch, init, bytes([rng.randrange(256), length] + [rng.randrange(256) for _ in range(length)])))
    exprs = [f"transmit {ch} ({init} : [24]) [{', '.join(f'{b:#04x}' for b in pdu)}]" for ch, init, pdu in cases]
    got = cryptol.evaluate(BLE_LINK, exprs)
    for (ch, init, pdu), value in zip(cases, got):
        bits = model.frame_bits(pdu, model.AA_ADV, ch, init)[40:]
        assert int(value, 16) == int("".join(map(str, bits)), 2), (ch, hex(init), pdu.hex())
    assert any("Passed 100 tests" in line for line in cryptol.run(BLE_LINK, [":check roundTrip"]))


@needs_saw
def test_fcs_and_logenc_specs_match_the_python_models():
    import random
    from amaranth_dsp.logenc import log_encode_np
    from amaranth_zigbee.model import crc16
    rng = random.Random(4)
    frames = [[rng.randrange(256) for _ in range(n)] for n in (1, 2, 5, 9, 40, 127)]
    got = cryptol.evaluate(FCS, [f"fcs [{', '.join(f'{b:#04x}' for b in f)}]" for f in frames])
    assert [int(g, 16) for g in got] == [crc16(f) for f in frames]
    levels = [0, 1, 15, 16, 17, 31, 32, 1000, 65535, 2**21 - 1, 2**24 - 1] + [rng.getrandbits(24) for _ in range(40)]
    got = cryptol.evaluate(LOGENC, [f"logEncode {v}" for v in levels])
    assert [int(g, 16) for g in got] == [log_encode_np(v) for v in levels]
    out = cryptol.run(FCS, [":prove appendedFcsGivesZero"]) + cryptol.run(LOGENC, [":prove monotonic", ":prove bounded"])
    assert sum(line.strip() == "Q.E.D." for line in out) == 3


# BleRxBank (the folded receiver): the same specification mutants, each caught at the claim it breaks in
# blerxbank_link.sv (the state the bank writes back for the bin, or the events at its outputs).
BANK_LINK_MUTANTS = {
    "crc_polynomial": (LINK_MUTANTS["crc_polynomial"][0], "h_crc == rev24(s_crc)"),
    "whitening_tap": (LINK_MUTANTS["whitening_tap"][0], "h_wl == s_lfsr"),
    "length_rule": (LINK_MUTANTS["length_rule"][0], "s_ok"),
    "bit_order": (LINK_MUTANTS["bit_order"][0], "s_part"),
    "abort_ignored": (LINK_MUTANTS["abort_ignored"][0], "h_search == !s_inf"),
    "abort_reports_end": (LINK_MUTANTS["abort_reports_end"][0], "(eof && tag == B) == se2"),
}


def _failed_claims(r, props):
    lines = (sby.PROPS / props).read_text().splitlines()
    where = re.findall(rf"[Aa]ssert[^\n]*?{re.escape(props)}:(\d+)\.(\d+)-\d+\.(\d+)", r.tail)
    return {lines[int(n) - 1][int(c0) - 1:int(c1)] for n, c0, c1 in where}


@needs_saw
@pytest.mark.parametrize("name", BANK_LINK_MUTANTS)
def test_mutant_blerxbank_link(name, tmp_path):
    """Link.md with one thing changed: BleRxBank must no longer match it, at the expected claim."""
    replace, claim = BANK_LINK_MUTANTS[name]
    ils, d, v = _blerxbank_link(replace=replace)
    # depth 60: a visit of the bin every 3 clocks, a sync takes 3 visits, and the length rule acts on the 16th bit
    # after it (step 57). yices: z3 needs over 4 minutes to reach step 23 here.
    r = sby.run("bank_" + name, ils, "blerxbank_link.sv", "blerxbank_link", mode="bmc", engine="smtbmc yices",
                depth=60, defines=d, verilog=v, workdir=tmp_path / "m", timeout=600)
    assert r.status == "FAIL", f"mutant {name} was not caught: {r.status}"
    failed = _failed_claims(r, "blerxbank_link.sv")
    assert any(claim in f for f in failed), f"mutant {name} failed {failed}, expected the claim {claim!r}"


# what a stale read of the bin's state breaks: the state written back, or what the outputs report
BANK_STATE_CLAIMS = ("h_search == !s_inf", "h_crc", "h_wl", "h_bit", "h_byte", "h_len", "h_in_crc", "h_ccnt", "h_mism",
                     "s_part", "== vis3", "== sb2", "== sd2", "== se2", "== sc2", "== sofx1", "start_rssi", "== ab4",
                     "s_ok", "s_byte_v", "!s_inf")


@needs_saw
def test_blerxbank_link_needs_three_clocks(tmp_path):
    """A bin that comes back 2 clocks after its last visit reads its state before the last write: BleRxBank then
    leaves the specification (the 3-clock rule of amaranth_dsp.fold, which the 30-bin bank meets with margin)."""
    ils, d, v = _blerxbank_link()
    r = sby.run("bank_gap2", ils, "blerxbank_link.sv", "blerxbank_link", mode="bmc", engine="smtbmc z3", depth=40,
                defines=dict(d, GAP2=1), verilog=v, workdir=tmp_path / "m", timeout=600)
    assert r.status == "FAIL", r.status
    failed = _failed_claims(r, "blerxbank_link.sv")
    assert any(c in f for f in failed for c in BANK_STATE_CLAIMS), f"failed {failed}"


def test_blerxbank_sched_needs_three_clocks(tmp_path):
    ils, d = _blerxbank_sched(gap=2)
    r = sby.run("sched_gap2", ils, "blerxbank_sched.sv", "blerxbank_sched", mode="bmc", engine="abc bmc3", depth=40,
                defines=d, workdir=tmp_path / "s", timeout=600)
    assert r.status == "FAIL", r.status


# ZigbeeRxBank and ZigbeeRx against Frame.md. Frame machine mutants, each caught at the claim it breaks in
# zbank_frame.sv (the state written back for the bin, or the events at the bank's outputs). Depth: a hit, the window
# of 4 samples and the decisions after it are visits of the bin, every 3 clocks at the fastest.
BANK_FRAME_MUTANTS = {
    "hit_threshold": (("hmax = nbits - 106", "hmax = nbits - 105"), "h_inwin == s_inwin", 10),
    "sfd_nibble": (("sfd = 0xA7", "sfd = 0x97"), "h_state == s_state", 30),
    "phr_length_bits": (("len = drop`{1} i.sym # s.nib", "len = drop`{1} s.nib # i.sym"), "h_length == s_length", 34),
    "ack_request_bit": (("then b ! 5 else", "then b ! 4 else"), "h_ar == s_ar", 40),
}


# yices with and without presat, side by side; the first counterexample ends the run. On phr_length_bits (caught at
# step 30) yices 2.6 (SAW's bundle) takes under a minute with presat and stalls at step 21 without it; yices 2.8 (OSS
# CAD Suite, whose yosys-smtbmc always runs its own solvers) stalls at step 22 with presat and takes about 70 s
# without. presat only checks that the assumptions are satisfiable, which a counterexample shows anyway.
YICES_BOTH = "smtbmc yices\nsmtbmc --nopresat yices"


@needs_saw
@pytest.mark.parametrize("name", BANK_FRAME_MUTANTS)
def test_mutant_zbank_frame(name, tmp_path):
    """Frame.md with one thing changed: ZigbeeRxBank's frame machine must no longer match it, at the expected claim."""
    replace, claim, depth = BANK_FRAME_MUTANTS[name]
    ils, d, v = _zbank_frame(replace=replace)
    r = sby.run("zframe_" + name, ils, "zbank_frame.sv", "zbank_frame", mode="bmc", engine=YICES_BOTH,
                depth=depth, defines=d, verilog=v, workdir=tmp_path / "m", timeout=600)
    assert r.status == "FAIL", f"mutant {name} was not caught: {r.status}"
    failed = _failed_claims(r, "zbank_frame.sv")
    assert any(claim in f for f in failed), f"mutant {name} failed {failed}, expected the claim {claim!r}"


# Evaluator and counter mutants: the evaluators against `evaluateCounted`, the counters against `masked`.
TIE = ("s.k == 0 \\/ c < s.best then", "s.k == 0 \\/ c <= s.best then")
WINDOW = ("else if o == 1 then drop`{2} h else", "else if o == 1 then drop`{2} (h >> 2) else")
EVAL_MUTANTS = {
    "zbank_tie_break": (_zbank_eval, "zbank_eval.sv", TIE, "h_bsym == s_sym", 24),
    "zbank_hold_ignored": (_zbank_eval, "zbank_eval.sv", ("| i.hold then (zero, zero)", "| False then (zero, zero)"),
                           "h_run == s_run", 12),
    "zrx_tie_break": (_zrx_eval, "zrx_eval.sv", TIE, "bsym == s_sym", 12),
    "zrx_last_step": (_zrx_eval, "zrx_eval.sv", ("final = s.k == 47", "final = s.k == 46"), "dec == o_dec", 60),
    "zbank_count_window": (_zbank_count, "zbank_count.sv", WINDOW, "ex == xd", 4),
    "zrx_count_window": (_zrx_count, "zrx_count.sv", WINDOW, "ex == xd", 4),
}


@needs_saw
@pytest.mark.parametrize("name", EVAL_MUTANTS)
def test_mutant_zigbee_evaluator(name, tmp_path):
    build, props, replace, claim, depth = EVAL_MUTANTS[name]
    ils, d, v = build(replace=replace)
    r = sby.run(name, ils, props, props[:-3], mode="bmc", engine="smtbmc yices", depth=depth, defines=d, verilog=v,
                workdir=tmp_path / "m", timeout=600)
    assert r.status == "FAIL", f"mutant {name} was not caught: {r.status}"
    failed = _failed_claims(r, props)
    assert any(claim in f for f in failed), f"mutant {name} failed {failed}, expected the claim {claim!r}"


@needs_saw
def test_zbank_needs_its_gaps(tmp_path):
    """A bin that comes back sooner than the stage distances allow reads its state before the last write: the frame
    machine 2 clocks after its last visit (3 needed), the evaluator 5 (6 needed), and the memories' schedule as a
    whole 10 (11 needed; the 12-bin bank's period is 12)."""
    ils, d, v = _zbank_frame()
    r = sby.run("zframe_gap2", ils, "zbank_frame.sv", "zbank_frame", mode="bmc", engine="smtbmc z3", depth=20,
                defines=dict(d, GAP2=1), verilog=v, workdir=tmp_path / "f", timeout=600)
    assert r.status == "FAIL", r.status
    ils, d, v = _zbank_eval()
    r = sby.run("zeval_gap5", ils, "zbank_eval.sv", "zbank_eval", mode="bmc", engine="smtbmc yices", depth=16,
                defines=dict(d, GAP5=1), verilog=v, workdir=tmp_path / "e", timeout=600)
    assert r.status == "FAIL", r.status
    assert any("h_run" in f or "h_k" in f for f in _failed_claims(r, "zbank_eval.sv"))
    ils, d = _zbank_sched(gap=10)
    r = sby.run("zsched_gap10", ils, "zbank_sched.sv", "zbank_sched", mode="bmc", engine="smtbmc yices", depth=20,
                defines=d, workdir=tmp_path / "s", timeout=600)
    assert r.status == "FAIL", r.status
    assert any("!ht" in f for f in _failed_claims(r, "zbank_sched.sv")), "expected the stale read of the trigger state"


@needs_saw
def test_frame_spec_matches_the_python_model():
    """Frame.md against amaranth_zigbee.model (the receiver model the gateware was checked against): the 16
    expanded patterns and the mask, every candidate count and the decision for histories near a symbol and random
    ones; then its own properties (`decide` is the first smallest, the evaluator decides as `decide` does, the
    grouped count is the count, a PPDU round-trips through `frame`)."""
    import random
    from amaranth_zigbee import model
    L = model.SYM_LEN
    got = cryptol.evaluate(FRAME, ["join [ pattern s | s <- [0 .. 15] ]", "counted"])
    assert int(got[0], 16) == sum(p << (L * (15 - s)) for s, p in enumerate(model.EPAT))
    assert int(got[1], 16) == model.EMASK
    rng = random.Random(5)
    hists = [rng.getrandbits(162) for _ in range(6)]
    for s in (0, 7, 9, 15):                 # near a symbol, a few bits off, at each offset: ties and close calls
        for sh in (0, 1, 2):
            h = (model.EPAT[s] << sh) | rng.getrandbits(2)
            for _ in range(rng.randrange(4, 40)):
                h ^= 1 << rng.randrange(162)
            hists.append(h)
    shift = {0: 1, 1: 0, 2: 2}              # offset 0 on time (bits 160..1), 1 early (159..0), 2 late (161..2)

    def counts(h):
        return [bin(((h >> shift[k // 16]) ^ model.EPAT[k % 16]) & model.EMASK).count("1") for k in range(48)]
    exprs = []
    for h in hists:
        exprs += [f"join [ candidate ({h} : History) k | k <- [0 .. 47] ]",
                  f"(\\d -> (d.best, d.sym, d.off)) (decide ({h} : History))"]
    got = cryptol.evaluate(FRAME, exprs)
    for n, h in enumerate(hists):
        c = counts(h)
        assert int(got[2 * n], 16) == sum(v << (8 * (47 - k)) for k, v in enumerate(c)), hex(h)
        k = c.index(min(c))
        assert [int(x, 16) for x in got[2 * n + 1].strip("()").split(",")] == [min(c), k % 16, k // 16], hex(h)
    out = cryptol.run(FRAME, [":check roundTrip", ":check groupedCountIsTheCount", ":set prover=z3",
                              ":prove evaluateDecides", ":set prover=boolector", ":prove scanFindsTheFirstSmallest"])
    assert sum("Passed 100 tests" in line for line in out) == 2, out
    assert sum(line.strip() == "Q.E.D." for line in out) == 2, out
