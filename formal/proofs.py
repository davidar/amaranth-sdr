# SPDX-License-Identifier: MIT
"""Catalogue of the formal proofs over the amaranth-sdr packages, and a runner (README.md has the claims and times).

    python -m formal.proofs                 # list
    python -m formal.proofs NAME [NAME ...] # run those (or 'all', 'cheap'); one JSON line per proof
    FORMAL_WORK=/some/dir  (default: the temp directory) holds the sby work directories; HDL_BIN=dir puts a tool
    prefix (sby, yosys, solvers) first on PATH.
"""
import json
import sys
import warnings
import time
from dataclasses import dataclass, field
from pathlib import Path

try:
    from . import sby
except ImportError:                     # run as a script from formal/
    import sby

HERE = Path(__file__).resolve().parent
warnings.filterwarnings("ignore", message=".*created but never used")


def _scratch(prefix):
    """A fresh temporary directory for a proof's inputs (reference circuits, prepared netlists), removed when the
    process exits: the paths are handed on to sby.run, so it must outlive the build function that made it."""
    import atexit, shutil, tempfile
    d = tempfile.mkdtemp(prefix=prefix)
    atexit.register(shutil.rmtree, d, ignore_errors=True)
    return d


@dataclass
class Proof:
    name: str
    build: object                 # () -> (ils dict, defines dict)
    props: str
    top: str
    mode: str = "prove"
    engine: str = "abc pdr"
    depth: int = 20
    cheap: bool = False           # part of the pytest `formal` run (each well under a minute)
    expect: str = "PASS"
    note: str = ""
    verilog: tuple = ()
    extra: str = ""
    pre: str = ""                 # yosys commands before prep (e.g. proc -norom: keep a golden case table as logic)
    multiclock: bool = False      # sby multiclock on (several free clocks; transport proofs)
    needs: tuple = ()             # tools beyond sby, yosys and z3 (e.g. "saw" for a Cryptol specification)


def _fft(n, width=16):
    def b():
        from amaranth_dsp.fft import Fft
        f = Fft(n, width)
        return {"fft": sby.amaranth_il(f, "fft")}, dict(N=n, LAT=f.latency, OW=f.core.ow)
    return b


def _pfb(kind, exact=False):
    def b():
        from amaranth_dsp.pfb import Pfb, design_prototype
        m, taps = design_prototype(kind)
        p = Pfb(m, taps)
        d = dict(M=m, LAT=p.latency, W=p.out_width)
        if exact:
            d["EXACT2"] = 1
        return {"pfb": sby.amaranth_il(p, "pfb")}, d
    return b


LOGENC = HERE.parent / "packages" / "amaranth-dsp" / "spec" / "LogEncode.md"
FCS = HERE.parent / "packages" / "amaranth-ieee802154" / "spec" / "Fcs.md"


def _logenc(w, replace=None):
    def b():
        from . import cryptol
        from amaranth import Elaboratable, Module, Signal
        from amaranth_dsp.logenc import log_encode

        class Le(Elaboratable):
            def __init__(self):
                self.v = Signal(w); self.code = Signal(8)

            def elaborate(self, platform):
                m = Module()
                m.d.comb += self.code.eq(log_encode(self.v))
                return m
        le = Le()
        from amaranth.back import rtlil
        ref = cryptol.function_circuit(LOGENC, f"\\(v : [{w}]) -> logEncode (zext v)", "logenc_ref",
                                       _scratch("logenc-"), replace=replace)
        return {"le": rtlil.convert(le, name="le", ports=[le.v, le.code])}, dict(W=w), (ref,)
    return b


def _blerx_cut():
    """BleRx as RTLIL with its demodulator front end cut away (the sliced bit and the sync decision become free
    inputs bv_i, braw_i, dec_i, ok1_i, gt_i) and its bit-level registers brought out as *_o."""
    from amaranth_ble.rx import BleRx
    il = sby.amaranth_il(BleRx(), "blerx")
    cut = ["bv", "braw", "dec", "ok1", "gt"]
    obs = ["searching", "in_crc", "crc", "wl", "sr", "bitcnt", "bytecnt", "length", "crc_cnt", "mism"]
    script = (f"expose -cut {' '.join('w:' + c for c in cut)}\nexpose {' '.join('w:' + o for o in obs)}\n"
              + "cd blerx\n" + "".join(f"rename {c}.i {c}_i\n" for c in cut)
              + "".join(f"rename {o} {o}_o\n" for o in obs) + "cd\n")
    return sby.yosys_prep(il, "blerx", script, _scratch("blerx-prep-"))


BLE_LINK = HERE.parent / "packages" / "amaranth-ble" / "spec" / "Link.md"


def _blerx_link(replace=None):
    """BleRx with its front end cut, and the reference: `tick` of the Cryptol specification Link.md as a circuit.
    `replace=(old, new)` builds the reference from the specification with that text changed (a mutant)."""
    from . import cryptol
    ref = cryptol.step_circuit(BLE_LINK, "tick", "ble_ref", _scratch("ble-link-"),
                               invariant="valid", replace=replace)
    return {"blerx": _blerx_cut()}, {}, (ref,)


def _comb_wire(il, base):
    """The one wire called `base` (or `base$N`, Amaranth's name for a second signal of that name) that no flip-flop
    drives: the combinational signal of that name, not a register of the same name further down the pipeline."""
    import re
    names = re.findall(rf"^\s*wire [^\n]*\\({re.escape(base)}(?:\$\d+)?)$", il, re.M)
    regs = set(re.findall(r"connect \\Q \\(\S+)$", il, re.M))
    comb = [n for n in names if n not in regs]
    assert len(comb) == 1, f"expected one combinational wire {base!r}, found {comb} (all: {names})"
    return comb[0]


def _cut_prep(il, top, cut, obs, workdir, live=None):
    """Cut wires (cut[name] = the input port's name, plus _i) and expose others (obs[name] = port name, plus _o), with
    checks that make a renamed signal fail here and not pass silently: every wire exists with the expected width,
    and once the cut wires' original drivers are removed, no memory read port is left that feeds anything. With
    `live` (wires and ports of the prepared module), the second check is narrower: no memory read port is left in
    the logic those signals depend on (for a cut through the middle of a pipeline whose earlier stages keep their
    own memories); constant case tables then stay logic (`proc -norom`), since k-induction would leave the
    contents of a ROM free."""
    import re
    for name, (_, width) in {**cut, **obs}.items():
        m = re.search(rf"^\s*wire width (\d+) [^\n]*\\{re.escape(name)}$", il, re.M)
        w = int(m.group(1)) if m else (1 if re.search(rf"^\s*wire [^\n]*\\{re.escape(name)}$", il, re.M) else None)
        assert w == width, f"{top}: wire {name!r} has width {w}, expected {width}"
    q = lambda n: n.replace("$", "\\$")
    script = (f"expose -cut {' '.join('w:' + q(c) for c in cut)}\nexpose {' '.join('w:' + q(o) for o in obs)}\n"
              + f"cd {top}\n" + "".join(f"rename {c}.i {p}_i\n" for c, (p, _) in cut.items())
              + "".join(f"rename {o} {p}_o\n" for o, (p, _) in obs.items()) + "cd\n")
    out = sby.yosys_prep(il, top, script, Path(workdir) / "prep", proc="proc" if live is None else "proc -norom")
    # the cut is complete: without the cut wires' own drivers, the detector and its memories are dead
    chk = Path(workdir) / "check"
    chk.mkdir(parents=True, exist_ok=True)
    (chk / "in.il").write_text(out)
    if live is None:
        check = ("".join(f"delete -port {top}/{c}\n" for c in cut) + "opt_clean -purge\n"
                 + "select -assert-none t:$memrd* t:$memrd_v2\n")
    else:
        cone = " ".join(f"w:{q(w)}" + (" %u" if k else "") for k, w in enumerate(live))
        check = f"cd {top}\nselect -assert-none {cone} %ci* t:$memrd* %i\ncd\n"
    (chk / "check.ys").write_text(f"read_rtlil in.il\nhierarchy -top {top}\n" + check)
    import subprocess
    r = subprocess.run(["yosys", "-q", "-s", "check.ys"], cwd=chk, env=sby.tool_env(), capture_output=True, text=True)
    assert r.returncode == 0, f"{top}: the cut leaves a memory read in the netlist (a cut wire was renamed?)\n{r.stdout}{r.stderr}"
    return out


def _link_layout_defines(layout=None):
    """The link state's field offsets (BleRxBank's LINK layout, or the `layout` a bank was built with: LINK_EXT
    appends fields the property does not read) for the property file, and its width and init."""
    from amaranth import Shape
    from amaranth_ble.fold import LINK
    LINK = layout or LINK
    widths = {"searching": 1, "cand": 1, "ccnt": 2, "wl": 7, "crc": 24, "sr": 8, "bitcnt": 3, "bytecnt": 9,
              "length": 8, "in_crc": 1, "crc_cnt": 5, "mism": 1, "pend_sof": 1, "rssi": 8}
    d = {}
    for name, f in LINK:
        if name in widths:
            assert Shape.cast(f.shape).width == widths[name], f"LINK.{name} changed width: update the property file"
            d[f"O_{name}"] = f.offset
    assert set(widths) == {k[2:] for k in d}
    init = LINK.const({"searching": 1}).as_value().value
    assert 0 <= init < 2**31
    return dict(d, LW=Shape.cast(LINK).width, INIT=init)


def _blerxbank_link(guard=True, m=30, replace=None):
    """BleRxBank cut at clock 22 (every input of its link stage free, the link RAM's read data from the property's
    one-entry model), and the reference: `tick` of Link.md as a circuit (or a mutant of it, with `replace`)."""
    from . import cryptol
    from amaranth_ble.fold import BleRxBank
    work = Path(_scratch("blerxbank-link-"))
    bank = BleRxBank(m=m, guard=guard)
    il = sby.amaranth_il(bank, "bank")
    bw = max(1, (m - 1).bit_length())
    lw = _link_layout_defines(bank.link_layout)["LW"]
    # the stage-22 copies of the sample's values (the delay chains' last registers: s14 + 8 = s22 and so on)
    cut = {"v22": ("v22", 1), "b22": ("b22", bw), "h22": ("h22", 1), "ok22": ("ok22", 1),
           "metric22": ("metric22", 20), "dd_d4": ("d22", 13), "s_d8": ("s22", 12), "ph_d8": ("ph22", 2),
           "rssi_d7": ("rssi22", 8), "onadv_d6": ("onadv22", 1), "link_rd": ("link_rd", lw)}
    obs = {"v23": ("v23", 1), "b23": ("b23", bw), "v24": ("v24", 1), "b24": ("b24", bw), "h24": ("h24", 1),
           "cur": ("cur", lw), "phm": ("phm", 1), "braw": ("braw", 1), "ci24": ("ci24", 24), "chn24": ("chn24", 6),
           "link_rd_bin": ("link_rd_bin", bw), "link_wr": ("link_wr", lw), "link_wr_bin": ("link_wr_bin", bw),
           "link_wr_en": ("link_wr_en", 1)}
    if guard:
        obs[_comb_wire(il, "o_ab")] = ("ev_ab", 1)
    prepped = _cut_prep(il, "bank", cut, obs, work)
    ref = cryptol.step_circuit(BLE_LINK, "tick", "ble_ref", work / "ref", invariant="valid", replace=replace)
    d = dict(_link_layout_defines(bank.link_layout), M=m, BW=bw)
    if not guard:
        d["NOGUARD"] = 1
    return {"bank": prepped}, d, (ref,)


def _blerxbank_sched(m=30, gap=3):
    """BleRxBank with the read data of its three per-bin memories cut (so every address the datapath could form is
    possible), and its memory ports brought out: reads and writes of every entry must alternate."""
    from amaranth_ble.fold import BleRxBank, FRONT, TAPS
    from amaranth import Shape
    work = Path(_scratch("blerxbank-sched-"))
    bank = BleRxBank(m=m)
    il = sby.amaranth_il(bank, "bank")
    bw = max(1, (m - 1).bit_length())
    lw = _link_layout_defines(bank.link_layout)["LW"]
    cut = {"front_rd": ("front_rd", Shape.cast(FRONT).width), "link_rd": ("link_rd", lw),
           "rrd__data": ("rows_rd", 12 * TAPS)}
    obs = {"v12": ("v12", 1), "v13": ("v13", 1), "v22": ("v22", 1),
           "front_rd_bin": ("front_rd_bin", bw), "front_wr_bin": ("front_wr_bin", bw), "front_wr_en": ("front_wr_en", 1),
           "rrd__addr": ("rows_rd_addr", bw + 2), "rwr__addr": ("rows_wr_addr", bw + 2), "rwr__en": ("rows_wr_en", 1),
           "link_rd_bin": ("link_rd_bin", bw), "link_wr_bin": ("link_wr_bin", bw), "link_wr_en": ("link_wr_en", 1)}
    prepped = _cut_prep(il, "bank", cut, obs, work)
    d = dict(M=m, BW=bw, FW=Shape.cast(FRONT).width, LW=lw, RW=12 * TAPS)
    if gap == 2:
        d["GAP2"] = 1
    return {"bank": prepped}, d


def _binstate_entry():
    """BinState as BleRxBank instantiates it for the link state (LINK layout, 30 entries, searching = 1)."""
    from amaranth.back import rtlil
    from amaranth_dsp.fold import BinState
    from amaranth_ble.fold import LINK
    st = BinState(LINK, 30, init={"searching": 1}, name="st")
    il = rtlil.convert(st, name="st", ports=[st.rd_bin, st.rd.as_value(), st.wr_bin, st.wr.as_value(), st.wr_en])
    d = _link_layout_defines()
    return {"st": il}, dict(M=30, BW=5, LW=d["LW"], INIT=d["INIT"])


FRAME = HERE.parent / "packages" / "amaranth-ieee802154" / "spec" / "Frame.md"


def _layout_defines(layout, widths, init=None):
    """Field offsets (O_<name>) of a BinState layout for a property file, checked against the widths the property
    file assumes, and the layout's width (W) and an initial value (INIT)."""
    from amaranth import Shape
    d = {}
    for name, f in layout:
        assert Shape.cast(f.shape).width == widths[name], f"{name} changed width: update the property file"
        d[f"O_{name}"] = f.offset
    assert set(widths) == {k[2:] for k in d}, "the layout gained or lost a field: update the property file"
    value = layout.const(init or {}).as_value().value
    assert 0 <= value < 2**31
    return dict(d, W=Shape.cast(layout).width, INIT=value)


CTL_WIDTHS = {"state": 3, "armed": 1, "resume": 16, "inwin": 1, "best_h": 6, "bestn": 16, "wcnt": 2, "target": 16,
              "zeros": 4, "nib": 4, "cnt": 7, "length": 7, "crc": 16, "ar": 1, "seq": 8, "cand": 8, "rssi_hold": 8}
EVAL_WIDTHS = {"run": 1, "k": 6, "bh": 8, "bsym": 4, "bo": 2}


def _zbank_entry(which, m=12):
    """BinState as ZigbeeRxBank instantiates it for its frame state ("ctl": CTL layout, armed = 1 in every entry) or
    its symbol evaluator ("eval": EVAL layout), for an m-bin bank: the RAMs zbank_frame and zbank_eval model."""
    from amaranth import Shape
    from amaranth.back import rtlil
    from amaranth_dsp.fold import BinState
    from amaranth_ieee802154.fold import CTL, EVAL
    layout, widths, init = {"ctl": (CTL, CTL_WIDTHS, {"armed": 1}), "eval": (EVAL, EVAL_WIDTHS, None)}[which]
    st = BinState(layout, m, init=init, name="st")
    il = rtlil.convert(st, name="st", ports=[st.rd_bin, st.rd.as_value(), st.wr_bin, st.wr.as_value(), st.wr_en])
    d = _layout_defines(layout, widths, init)
    return {"st": il}, dict(M=m, BW=max(1, (m - 1).bit_length()), LW=d["W"], INIT=d["INIT"])


def _zbank_frame(m=12, replace=None):
    """ZigbeeRxBank cut at clock 13 (every input of its frame machine free, the frame-state RAM's read data from the
    property's one-entry model), and the reference: `frame` of Frame.md as a circuit (or a mutant, with `replace`)."""
    from . import cryptol
    from amaranth_ieee802154.fold import ZigbeeRxBank, CTL
    work = Path(_scratch("zbank-frame-"))
    il = sby.amaranth_il(ZigbeeRxBank(m=m), "bank")
    bw = max(1, (m - 1).bit_length())
    d = _layout_defines(CTL, CTL_WIDTHS, {"armed": 1})
    cw = d.pop("W")
    cut = {"v13": ("v13", 1), "b13": ("b13", bw), "h13": ("h13", 1), "cnt13": ("cnt13", 16), "dok13": ("dok13", 1),
           "dec13": ("dec13", 1), "bh13": ("bh13", 8), "bsym13": ("bsym13", 4), "bo13": ("bo13", 2),
           "le13": ("le13", 8), "sdr__data": ("sdel_rd", 6), "ctl_rd": ("ctl_rd", cw)}
    obs = {"v14": ("v14", 1), "b14": ("b14", bw), "v15": ("v15", 1), "b15": ("b15", bw), "h15": ("h15", 1),
           "dok15": ("dok15", 1), "cnt15": ("cnt15", 16), "le15": ("le15", 8), "dcnt15": ("dcnt15", 6),
           "nd15": ("nd15", 16), "dec15": ("dec15", 1), "bsym15": ("bsym15", 4), "bh14": ("bh14", 8),
           "bo14": ("bo14", 2), "cur": ("cur", cw), "ctl_rd_bin": ("ctl_rd_bin", bw), "ctl_wr": ("ctl_wr", cw),
           "ctl_wr_bin": ("ctl_wr_bin", bw), "ctl_wr_en": ("ctl_wr_en", 1)}
    live = ["tag", "sof", "stb", "length", "rssi", "data", "eof_tag", "eof", "crc_ok", "ack_req", "seq", "busy",
            "carrier", "ctl_wr_o", "ctl_wr_bin_o", "ctl_wr_en_o", "ctl_rd_bin_o"]
    prepped = _cut_prep(il, "bank", cut, obs, work, live=live)
    ref = cryptol.step_circuit(FRAME, "frame", "frame_ref", work / "ref", invariant="valid", replace=replace)
    return {"bank": prepped}, dict(d, M=m, BW=bw, CW=cw), (ref,)


def _zbank_eval(m=12, replace=None):
    """ZigbeeRxBank cut at clock 7 (visit bits, trigger and history free; the evaluator and snapshot RAMs' read data
    from the property's one-entry models) and at its count (clock 12, free: zbank_count proves it), and the
    reference: `evaluateCounted` of Frame.md (or a mutant, with `replace`)."""
    from . import cryptol
    from amaranth_ieee802154.fold import ZigbeeRxBank, EVAL
    work = Path(_scratch("zbank-eval-"))
    il = sby.amaranth_il(ZigbeeRxBank(m=m), "bank")
    bw = max(1, (m - 1).bit_length())
    d = _layout_defines(EVAL, EVAL_WIDTHS)
    ew = d.pop("W")
    cut = {"v7": ("v7", 1), "b7": ("b7", bw), "h7": ("h7", 1), "trig8": ("trig8", 1), "hn8": ("hn8", 162),
           "eval_rd": ("eval_rd", ew), "snr__data": ("snap_rd", 162), "eval_cnt": ("eval_cnt", 8)}
    obs = {f"{x}{k}": (f"{x}{k}", 1 if x == "v" else bw) for k in range(8, 14) for x in "vb"}
    obs.update({"h12": ("h12", 1), "trig12": ("trig12", 1), "dec13": ("dec13", 1), "bh13": ("bh13", 8),
                "bsym13": ("bsym13", 4), "bo13": ("bo13", 2), "eval_rd_bin": ("eval_rd_bin", bw),
                "eval_wr": ("eval_wr", ew), "eval_wr_bin": ("eval_wr_bin", bw), "eval_wr_en": ("eval_wr_en", 1),
                "snr__addr": ("snap_rd_addr", bw), "snw__addr": ("snap_wr_addr", bw), "snw__en": ("snap_wr_en", 1),
                "snw__data": ("snap_wr_data", 162), "E9": ("E9", ew), "E12": ("E12", ew)})
    live = ["eval_wr_o", "eval_wr_bin_o", "eval_wr_en_o", "eval_rd_bin_o", "dec13_o", "bh13_o", "bsym13_o", "bo13_o",
            "snap_rd_addr_o", "snap_wr_addr_o", "snap_wr_en_o", "snap_wr_data_o"]
    prepped = _cut_prep(il, "bank", cut, obs, work, live=live)
    ref = cryptol.step_circuit(FRAME, "evaluateCounted", "eval_ref", work / "ref", replace=replace)
    return {"bank": prepped}, dict(d, M=m, BW=bw, EW=ew), (ref,)


def _count_refs(workdir, replace=None):
    """Frame.md's `candidate` in its two parts, as combinational circuits: masked_ref(a0 = history, a1 = step k, out =
    the 160 bits that disagree, among those that count) and count_ref(a0 = those bits, out = how many). count_ref is
    written in the shape of the gateware's popcount (sums of 8 bits, of 4 of those, of the 5) and proved equal to
    `count` by function_circuit (boolector, ~20 s), so the shape is free to choose: SAW's own export flattens the
    sums, and a solver then needs far longer to see two popcounts agree."""
    from . import cryptol
    work = Path(workdir)
    masked = cryptol.function_circuit(FRAME, "\\(h : [162]) (k : [6]) -> masked h (drop`{4} (k >> 4)) (drop`{2} k)",
                                      "masked_ref", work / "masked", replace=replace)
    body = [f"  wire [3:0] g{g} = " + " + ".join(f"a0[{8 * g + j}]" for j in range(8)) + ";" for g in range(20)]
    body += [f"  wire [5:0] q{q} = " + " + ".join(f"g{4 * q + j}" for j in range(4)) + ";" for q in range(5)]
    body += ["  assign out = " + " + ".join(f"q{q}" for q in range(5)) + ";"]
    count = cryptol.function_circuit(FRAME, "count", "count_ref", work / "count", body="\n".join(body),
                                     prover="boolector")
    return masked, count


def _zbank_count(m=12, replace=None):
    """ZigbeeRxBank with the evaluator and snapshot RAMs' read data cut, and its evaluator's XOR stage and count
    brought out; the references from Frame.md (`masked` from a mutant, with `replace`)."""
    from amaranth_ieee802154.fold import ZigbeeRxBank, EVAL
    work = Path(_scratch("zbank-count-"))
    il = sby.amaranth_il(ZigbeeRxBank(m=m), "bank")
    d = _layout_defines(EVAL, EVAL_WIDTHS)
    ew = d.pop("W")
    cut = {"eval_rd": ("eval_rd", ew), "snr__data": ("snap_rd", 162)}
    obs = {"ex9": ("ex", 160), "eval_cnt": ("eval_cnt", 8)}
    prepped = _cut_prep(il, "bank", cut, obs, work, live=["ex_o", "eval_cnt_o"])
    return {"bank": prepped}, dict(d, M=m, BW=max(1, (m - 1).bit_length()), EW=ew), _count_refs(work, replace)


def _zrx_count(replace=None):
    """ZigbeeRx with its evaluator's snapshot and step registers cut, and its XOR stage and count brought out; the
    references from Frame.md (`masked` from a mutant, with `replace`)."""
    from amaranth_ieee802154.rx import ZigbeeRx
    work = Path(_scratch("zrx-count-"))
    il = sby.amaranth_il(ZigbeeRx(), "zrx")
    cut = {"snap": ("snap", 162), "eo": ("eo", 2), "es": ("es", 4)}
    obs = {"ex": ("ex", 160), "eval_cnt": ("eval_cnt", 8)}
    prepped = _cut_prep(il, "zrx", cut, obs, work, live=["ex_o", "eval_cnt_o"])
    return {"zrx": prepped}, {}, _count_refs(work, replace)


def _zrx_eval(replace=None):
    """ZigbeeRx cut where its evaluator begins (history and the trigger's ingredients free) and at its count (free:
    zrx_count proves it), and the reference: `evaluateCounted` of Frame.md (or a mutant, with `replace`)."""
    from . import cryptol
    from amaranth_ieee802154.rx import ZigbeeRx
    work = Path(_scratch("zrx-eval-"))
    il = sby.amaranth_il(ZigbeeRx(), "zrx")
    cut = {"vs": ("vs", 13), "state": ("state", 3), "tgt_ok": ("tgt_ok", 1), "tag": ("tag", 16),
           "tgt1": ("tgt1", 16), "hist": ("hist", 162), "eval_cnt": ("eval_cnt", 8)}
    obs = {"eval_run": ("eval_run", 1), "es": ("es", 4), "eo": ("eo", 2), "snap": ("snap", 162), "bh": ("bh", 8),
           "bsym": ("bsym", 4), "bo": ("bo", 2), "dec": ("dec", 1)}
    prepped = _cut_prep(il, "zrx", cut, obs, work, live=[f"{o}_o" for o in obs])
    ref = cryptol.step_circuit(FRAME, "evaluateCounted", "eval_ref", work / "ref", replace=replace)
    return {"zrx": prepped}, {}, (ref,)


def _zbank_sched(m=12, gap=11):
    """ZigbeeRxBank with the read data of its per-bin memories cut (so every address the datapath could form is
    possible), and their ports and the pipeline's valid and bin bits brought out (`gap=10`: the failing variant)."""
    from amaranth import Shape
    from amaranth_ieee802154.fold import ZigbeeRxBank, FRONT, EVAL, CTL
    work = Path(_scratch("zbank-sched-"))
    il = sby.amaranth_il(ZigbeeRxBank(m=m), "bank")
    bw = max(1, (m - 1).bit_length())
    fw, ew, cw = (Shape.cast(x).width for x in (FRONT, EVAL, CTL))
    cut = {"front_rd": ("front_rd", fw), "dlr__data": ("dl_rd", 32), "hist_rd": ("hist_rd", 162),
           "acc_rd": ("acc_rd", 30), "sdr__data": ("sdel_rd", 6), "trig_rd": ("trig_rd", 1),
           "snr__data": ("snap_rd", 162), "eval_rd": ("eval_rd", ew), "ctl_rd": ("ctl_rd", cw)}
    obs = {f"v{k}": (f"v{k}", 1) for k in range(17)}
    obs.update({f"b{k}": (f"b{k}", bw) for k in range(17)})
    for st in ("front", "hist", "acc", "trig", "eval", "ctl"):
        obs.update({f"{st}_rd_bin": (f"{st}_rd_bin", bw), f"{st}_wr_bin": (f"{st}_wr_bin", bw),
                    f"{st}_wr_en": (f"{st}_wr_en", 1)})
    obs.update({"dlr__addr": ("dl_rd_addr", bw + 3), "dlw__addr": ("dl_wr_addr", bw + 3), "dlw__en": ("dl_wr_en", 1),
                "snr__addr": ("snap_rd_addr", bw), "snw__addr": ("snap_wr_addr", bw), "snw__en": ("snap_wr_en", 1)})
    prepped = _cut_prep(il, "bank", cut, obs, work, live=[f"{p}_o" for p, _ in obs.values()])
    d = dict(M=m, BW=bw, FW=fw, EW=ew, CW=cw)
    if gap == 10:
        d["GAP10"] = 1
    return {"bank": prepped}, d


HALFBAND = HERE.parent / "packages" / "amaranth-dsp" / "spec" / "Halfband.md"


def _halfband(bits, replace=None):
    def b():
        from . import cryptol
        from amaranth_dsp.interp import Halfband2
        work = Path(_scratch("halfband-prep-"))
        cryptol._stage(HALFBAND, work / "spec", replace)
        spec = work / "spec" / HALFBAND.name               # the specification, or the mutant of it
        # `weighted` in the shape of the gateware, one multiplier per weight; proved equal to the specification's
        w = [int(x, 16) - (int(x, 16) >> 15 << 16) for x in cryptol.evaluate(spec, [f"weights @ {k}" for k in range(4)])]
        body = "\n".join(
            [f"  wire signed [{bits - 1}:0] x{k} = a0[{(8 - k) * bits - 1}:{(7 - k) * bits}];" for k in range(8)]
            + [f"  wire signed [{bits + 19}:0] p{k} = {w[k]} * (x{3 - k} + x{4 + k});" for k in range(4)]
            + ["  assign out = p0 + p1 + p2 + p3;"])
        refs = (cryptol.step_circuit(spec, f"tick`{{{bits}}}", "halfband_ref", work / "tick"),
                cryptol.function_circuit(spec, f"\\(h : [{8 * bits}]) -> weighted`{{{bits}}} (split h)",
                                         "weighted_ref", work / "weighted", body=body),
                cryptol.function_circuit(spec, f"finish`{{{bits}}}",
                                         "finish_ref", work / "finish"))
        obs = ["phase", "sum_i", "sum_q"] + [f"x{r}{k}" for r in "iq" for k in range(8)]
        il = sby.yosys_prep(sby.amaranth_il(Halfband2(bits), "hb"), "hb",
                            f"expose {' '.join('w:' + o for o in obs)}\ncd hb\n"
                            + "".join(f"rename {o} {o}_o\n" for o in obs) + "cd\n", work / "dut")
        return {"hb": il}, dict(B=bits), refs
    return b


def _crc16(replace=None):
    from . import cryptol
    from amaranth import Elaboratable, Module, Signal
    from amaranth.back import rtlil
    from amaranth_ieee802154.rx import crc16_byte

    class C16(Elaboratable):
        def __init__(self):
            self.crc = Signal(16); self.data = Signal(8); self.nxt = Signal(16)

        def elaborate(self, platform):
            m = Module()
            m.d.comb += self.nxt.eq(crc16_byte(self.crc, self.data))
            return m
    c = C16()
    ref = cryptol.function_circuit(FCS, "crcByte", "crc_ref", _scratch("crc16-"), replace=replace)
    return {"c16": rtlil.convert(c, name="c16", ports=[c.crc, c.data, c.nxt])}, {}, (ref,)


NCO = HERE.parent / "packages" / "amaranth-dsp" / "spec" / "Nco.md"


def _nco(replace=None):
    from . import cryptol
    from amaranth_dsp import tunable_ddc as T
    il = sby.amaranth_il(T.TunableDdc(), "tddc")
    obs = ["sin1", "cos1", "v1", "acc", "inc_r", "quad0", "v0"]
    work = Path(_scratch("nco-prep-"))
    il = sby.yosys_prep(il, "tddc", "memory -nomap\nmemory_map\nopt -fast\n"
                        + f"expose {' '.join('w:' + o for o in obs)}\ncd tddc\n"
                        + "".join(f"rename {o} {o}_o\n" for o in obs) + "cd\n", work)
    ref = cryptol.step_circuit(NCO, "tick", "nco_ref", work / "ref", replace=replace)
    return {"tddc": il}, {}, (ref,)


PREMIX = HERE.parent / "packages" / "amaranth-dsp" / "spec" / "Premix.md"


def _premix(replace=None):
    from . import cryptol
    from amaranth_dsp.premix import Premix
    il = sby.amaranth_il(Premix(-1), "pm")
    obs = ["idx", "c0", "s0", "i0", "q0", "v0"]
    work = Path(_scratch("premix-prep-"))
    il = sby.yosys_prep(il, "pm", f"expose {' '.join('w:' + o for o in obs)}\ncd pm\n"
                        + "".join(f"rename {o} {o}_o\n" for o in obs) + "cd\n", work)
    refs = (cryptol.step_circuit(PREMIX, "tick", "premix_ref", work / "tick", invariant="inTable", replace=replace),
            cryptol.function_circuit(PREMIX, "\\(p : [6]) -> (c # s where (c, s) = oscillator p)", "osc_ref",
                                     work / "osc", replace=replace),
            cryptol.function_circuit(PREMIX, "\\(c : [12]) (s : [12]) (i : [12]) (q : [12]) -> "
                                     "(re # im where (re, im) = rotate (c, s) (i, q))", "rot_ref",
                                     work / "rot", replace=replace))
    return {"pm": il}, {}, refs


def _blerx_budget(space):
    def b():
        from amaranth_ble.rx import BleRx
        il = sby.amaranth_il(BleRx(), "blerx")
        obs = ["crun", "run", "swr1", "swr", "lastE"]
        il = sby.yosys_prep(il, "blerx", f"expose {' '.join('w:' + o for o in obs)}\ncd blerx\n"
                            + "".join(f"rename {o} {o}_o\n" for o in obs) + "cd\n", _scratch("bud-"))
        return {"blerx": il}, dict(SPACE=space)
    return b


PROOFS = [
    Proof("fft12_ctrl", _fft(12), "fft_ctrl.sv", "fft_ctrl", cheap=True,
          note="Fft(12): any stb_in pattern, on-grid sof_in -> one stb_out per strobe, sof after LAT strobes"),
    Proof("fft30_ctrl", _fft(30), "fft_ctrl.sv", "fft_ctrl",
          note="Fft(30): same as fft12_ctrl"),
    Proof("pfb12_ctrl", _pfb("zigbee"), "pfb_ctrl.sv", "pfb_ctrl", cheap=True,
          note="Pfb(12): strobes >= 2 clocks apart -> every D-th sample gives M consecutive strobes after LAT"),
    Proof("pfb30_ctrl", _pfb("ble"), "pfb_ctrl.sv", "pfb_ctrl",
          note="Pfb(30): same as pfb12_ctrl"),
    Proof("pfb12_ctrl_exact", _pfb("zigbee", True), "pfb_ctrl.sv", "pfb_ctrl", cheap=True,
          note="Pfb(12), strobe exactly every 2nd clock: output strobe never drops once up"),
    Proof("pfb30_ctrl_exact", _pfb("ble", True), "pfb_ctrl.sv", "pfb_ctrl",
          note="Pfb(30), strobe exactly every 2nd clock: output strobe never drops once up"),
]
PROOFS += [Proof(f"logenc_w{w}", _logenc(w), "logenc.sv", "logenc_chk", mode="bmc", engine="smtbmc z3",
                 depth=1, cheap=True, needs=("saw",),
                 note=f"log_encode({w}-bit) == logEncode of spec/LogEncode.md for all inputs")
           for w in (8, 16, 21, 24)]
PROOFS += [Proof(f"halfband_b{b}", _halfband(b), "halfband.sv", "halfband_chk", mode="prove", engine="smtbmc boolector",
                 depth=4, cheap=b in (16,), needs=("saw",),
                 note=f"Halfband2({b}): every output == the answer of spec/Halfband.md (delayed input, or the exact "
                      "weighted sum floored and clamped), any stb")
           for b in (4, 8, 12, 16, 20, 24)]
PROOFS.append(Proof("blerx_link", _blerx_link, "blerx_link.sv", "blerx_link", mode="prove", engine="smtbmc z3",
                    depth=4, cheap=True, needs=("saw",),
                    note="BleRx after sync (front end cut): dewhitening, bytes, length, CRC-24 check == the Cryptol "
                         "specification packages/amaranth-ble/spec/Link.md"))
PROOFS.append(Proof("blerxbank_link", _blerxbank_link, "blerxbank_link.sv", "blerxbank_link", mode="prove",
                    engine="smtbmc z3", depth=8, cheap=True, needs=("saw",),
                    note="BleRxBank's link stage, any bin, any traffic (cut at clock 22, per-bin state from the RAM "
                         "model): state and output events == the Cryptol specification Link.md, guard on"))
PROOFS.append(Proof("blerxbank_link_noguard", lambda: _blerxbank_link(guard=False), "blerxbank_link.sv",
                    "blerxbank_link", mode="prove", engine="smtbmc z3", depth=8, needs=("saw",),
                    note="same as blerxbank_link, BleRxBank(guard=False)"))
PROOFS.append(Proof("blerxbank_sched", _blerxbank_sched, "blerxbank_sched.sv", "blerxbank_sched", mode="prove",
                    engine="abc pdr", cheap=True,
                    note="BleRxBank's three per-bin memories: reads and writes of every entry alternate when a bin "
                         "comes back >= 3 clocks later (2: FAIL)"))
PROOFS.append(Proof("binstate_entry", _binstate_entry, "binstate_entry.sv", "binstate_entry", mode="prove",
                    engine="abc pdr", cheap=True,
                    note="BinState (LINK layout, 30 entries): every entry is a register with BinState's port timing "
                         "(the RAM model of blerxbank_link)"))
PROOFS.append(Proof("zbank_ctl_entry", lambda: _zbank_entry("ctl"), "binstate_entry.sv", "binstate_entry",
                    mode="prove", engine="abc pdr", cheap=True,
                    note="BinState (CTL layout, 12 entries, armed = 1): every entry is a register with BinState's "
                         "port timing (the RAM model of zbank_frame)"))
PROOFS.append(Proof("zbank_eval_entry", lambda: _zbank_entry("eval"), "binstate_entry.sv", "binstate_entry",
                    mode="prove", engine="abc pdr", cheap=True,
                    note="BinState (EVAL layout, 12 entries): every entry is a register with BinState's port timing "
                         "(the RAM model of zbank_eval)"))
PROOFS.append(Proof("zbank_frame", _zbank_frame, "zbank_frame.sv", "zbank_frame", mode="prove",
                    engine="smtbmc z3", depth=8, cheap=True, needs=("saw",),
                    note="ZigbeeRxBank's frame machine, any bin, any traffic (cut at clock 13, per-bin state from the "
                         "RAM model): state, events, busy and carrier == the Cryptol specification Frame.md (`frame`)"))
PROOFS.append(Proof("zbank_eval", _zbank_eval, "zbank_eval.sv", "zbank_eval", mode="prove",
                    engine="smtbmc yices", depth=8, cheap=True, needs=("saw",),
                    note="ZigbeeRxBank's symbol evaluator (one candidate per visit), any bin, any traffic (cut at "
                         "clock 7, evaluator and snapshot RAMs from models, count free): steps and decisions == "
                         "Frame.md (`evaluateCounted`), each count's snapshot and step the specification's"))
PROOFS.append(Proof("zbank_count", _zbank_count, "zbank_count.sv", "zbank_count", mode="prove",
                    engine="smtbmc yices", depth=6, cheap=True, needs=("saw",),
                    note="ZigbeeRxBank's evaluator counter (clocks 8-12): its XOR stage == Frame.md's `masked`, its "
                         "popcount == `count`, so its count == `candidate`, 4 clocks later"))
PROOFS.append(Proof("zrx_count", _zrx_count, "zrx_count.sv", "zrx_count", mode="prove",
                    engine="smtbmc yices", depth=6, cheap=True, needs=("saw",),
                    note="ZigbeeRx's evaluator counter: its XOR stage == Frame.md's `masked`, its popcount == "
                         "`count`, so its count == `candidate`, 4 clocks later"))
PROOFS.append(Proof("zrx_eval", _zrx_eval, "zrx_eval.sv", "zrx_eval", mode="prove", engine="smtbmc yices",
                    depth=8, cheap=True, needs=("saw",),
                    note="ZigbeeRx's symbol evaluator (48 candidates, one per clock, count free): run, step, "
                         "snapshot, best so far and decisions == Frame.md (`evaluateCounted`) 4 clocks behind, each "
                         "count's snapshot and step the specification's"))
PROOFS.append(Proof("zbank_sched", _zbank_sched, "zbank_sched.sv", "zbank_sched", mode="prove",
                    engine="smtbmc yices", depth=16, cheap=True,
                    note="ZigbeeRxBank's per-bin memories: every write lands its stage distance after a read of the "
                         "entry, no read within it, when a bin comes back >= 11 clocks later (10: FAIL)"))
PROOFS.append(Proof("nco_table", _nco, "nco.sv", "nco_chk", mode="prove", engine="smtbmc yices", depth=4, cheap=True,
                    pre="proc -norom", needs=("saw",),
                    note="TunableDdc's oscillator == oscillator of spec/Nco.md for every sample, any stb and increment"))
PROOFS.append(Proof("premix", _premix, "premix.sv", "premix_chk", mode="prove", engine="smtbmc yices", depth=4,
                    cheap=True, needs=("saw",),
                    note="Premix(-1): every output sample == mix of spec/Premix.md (table, products, floor), any stb"))
PROOFS.append(Proof("blerx_budget27", _blerx_budget(27), "blerx_budget.sv", "blerx_budget", mode="prove",
                    engine="abc pdr", cheap=True,
                    note="BleRx per-sample schedule: strobes >= 27 clocks apart never collide with the CORDIC, the "
                         "correlator or its tag capture (26 fails: the budget is tight)"))



def _with(builder, **extra):
    def b():
        out = builder()
        return (out[0], dict(out[1], **extra)) + tuple(out[2:])
    return b


PROOFS.append(Proof("fft12_anysof43", _with(_fft(12), ANYSOF=43), "fft_ctrl.sv", "fft_ctrl", mode="bmc",
                    engine="abc bmc3", depth=120, expect="FAIL",
                    note="an off-grid sof_in still mis-marks sof_out 43 strobes later"))
PROOFS.append(Proof("fft12_anysof44", _with(_fft(12), ANYSOF=44), "fft_ctrl.sv", "fft_ctrl", mode="bmc",
                    engine="abc bmc3", depth=60,
                    note="bounded (PDR timed out at 30 min): after an off-grid sof_in, sof_out is right again 44 strobes later (= latency 46 - 2)"))
PROOFS.append(Proof("fft30_anysof102", _with(_fft(30), ANYSOF=102), "fft_ctrl.sv", "fft_ctrl", mode="bmc",
                    engine="abc bmc3", depth=200, expect="FAIL", note="an off-grid sof_in mis-marks sof_out 102 strobes later"))
PROOFS.append(Proof("fft30_anysof103", _with(_fft(30), ANYSOF=103), "fft_ctrl.sv", "fft_ctrl", mode="bmc",
                    engine="abc bmc3", depth=110,
                    note="bounded: sof_out right again 103 strobes after an off-grid sof_in (= latency 105 - 2)"))
PROOFS.append(Proof("crc16_byte", _crc16, "crc16.sv", "crc16_chk", mode="bmc", engine="smtbmc z3", depth=1,
                    cheap=True, needs=("saw",),
                    note="802.15.4 crc16_byte == crcByte of spec/Fcs.md, all states x all bytes"))



BY_NAME = {p.name: p for p in PROOFS}


def run_proof(p, workdir=None, timeout=1800):
    built = p.build()
    ils, defines = built[0], built[1]
    verilog = tuple(p.verilog) + (tuple(built[2]) if len(built) > 2 else ())
    t0 = time.time()
    r = sby.run(p.name, ils, p.props, p.top, mode=p.mode, engine=p.engine, depth=p.depth, defines=defines,
                workdir=workdir, timeout=timeout, verilog=verilog, extra_script=p.extra, pre_script=p.pre,
                multiclock=p.multiclock)
    r.seconds = time.time() - t0
    return r


def main(argv):
    if not argv:
        for p in PROOFS:
            print(f"{p.name:28s} {p.mode:6s} {p.engine:12s} {'cheap' if p.cheap else '     '} {p.note}")
        return 0
    names = argv
    if names == ["all"]:
        names = [p.name for p in PROOFS]
    elif names == ["cheap"]:
        names = [p.name for p in PROOFS if p.cheap]
    bad = 0
    for n in names:
        p = BY_NAME[n]
        r = run_proof(p)
        ok = r.status == p.expect
        bad += not ok
        line = dict(name=n, status=r.status, expect=p.expect, seconds=round(r.seconds, 1), mode=p.mode,
                    engine=p.engine, depth=p.depth, when=time.strftime("%Y-%m-%d %H:%M"))
        print(json.dumps(line), flush=True)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
