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
