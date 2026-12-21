# SPDX-License-Identifier: MIT
"""The cheap proofs (each well under a minute; all of them in a few minutes), plus one mutant per property file that
must FAIL, so a vacuous harness cannot pass silently.

    python -m pytest -m formal formal -q        # from the repository root, with the packages installed

The expensive ones (fft30_ctrl ~15 min, halfband widths other than 16, nco_table_prove, the off-grid sof bounds) run
with `python -m formal.proofs NAME`; README.md has their times.
"""
import pytest

from . import sby
from .proofs import PROOFS, run_proof, _pfb, _logenc, _crc16, _halfband, _fft, _blerx_bits, _premix, _nco, _blerx_budget

pytestmark = pytest.mark.formal

CHEAP = [p for p in PROOFS if p.cheap]


@pytest.mark.parametrize("p", CHEAP, ids=[p.name for p in CHEAP])
def test_proof(p, tmp_path):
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


def test_mutant_logenc(tmp_path):
    ils, d = _logenc(21)()
    _mut("le", ils, "logenc.sv", "logenc_chk", dict(d, MUT=1234567), mode="bmc", engine="smtbmc z3", depth=1,
         tmp_path=tmp_path)


def test_mutant_crc16(tmp_path):
    ils, d = _crc16()
    _mut("crc", ils, "crc16.sv", "crc16_chk", {"POLY": "16'h8409"}, mode="bmc", engine="smtbmc z3", depth=1,
         tmp_path=tmp_path)


def test_mutant_halfband_tap(tmp_path):
    ils, d = _halfband(8)()
    _mut("hb", ils, "halfband.sv", "halfband_chk", dict(d, T2=d["T2"] + 1), tmp_path=tmp_path)


def test_mutant_blerx_crc_poly(tmp_path):
    ils, d = _blerx_bits()
    _mut("blerx", ils, "blerx_bits.sv", "blerx_bits", {"CPOLY": "24'h5A6001"}, mode="bmc", engine="smtbmc z3",
         depth=40, tmp_path=tmp_path)


def test_mutant_premix_step(tmp_path):
    ils, d, v = _premix(step_override=59)
    r = sby.run("premix_mut", ils, "premix.sv", "premix_chk", defines=d, verilog=v, workdir=tmp_path / "pm", timeout=600)
    assert r.status == "FAIL", r.status


def test_mutant_nco_table(tmp_path):
    ils, d, v = _nco(mut=True)
    r = sby.run("nco_mut", ils, "nco.sv", "nco_chk", mode="bmc", engine="abc bmc3", depth=8, defines=d, verilog=v,
                pre_script="proc -norom",
                workdir=tmp_path / "nco", timeout=600)
    assert r.status == "FAIL", r.status


def test_blerx_budget_is_tight(tmp_path):
    ils, d = _blerx_budget(26)()
    r = sby.run("bud26", ils, "blerx_budget.sv", "blerx_budget", defines=d, workdir=tmp_path / "b", timeout=600)
    assert r.status == "FAIL", r.status
