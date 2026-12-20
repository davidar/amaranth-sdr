# SPDX-License-Identifier: MIT
"""CmosCore against the 0.1.0 golden netlist (tests/golden), bounded sequential equivalence for all inputs.

A change to the core that alters any output on any cycle within DEPTH cycles of reset fails this test; a
behaviour change that is intended needs a new golden and a CHANGELOG entry. The cheap run (depth 8) is a smoke
test; the full run (depth 40) is marked slow (a few minutes). Needs yosys on PATH.
"""
import os, shutil, subprocess
from pathlib import Path

import pytest

HERE = Path(__file__).parent
pytestmark = [pytest.mark.formal, pytest.mark.skipif(not shutil.which("yosys"), reason="yosys missing")]


def run(tmp_path, depth, gate=None, gate_module="cmos_core_gate"):
    from amaranth_ad9361.cmos import generate
    if gate is None:
        gate = tmp_path / "gate.v"
        generate(str(tmp_path / "top.v"), core_path=str(gate), core_name=gate_module)
    r = subprocess.run(["sh", str(HERE / "equiv.sh"), str(HERE / "golden" / "cmos_core_0.1.0.v"),
                        "cmos_core_golden", str(gate), gate_module],
                       env=dict(os.environ, DEPTH=str(depth), WORK=str(tmp_path / "w")),
                       capture_output=True, text=True, timeout=7200)
    return r.returncode, r.stdout


def test_equiv_golden_smoke(tmp_path):
    rc, out = run(tmp_path, 8)
    assert rc == 0 and "EQUIVALENT" in out, out


@pytest.mark.slow
def test_equiv_golden_40(tmp_path):
    rc, out = run(tmp_path, 40)
    assert rc == 0 and "EQUIVALENT" in out, out


def test_equiv_catches_a_mutant(tmp_path):
    """Negative control: start one register of the golden at the other value; the check must fail."""
    src = (HERE / "golden" / "cmos_core_0.1.0.v").read_text()
    assert src.count("reg io_tog = 1'h0;") == 1
    src = src.replace("reg io_tog = 1'h0;", "reg io_tog = 1'h1;")
    mut = tmp_path / "mut.v"
    mut.write_text(src.replace("module cmos_core_golden", "module cmos_core_mut"))
    rc, out = run(tmp_path, 4, gate=mut, gate_module="cmos_core_mut")
    assert rc != 0 and "NOT EQUIVALENT" in out, out
