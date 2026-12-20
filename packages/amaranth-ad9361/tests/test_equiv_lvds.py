# SPDX-License-Identifier: MIT
"""LvdsCore against the 0.1.0 golden netlist (tests/golden/lvds_core_0.1.0.v, generated with sync_wait=4), bounded
sequential equivalence for all inputs.

Every register steps once per solver step whatever its clock edge (the two clock ports and the falling-edge hand-over
copy are the same in both netlists), so the check covers the logic between registers; the edge assignment itself is
covered by the unit tests. With sync_wait=4 the start wait, the first search, slips, alignment, the checker and the
counters all fall inside the depth. The cheap run (depth 12) is a smoke test; the full run (depth 30) is marked slow
(a few minutes). Needs yosys on PATH.
"""
import os, shutil, subprocess
from pathlib import Path

import pytest

HERE = Path(__file__).parent
GOLDEN = HERE / "golden" / "lvds_core_0.1.0.v"
pytestmark = [pytest.mark.formal, pytest.mark.skipif(not shutil.which("yosys"), reason="yosys missing")]


def run(tmp_path, depth, gate=None, gate_module="lvds_core_gate"):
    from amaranth_ad9361.lvds import generate
    if gate is None:
        gate = tmp_path / "gate.v"
        generate(str(tmp_path / "top.v"), core_path=str(gate), core_name=gate_module, sync_wait=4)
    r = subprocess.run(["sh", str(HERE / "equiv.sh"), str(GOLDEN), "lvds_core_golden", str(gate), gate_module],
                       env=dict(os.environ, DEPTH=str(depth), WORK=str(tmp_path / "w")),
                       capture_output=True, text=True, timeout=7200)
    return r.returncode, r.stdout


def test_equiv_lvds_golden_smoke(tmp_path):
    rc, out = run(tmp_path, 12)
    assert rc == 0 and "EQUIVALENT" in out, out


@pytest.mark.slow
def test_equiv_lvds_golden_30(tmp_path):
    rc, out = run(tmp_path, 30)
    assert rc == 0 and "EQUIVALENT" in out, out


def test_equiv_lvds_catches_a_mutant(tmp_path):
    """Negative control: the frame pattern one bit off in the golden; the check must fail."""
    src = GOLDEN.read_text()
    n = src.count("8'hf0")
    assert n >= 1
    mut = tmp_path / "mut.v"
    mut.write_text(src.replace("8'hf0", "8'hf8").replace("module lvds_core_golden", "module lvds_core_mut"))
    rc, out = run(tmp_path, 12, gate=mut, gate_module="lvds_core_mut")
    assert rc != 0 and "NOT EQUIVALENT" in out, out
