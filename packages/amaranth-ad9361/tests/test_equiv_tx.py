# amaranth: UnusedElaboratable=no
# SPDX-License-Identifier: MIT
"""IqGuard and HostWdt against their 0.1.0 golden netlists (tests/golden/iqguard_0.1.0.v, hostwdt_0.1.0.v),
bounded sequential equivalence for all inputs.

The goldens are generated with small parameters (GUARD_KW, WDT_KW below) so that every behaviour falls inside the
depth: with them a length cut comes after 13 clocks, a starvation cut after 5, the minimum hold is 6 clocks, the
duty window 32 clocks, and the watchdog's unit 4 clocks with a 3-bit timeout. The parameters only set constants
and widths; the logic between the registers is the same at the default values. Negative controls: a netlist with
the hold one clock longer, and one with a different watchdog unit, must fail. Needs yosys on PATH.

To regenerate a golden after an intended behaviour change (and a CHANGELOG entry):
    python tests/test_equiv_tx.py
"""
import os, shutil, subprocess, sys
from pathlib import Path

import pytest

HERE = Path(__file__).parent
GOLDEN = {"iqguard": HERE / "golden" / "iqguard_0.1.0.v", "hostwdt": HERE / "golden" / "hostwdt_0.1.0.v"}
GUARD_KW = dict(len_shift=2, idle_shift=1, hold_clocks=6, window_log2=5, len_default=3, idle_default=2,
                len_bits=3, idle_bits=2)
WDT_KW = dict(unit_log2=2, timeout_bits=3, count_bits=3)


def netlist(which, name, **kw):
    from amaranth.back import verilog
    from amaranth_ad9361.tx import HostWdt, IqGuard
    if which == "iqguard":
        g = IqGuard(**{**GUARD_KW, **kw})
        ports = [g.busy, g.starved, g.chain, g.len_lim, g.idle_lim, g.cut, g.duty_block, g.hold, g.ev_len,
                 g.ev_idle, g.ev_duty]
    else:
        g = HostWdt(**{**WDT_KW, **kw})
        ports = [g.timeout, g.load, g.feed, g.tripped, g.trips, g.ev]
    return verilog.convert(g, name=name, ports=ports, emit_src=False)


def run(tmp_path, which, depth, gate_text=None):
    gate = tmp_path / "gate.v"
    gate.write_text(gate_text if gate_text is not None else netlist(which, which + "_gate"))
    r = subprocess.run(["sh", str(HERE / "equiv.sh"), str(GOLDEN[which]), which + "_golden", str(gate),
                        which + "_gate"],
                       env=dict(os.environ, DEPTH=str(depth), WORK=str(tmp_path / "w")),
                       capture_output=True, text=True, timeout=7200)
    return r.returncode, r.stdout


@pytest.mark.parametrize("which", ["iqguard", "hostwdt"])
@pytest.mark.formal
@pytest.mark.skipif(not shutil.which("yosys"), reason="yosys missing")
def test_equiv_tx_golden(tmp_path, which):
    rc, out = run(tmp_path, which, 40)
    assert rc == 0 and "EQUIVALENT" in out, out


@pytest.mark.parametrize("which", ["iqguard", "hostwdt"])
@pytest.mark.slow
@pytest.mark.formal
@pytest.mark.skipif(not shutil.which("yosys"), reason="yosys missing")
def test_equiv_tx_golden_deep(tmp_path, which):
    rc, out = run(tmp_path, which, 80)
    assert rc == 0 and "EQUIVALENT" in out, out


@pytest.mark.parametrize("which,kw", [("iqguard", dict(hold_clocks=7)), ("hostwdt", dict(unit_log2=1))])
@pytest.mark.formal
@pytest.mark.skipif(not shutil.which("yosys"), reason="yosys missing")
def test_equiv_tx_catches_a_mutant(tmp_path, which, kw):
    rc, out = run(tmp_path, which, 40, gate_text=netlist(which, which + "_gate", **kw))
    assert rc != 0 and "NOT EQUIVALENT" in out, out


if __name__ == "__main__":
    for which, path in GOLDEN.items():
        path.write_text(netlist(which, which + "_golden"))
        print("wrote", path)
    sys.exit(0)
