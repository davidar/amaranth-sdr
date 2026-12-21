# SPDX-License-Identifier: MIT
"""Fuzz harness checks: every seed passes its oracles, every recorded reproducer behaves as recorded (an open finding
still reproduces with its signature; a record marked "fixed" produces no finding), and a 30 s smoke campaign finds
nothing. Needs verilator (and a C++ compiler); skipped otherwise. Not part of the package's default test run:

    python -m pytest fuzz -q
"""
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import build as B   # noqa: E402
import fuzz as F    # noqa: E402

pytestmark = pytest.mark.skipif(not B.verilator_bin(), reason="verilator missing")


def _run(trace):
    exe = B.build("gpif")
    p = B.BUILD / "gpif" / "tmp" / "pytest.bin"
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_bytes(F.target_mod("gpif")[0](trace))
    r = subprocess.run([str(exe), "run", str(p)], capture_output=True, text=True, timeout=600)
    return F.parse_res(r.stdout.strip())


def test_seeds_pass():
    bad = {n: _run(tr)["find"][:3] for n, tr in F.target_mod("gpif")[1]().items()}
    bad = {n: f for n, f in bad.items() if f}
    assert not bad, bad


REPROS = sorted(HERE.glob("repro/*.json"))


@pytest.mark.parametrize("path", REPROS, ids=[p.stem for p in REPROS])
def test_reproducer(path):
    rec = json.loads(path.read_text())
    res = _run(rec["trace"])
    if rec.get("fixed"):
        assert not res["find"], (rec["fixed"], res["find"])
    else:
        assert F.signature(res["find"]) == rec["signature"], res["find"]


def test_smoke_30s(tmp_path):
    out = tmp_path / "gpif"
    assert F.main(["--minutes", "0.5", "--jobs", "2", "--out", str(out), "--fresh", "--no-minimise",
                   "--no-coverage"]) == 0
    sigs = {s for s in json.loads((out / "summary.json").read_text())["signatures"] if s}
    assert not sigs, sigs
