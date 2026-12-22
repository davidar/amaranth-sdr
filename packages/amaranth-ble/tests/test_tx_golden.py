"""BleTx against clock-by-clock traces of the BleTx that predates BleFramer and amaranth_dsp.gfsk.GfskMod (amaranth-sdr
b7677a3, where framing and symbol engine were one block): ready, busy, strobe and every I/Q sample at the same clocks,
for BLE frames, a slow producer, an underrun, a long PDU and frames back to back. tests/data/bletx_golden.npz was
written by that code through simutil.run_tx_frames on the frame lists in bletx_cases.py."""
import os

import numpy as np
import pytest

from amaranth_ble.simutil import run_tx_frames
from amaranth_ble.tx import BleTx
from bletx_cases import CASES

GOLDEN = np.load(os.path.join(os.path.dirname(__file__), "data", "bletx_golden.npz"))


def golden(name):
    n = int(GOLDEN[name + "/n"][0])
    g = {k: np.unpackbits(GOLDEN[name + "/" + k])[:n].astype(np.int64) for k in ("ready", "busy", "stb")}
    return g, GOLDEN[name + "/i"].astype(np.int64), GOLDEN[name + "/q"].astype(np.int64)


@pytest.mark.parametrize("name", list(CASES))
def test_bletx_matches_golden(name):
    t = run_tx_frames(BleTx(), CASES[name])
    g, gi, gq = golden(name)
    assert len(t["stb"]) == len(g["stb"])
    for k in ("ready", "busy", "stb"):
        assert np.array_equal(t[k], g[k]), k
    s = t["stb"].astype(bool)
    assert np.array_equal(t["i"][s], gi) and np.array_equal(t["q"][s], gq)
