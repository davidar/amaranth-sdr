# SPDX-License-Identifier: MIT
"""Acceptance against an independent encoder: every vector in ``tests/vectors`` holds the chirp ids gr-lora_sdr sent
for a payload (tests/vectors/README.md). The bit chain must agree with them both ways, and the receiver must decode
the frame rebuilt from them through a channel."""

import json
import os

import pytest

from amaranth_lora import model, rx
from common import SIDECARS, vector_iq


@pytest.mark.skipif(not SIDECARS, reason="no vectors")
@pytest.mark.parametrize("js", SIDECARS, ids=lambda p: os.path.basename(p)[:-5])
def test_bit_chain_equals_the_independent_encoder(js):
    meta = json.load(open(js))
    h, p = meta["header"], bytes.fromhex(meta["payload_hex"])
    assert model.encode(p, meta["sf"], h["cr_field"], h["crc"], meta["ldro"]) == meta["chirp_ids"]   # padding included
    d = model.decode(meta["chirp_ids"], meta["sf"], meta["ldro"])
    assert d.ok and d.payload == p and d.codeword_errors == 0
    assert (d.header.length, d.header.cr_field, d.header.crc) == (h["length"], h["cr_field"], h["crc"])
    assert d.crc_ok is (True if h["crc"] else None)          # no CRC in the frame: nothing to judge


@pytest.mark.skipif(not SIDECARS, reason="no vectors")
@pytest.mark.parametrize("js", SIDECARS, ids=lambda p: os.path.basename(p)[:-5])
def test_receiver_decodes_the_vector(js):
    meta = json.load(open(js))
    z, fs = vector_iq(meta)
    sf, bw = meta["sf"], meta["bw_hz"]
    got = rx.receive(z, fs, sf, bw)
    assert len(got) == 1
    fr = got[0]
    assert fr.ok and fr.payload.hex() == meta["payload_hex"]
    assert fr.ids == meta["chirp_ids"]
    assert tuple(fr.sync_ids) == tuple(meta["sync_chirp_ids"])
    assert abs(fr.cfo_bins - meta["channel"]["cfo_hz"] / (bw / (1 << sf))) < 0.25
