"""User-supplied air recordings for the `air` tests and tools.

A recording is a .npy array of int16 (n, 2) I/Q at 60 MS/s, as an AD9361 at 60 MS/s delivers it; an optional
sidecar `<name>.json` may give the LO as "lo" (Hz) and the Wi-Fi channel centre as "fc" (Hz). Nothing is shipped:
point AMARANTH_WIFI_AIR_DIR (or AMARANTH_WIFI_AIR_DIR) at a directory of recordings to run the tests that use them.
Without a sidecar the LO is 2429 MHz and the channel centre AMARANTH_WIFI_AIR_FC (default 2412 MHz, Wi-Fi channel 1).
"""
from __future__ import annotations

import glob
import json
import os

LO_DEFAULT = 2429e6


def air_dir():
    d = os.environ.get("AMARANTH_WIFI_AIR_DIR") or os.environ.get("AMARANTH_WIFI_AIR_DIR")
    return d if d and os.path.isdir(d) else None


def recordings(limit=None):
    """Recordings in the air directory, sorted by name ([] when none is configured)."""
    d = air_dir()
    files = sorted(glob.glob(os.path.join(d, "*.npy"))) if d else []
    return files[:limit] if limit else files


def meta(path):
    """(fc, lo) in Hz for a recording, from its sidecar json or the defaults."""
    side = os.path.splitext(path)[0] + ".json"
    j = {}
    if os.path.exists(side):
        try:
            j = json.load(open(side))
        except (OSError, ValueError):
            j = {}
    fc = float(j.get("fc") or os.environ.get("AMARANTH_WIFI_AIR_FC") or 2412e6)
    return fc, float(j.get("lo") or LO_DEFAULT)
