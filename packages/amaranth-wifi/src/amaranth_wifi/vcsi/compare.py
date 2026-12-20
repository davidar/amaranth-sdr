"""Compare vwificsi words (and debug records) with the bit-exact model fixed.py on the same samples."""
import numpy as np

from .. import fixed as fx


def model_words(recs, chan=1, ts_base=0):
    out = []
    for r in recs:
        if r.emit:
            out.append(fx.record_words(r, chan=chan, ts_base=ts_base))
    return out


def split_records(words):
    """Source-53 words -> list of records (each a list of words SOF..EOF); stray words are dropped."""
    recs, cur = [], None
    for w in words:
        if (w >> 26) != fx.SRC_WIFI:
            continue
        kind = (w >> 24) & 3
        if kind == 3:                                   # status record words (between records)
            continue
        if kind == 0:
            cur = [w]
        elif cur is not None:
            cur.append(w)
            if kind == 2:
                recs.append(cur); cur = None
    return recs


def diff_records(gw, model):
    """Records matched by SOF word; returns (n_equal, list of (index, kind, detail))."""
    by_sof = {r[0]: r for r in gw}
    eq, bad = 0, []
    for k, r in enumerate(model):
        g = by_sof.pop(r[0], None)
        if g is None:
            bad.append((k, "missing", hex(r[0])))
        elif g != r:
            d = [(j, hex(a), hex(b)) for j, (a, b) in enumerate(zip(r, g)) if a != b]
            bad.append((k, "differs", (len(r), len(g), d[:6])))
        else:
            eq += 1
    for s, g in by_sof.items():
        bad.append((-1, "extra", hex(s)))
    return eq, bad
