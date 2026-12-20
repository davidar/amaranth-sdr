"""Run vwificsi on an int16 (n, 2) array or a slice of an .npy file; return the words (and debug records)."""
import os, subprocess, tempfile
import numpy as np

from .._vtools import npy_data_offset
from .build import build_exe


def run_array(iq, block=256, nblk=2, debug=False, tail=20000, cmds=()):
    """iq: int (n, 2) array of 12-bit I, Q. Returns (words, dbg) with dbg an (m, 3) int64 array or None."""
    exe = build_exe(block, nblk, debug)
    with tempfile.TemporaryDirectory() as d:
        src = os.path.join(d, "in.bin"); np.ascontiguousarray(iq, dtype=np.int16).tofile(src)
        return _run(exe, src, 0, len(iq), d, tail, cmds, debug)


def run_file(path, start, count, block=16384, nblk=8, debug=False, tail=0, cmds=(), workdir=None):
    exe = build_exe(block, nblk, debug)
    off = npy_data_offset(path) + 4 * start
    with tempfile.TemporaryDirectory(dir=workdir) as d:
        return _run(exe, path, off, count, d, tail, cmds, debug)


def _run(exe, src, off, count, d, tail, cmds, debug):
    out = os.path.join(d, "words.u32"); dbg = os.path.join(d, "dbg.bin")
    args = [str(exe), src, str(off), str(count), out, "--tail", str(tail)]
    if cmds:
        cf = os.path.join(d, "cmds.u32"); np.asarray(cmds, np.uint32).tofile(cf); args += ["--cmds", cf]
    if debug:
        args += ["--dbg", dbg]
    r = subprocess.run(args, capture_output=True, text=True)
    if r.returncode:
        raise RuntimeError(r.stderr[-2000:])
    words = np.fromfile(out, np.uint32).tolist()
    recs = np.fromfile(dbg, np.int64).reshape(-1, 3) if debug and os.path.exists(dbg) else None
    return words, recs
