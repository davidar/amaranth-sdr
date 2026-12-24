"""Run vwifiaprx on an int16 (n, 2) array or a slice of an .npy file; return words, rx_end events, debug records.
With csi=True the build is WifiApRx(csi=True) and the last run's report words (source 53) are in `last_csi()`;
csi_hold holds csi_ready low for that many clocks after the commands (a stalled consumer)."""
import os, subprocess, tempfile
import numpy as np

from .._vtools import npy_data_offset
from .build import build_exe


def run_array(iq, block=1024, nblk=6, debug=False, tail=20000, cmds=(), csi=False, csi_hold=0, rotator="cordic",
              max_rate=54, htsig=False):
    exe = build_exe(block, nblk, debug, csi=csi, rotator=rotator, max_rate=max_rate, htsig=htsig)
    with tempfile.TemporaryDirectory() as d:
        src = os.path.join(d, "in.bin"); np.ascontiguousarray(iq, dtype=np.int16).tofile(src)
        return _run(exe, src, 0, len(iq), d, tail, cmds, debug, csi, csi_hold)


def run_file(path, start, count, block=16384, nblk=8, debug=False, tail=0, cmds=(), workdir=None, csi=False,
             csi_hold=0, rotator="cordic", max_rate=54, htsig=False):
    exe = build_exe(block, nblk, debug, csi=csi, rotator=rotator, max_rate=max_rate, htsig=htsig)
    off = npy_data_offset(path) + 4 * start
    with tempfile.TemporaryDirectory(dir=workdir) as d:
        return _run(exe, path, off, count, d, tail, cmds, debug, csi, csi_hold)


def last_csi():
    """The report words (source 53) of the last csi=True run."""
    return getattr(_run, "csi", None)


def _run(exe, src, off, count, d, tail, cmds, debug, csi=False, csi_hold=0):
    out = os.path.join(d, "words.u32"); dbg = os.path.join(d, "dbg.bin"); ev = os.path.join(d, "ev.bin")
    cca = os.path.join(d, "cca.bin"); cw = os.path.join(d, "csi.u32")
    args = [str(exe), src, str(off), str(count), out, "--tail", str(tail), "--ev", ev, "--cca", cca]
    if csi:
        args += ["--csi", cw, "--csi-hold", str(csi_hold)]
    if cmds:
        cf = os.path.join(d, "cmds.u32"); np.asarray(cmds, np.uint32).tofile(cf); args += ["--cmds", cf]
    if debug:
        args += ["--dbg", dbg]
    r = subprocess.run(args, capture_output=True, text=True)
    if r.returncode:
        raise RuntimeError(r.stderr[-2000:])
    words = np.fromfile(out, np.uint32).tolist()
    evs = np.fromfile(ev, np.int64).reshape(-1, 4) if os.path.exists(ev) else np.zeros((0, 4), np.int64)
    recs = np.fromfile(dbg, np.int64).reshape(-1, 3) if debug and os.path.exists(dbg) else None
    _run.cca = np.fromfile(cca, np.int64).reshape(-1, 3) if os.path.exists(cca) else None   # last run's CCA edges
    _run.csi = np.fromfile(cw, np.uint32).tolist() if csi and os.path.exists(cw) else None
    return words, evs, recs
