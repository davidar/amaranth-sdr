"""Build WifiApRx (aprx.py) for Verilator: Amaranth -> RTLIL -> Yosys -> wifiaprx.v -> `vwifiaprx`.

Same recipe as amaranth_wifi/vcsi/build.py. Cached in <build root>/vaprx/<name>/ (rebuilt when amaranth_wifi or amaranth_dsp
sources are newer).

    python -m amaranth_wifi.vaprx.build [--block N] [--nblk N] [--debug] [--csi] [--rotator mult]
"""
import argparse, os, shutil, subprocess, sys, time
from pathlib import Path

from .._vtools import tool_env, verilator_bin, yosys_cmd, VFLAGS, build_root
from ..vcsi.build import _sources

HERE = Path(__file__).resolve().parent
BUILD = build_root() / "vaprx"


def name(block, nblk, debug, csi=False, rotator="cordic"):
    return f"b{block}x{nblk}{'-dbg' if debug else ''}{'-csi' if csi else ''}{'-' + rotator if rotator != 'cordic' else ''}"


def gen_verilog(block, nblk, debug, force=False, csi=False, rotator="cordic"):
    from amaranth.back import rtlil
    from amaranth_wifi.aprx import WifiApRx
    d = BUILD / name(block, nblk, debug, csi, rotator); d.mkdir(parents=True, exist_ok=True)
    v = d / "wifiaprx.v"
    if v.exists() and not force and v.stat().st_mtime > max(p.stat().st_mtime for p in _sources()):
        return v
    t = time.time()
    il = d / "wifiaprx.il"
    il.write_text(rtlil.convert(WifiApRx(block=block, nblk=nblk, debug=debug, csi=csi, rotator=rotator), name="wifiaprx"))
    # relative names, run in the build directory: Amaranth's bundled (WebAssembly) Yosys sees only its working directory
    script = f"read_rtlil {il.name}; proc -nomux -norom; memory_collect; write_verilog -norename {v.name}.tmp"
    subprocess.run([*yosys_cmd(), "-q", "-p", script], check=True, env=tool_env(), stderr=subprocess.DEVNULL, cwd=d)
    os.replace(f"{v}.tmp", v)
    print(f"[vaprx] {v} in {time.time() - t:.0f} s", file=sys.stderr)
    return v


def build_exe(block=16384, nblk=8, debug=False, force=False, csi=False, rotator="cordic"):
    v = gen_verilog(block, nblk, debug, force, csi, rotator)
    obj = v.parent / "obj"
    exe = obj / "vwifiaprx"
    srcs = [v, HERE / "main.cpp"]
    if exe.exists() and not force and exe.stat().st_mtime > max(s.stat().st_mtime for s in srcs):
        return exe
    shutil.rmtree(obj, ignore_errors=True)    # stale dependency files would point at old source paths
    t = time.time()
    cflags = "-O2 -march=native" + (" -DWIFI_DEBUG" if debug else "") + (" -DWIFI_CSI" if csi else "")
    cmd = [verilator_bin(), "--cc", "--exe", "--build", "-j", "16", "--top-module", "wifiaprx", *VFLAGS,
           "-CFLAGS", cflags, "--Mdir", str(obj), "-o", "vwifiaprx", str(v), str(HERE / "main.cpp")]
    r = subprocess.run(cmd, env=tool_env(), capture_output=True, text=True)
    if r.returncode:
        sys.stderr.write(r.stdout[-4000:] + r.stderr[-4000:]); raise RuntimeError("verilator build failed")
    print(f"[vaprx] verilated {name(block, nblk, debug, csi, rotator)} in {time.time() - t:.0f} s", file=sys.stderr)
    return exe


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--block", type=int, default=16384)
    ap.add_argument("--nblk", type=int, default=8)
    ap.add_argument("--debug", action="store_true")
    ap.add_argument("--force", action="store_true")
    ap.add_argument("--csi", action="store_true", help="WifiApRx(csi=True): the channel-state reports as well")
    ap.add_argument("--rotator", default="cordic", help="WifiApRx(rotator=)")
    a = ap.parse_args()
    print(build_exe(a.block, a.nblk, a.debug, a.force, a.csi, a.rotator))
