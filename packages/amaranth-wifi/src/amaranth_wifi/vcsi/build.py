"""Build WifiCsi on its own for Verilator: Amaranth -> RTLIL -> Yosys -> wificsi.v -> Verilator -> `vwificsi`.

Configurations: block/nblk of the noise floor (the real 16384 x 8, or a short one so synthetic tests detect
after a few thousand samples) and debug on/off. Cached in <build root>/vwifi/<name>/ (_vtools.build_root(); rebuilt when
amaranth_wifi or amaranth_dsp sources are newer).

    python -m amaranth_wifi.vcsi.build [--block N] [--nblk N] [--debug]       # prints the executable's path
"""
import argparse, os, shutil, subprocess, sys, time
from pathlib import Path

from .._vtools import tool_env, verilator_bin, yosys_cmd, VFLAGS, PKG, build_root

HERE = Path(__file__).resolve().parent
BUILD = build_root() / "vwifi"


def _sources():
    import amaranth_dsp
    dsp = Path(amaranth_dsp.__file__).parent
    return [p for p in [*PKG.glob("*.py"), *dsp.glob("*.py")]
            if not p.name.startswith("test_")]


def name(block, nblk, debug):
    return f"b{block}x{nblk}{'-dbg' if debug else ''}"


def gen_verilog(block, nblk, debug, force=False):
    from amaranth.back import rtlil
    from amaranth_wifi.wifirx import WifiCsi
    d = BUILD / name(block, nblk, debug); d.mkdir(parents=True, exist_ok=True)
    v = d / "wificsi.v"
    if v.exists() and not force and v.stat().st_mtime > max(p.stat().st_mtime for p in _sources()):
        return v
    t = time.time()
    il = d / "wificsi.il"
    import warnings
    with warnings.catch_warnings():               # the reference harness of a deprecated block (wifirx.py)
        warnings.simplefilter("ignore", DeprecationWarning)
        dut = WifiCsi(block=block, nblk=nblk, debug=debug)
    il.write_text(rtlil.convert(dut, name="wificsi"))
    # relative names, run in the build directory: Amaranth's bundled (WebAssembly) Yosys sees only its working directory
    script = f"read_rtlil {il.name}; proc -nomux -norom; memory_collect; write_verilog -norename {v.name}.tmp"
    subprocess.run([*yosys_cmd(), "-q", "-p", script], check=True, env=tool_env(), stderr=subprocess.DEVNULL, cwd=d)
    os.replace(f"{v}.tmp", v)
    print(f"[vwifi] {v} in {time.time() - t:.0f} s", file=sys.stderr)
    return v


def build_exe(block=16384, nblk=8, debug=False, force=False):
    v = gen_verilog(block, nblk, debug, force)
    obj = v.parent / "obj"
    exe = obj / "vwificsi"
    srcs = [v, HERE / "main.cpp"]
    if exe.exists() and not force and exe.stat().st_mtime > max(s.stat().st_mtime for s in srcs):
        return exe
    shutil.rmtree(obj, ignore_errors=True)    # stale dependency files would point at old source paths
    t = time.time()
    cflags = "-O2 -march=native" + (" -DWIFI_DEBUG" if debug else "")
    cmd = [verilator_bin(), "--cc", "--exe", "--build", "-j", "16", "--top-module", "wificsi", *VFLAGS,
           "-CFLAGS", cflags, "--Mdir", str(obj), "-o", "vwificsi", str(v), str(HERE / "main.cpp")]
    r = subprocess.run(cmd, env=tool_env(), capture_output=True, text=True)
    if r.returncode:
        sys.stderr.write(r.stdout[-4000:] + r.stderr[-4000:]); raise RuntimeError("verilator build failed")
    print(f"[vwifi] verilated {name(block, nblk, debug)} in {time.time() - t:.0f} s", file=sys.stderr)
    return exe


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--block", type=int, default=16384)
    ap.add_argument("--nblk", type=int, default=8)
    ap.add_argument("--debug", action="store_true")
    ap.add_argument("--force", action="store_true")
    a = ap.parse_args()
    print(build_exe(a.block, a.nblk, a.debug, a.force))
