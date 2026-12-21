# SPDX-License-Identifier: MIT
"""Build the fuzz target: generate FlatSlaveFifo32's Verilog (variant 12/12/5/5), Verilate it with line + toggle
coverage, link the C++ harness. The executable lands in fuzz/build/gpif/obj/. Needs verilator on PATH (or HDL_BIN).

    python fuzz/build.py      # prints the executable path
"""
import argparse, os, shutil, subprocess, sys, time
from pathlib import Path

HERE = Path(__file__).resolve().parent
BUILD = Path(os.environ.get("FUZZ_BUILD", HERE / "build"))
HDL_BIN = os.environ.get("HDL_BIN", "")

TARGETS = {"gpif": dict(kind="gpif")}


def tool_env():
    env = dict(os.environ)
    if HDL_BIN and os.path.isdir(HDL_BIN) and HDL_BIN not in env.get("PATH", ""):
        env["PATH"] = HDL_BIN + os.pathsep + env.get("PATH", "")
    env.setdefault("AMARANTH_USE_YOSYS", "system")
    return env


def verilator_bin():
    p = os.path.join(HDL_BIN, "verilator") if HDL_BIN else ""
    return p if p and os.path.exists(p) else shutil.which("verilator")


VFLAGS = ["-O3", "--x-assign", "fast", "--x-initial", "fast", "-Wno-fatal", "-Wno-lint", "-Wno-style",
          "-Wno-MULTIDRIVEN", "-Wno-UNOPTFLAT", "--coverage-line", "--coverage-toggle"]


def _newer(dst, srcs):
    return dst.exists() and dst.stat().st_mtime > max(Path(s).stat().st_mtime for s in srcs)


def gen_gpif(d):
    import amaranth_fx3.slavefifo as S
    v = d / "fx3_slave_fifo32.v"
    if not _newer(v, [Path(S.__file__)]):
        S.generate(str(v), variants=((12, 12, 5, 5),))
    return [v, HERE / "gpif_wrap.v"], "gpif_wrap", HERE / "gpif_harness.cpp", []


def build(target, force=False, threads=1):
    spec = TARGETS[target]
    d = BUILD / target; d.mkdir(parents=True, exist_ok=True)
    vs, top, cpp, defs = gen_gpif(d)
    obj = d / "obj"; exe = obj / "fuzz"
    if exe.exists() and not force and _newer(exe, [*vs, cpp]):
        return exe
    t = time.time()
    cmd = [verilator_bin(), "--cc", "--exe", "--build", "-j", "16", "--top-module", top, *VFLAGS,
           "-CFLAGS", "-O2 " + " ".join(defs), "--Mdir", str(obj), "-o", "fuzz",
           *map(str, vs), str(cpp)]
    r = subprocess.run(cmd, env=tool_env(), capture_output=True, text=True)
    if r.returncode:
        sys.stderr.write(r.stdout[-6000:] + r.stderr[-6000:]); raise RuntimeError("verilator build failed: " + target)
    print(f"[fuzz] built {target} in {time.time() - t:.0f} s", file=sys.stderr)
    return exe


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("targets", nargs="*", default=["gpif"])
    ap.add_argument("--force", action="store_true")
    a = ap.parse_args()
    for t in a.targets:
        print(build(t, a.force))
