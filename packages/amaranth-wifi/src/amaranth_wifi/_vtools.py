"""Tool lookup and cache location for the Verilator harnesses (vcsi/, vaprx/).

- `verilator` and `yosys` come from PATH; without a `yosys` there, Amaranth's bundled one (`python -m
  amaranth_yosys`, slower) converts the netlists. AMARANTH_WIFI_TOOLS_BIN, when set, is put in front of PATH (for a
  local build of either tool); VERILATOR names the Verilator executable directly.
- Generated Verilog and Verilated executables are cached under $AMARANTH_WIFI_BUILD, default
  ~/.cache/amaranth-wifi, keyed by configuration and rebuilt when a source file is newer.
"""
import os
import shutil
from pathlib import Path

PKG = Path(__file__).resolve().parent

VFLAGS = ["-O3", "--x-assign", "fast", "--x-initial", "fast", "--noassert", "-Wno-fatal", "-Wno-lint", "-Wno-style",
          "-Wno-MULTIDRIVEN", "-Wno-UNOPTFLAT"]


def build_root():
    return Path(os.environ.get("AMARANTH_WIFI_BUILD") or Path.home() / ".cache" / "amaranth-wifi")


def tool_env():
    env = dict(os.environ)
    extra = env.get("AMARANTH_WIFI_TOOLS_BIN")
    if extra and os.path.isdir(extra) and extra not in env.get("PATH", "").split(os.pathsep):
        env["PATH"] = extra + os.pathsep + env.get("PATH", "")
    env.setdefault("AMARANTH_USE_YOSYS", "system")
    return env


def yosys_cmd():
    """Command prefix for Yosys: the one on PATH, else Amaranth's bundled build."""
    y = shutil.which("yosys", path=tool_env()["PATH"])
    if y:
        return [y]
    import importlib.util
    import sys
    if importlib.util.find_spec("amaranth_yosys") is not None:
        return [sys.executable, "-m", "amaranth_yosys"]
    raise FileNotFoundError("yosys: not on PATH and amaranth-yosys is not installed")


def verilator_bin():
    v = os.environ.get("VERILATOR")
    if v:
        return v
    return shutil.which("verilator", path=tool_env()["PATH"])


def have_verilator():
    v = verilator_bin()
    return bool(v and shutil.which(v))


def npy_data_offset(path):
    """Byte offset of the data in an .npy file (any header version)."""
    import numpy as np
    with open(path, "rb") as f:
        v = np.lib.format.read_magic(f)
        (np.lib.format.read_array_header_1_0 if v == (1, 0) else np.lib.format.read_array_header_2_0)(f)
        return f.tell()
