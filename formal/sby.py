# SPDX-License-Identifier: MIT
"""Small SymbiYosys driver: Amaranth component -> RTLIL, plus a SystemVerilog property module, -> one .sby run.

    run(name, ils={"fft": rtlil_text}, props="fft_ctrl.sv", top="fft_ctrl", mode="prove", engine="abc pdr",
        depth=20, defines={"N": 12}, workdir=...)  ->  Result(status, seconds, log tail, workdir)

`ils` holds one or more RTLIL texts (each converted from Amaranth with the module name the property module
instantiates). The property file lives in formal/props/. Status is PASS / FAIL / UNKNOWN / ERROR / TIMEOUT
as sby reports it ("PASS" in mode prove = proved for every depth; in mode bmc = no counterexample up to depth).
"""
import os
import re
import shutil
import subprocess
import tempfile
import time
from dataclasses import dataclass
from pathlib import Path

HDL_BIN = os.environ.get("HDL_BIN", "")         # optional: a directory holding sby / yosys / solvers
HERE = Path(__file__).resolve().parent
PROPS = HERE / "props"


def tool_env():
    env = dict(os.environ)
    if HDL_BIN and os.path.isdir(HDL_BIN) and HDL_BIN not in env.get("PATH", ""):
        env["PATH"] = HDL_BIN + os.pathsep + env.get("PATH", "")
    env.setdefault("AMARANTH_USE_YOSYS", "system")
    return env


def sby_bin():
    p = os.path.join(HDL_BIN, "sby") if HDL_BIN else ""
    return p if p and os.path.exists(p) else shutil.which("sby")


def have_tools(solver="z3"):
    return sby_bin() is not None and (shutil.which(solver) is not None
                                      or bool(HDL_BIN) and os.path.exists(os.path.join(HDL_BIN, solver)))


@dataclass
class Result:
    name: str
    status: str
    seconds: float
    tail: str
    workdir: str

    @property
    def ok(self):
        return self.status == "PASS"


def amaranth_il(component, name):
    os.environ.setdefault("AMARANTH_USE_YOSYS", "system")
    from amaranth.back import rtlil
    return rtlil.convert(component, name=name)


def yosys_prep(il_text, top, script, workdir, proc="proc"):
    """Run a Yosys script on one RTLIL module (proc + flatten first) and return the result as RTLIL.
    Used to cut or expose internal signals (`expose -cut w:x`, `expose w:y`) before a proof. `proc="proc -norom"`
    keeps constant case tables as logic: as a ROM they would be memories, whose contents k-induction leaves free."""
    workdir = Path(workdir)
    workdir.mkdir(parents=True, exist_ok=True)
    (workdir / "in.il").write_text(il_text)
    ys = f"read_rtlil in.il\nhierarchy -top {top}\n{proc}\nflatten\n{script}\nopt_clean\nwrite_rtlil out.il\n"
    (workdir / "prep.ys").write_text(ys)
    subprocess.run(["yosys", "-q", "-s", "prep.ys"], cwd=workdir, env=tool_env(), check=True,
                   capture_output=True)
    return (workdir / "out.il").read_text()


def run(name, ils, props, top, mode="prove", engine="abc pdr", depth=20, defines=None, workdir=None,
        timeout=1800, extra_script="", multiclock=False, verilog=(), pre_script=""):
    workdir = Path(workdir or (Path(os.environ.get("FORMAL_WORK", os.path.join(tempfile.gettempdir(), "amaranth-sdr-formal"))) / name))
    if workdir.exists():
        shutil.rmtree(workdir)
    workdir.mkdir(parents=True)
    files = []
    reads = []
    for mod, text in ils.items():
        fn = f"{mod.replace('.', '_')}.il"
        (workdir / fn).write_text(text)
        files.append(str(workdir / fn))
        reads.append(f"read_rtlil {fn}")
    for v in verilog:
        files.append(str(v))
        reads.append(f"read_verilog -formal -sv {Path(v).name}")
    pf = PROPS / props
    files.append(str(pf))
    dflags = " ".join(f"-D{k}={v}" for k, v in (defines or {}).items())
    reads.append(f"read_verilog -formal -sv {dflags} {pf.name}")
    abc = engine.startswith("abc")
    script = "\n".join(reads + ([pre_script] if pre_script else []) + [
        f"prep -top {top}",
        "flatten",
        "opt_clean",
        "opt -fast",
    ] + (["memory_map", "opt -fast"] if abc else []) + ([extra_script] if extra_script else []))
    sby = (f"[options]\nmode {mode}\ndepth {depth}\naigsmt z3\n" + ("multiclock on\n" if multiclock else "") +
           f"\n[engines]\n{engine}\n\n[script]\n{script}\n\n[files]\n" + "\n".join(files) + "\n")
    (workdir / "p.sby").write_text(sby)
    t0 = time.time()
    try:
        r = subprocess.run([sby_bin(), "-f", "p.sby"], cwd=workdir, capture_output=True, text=True,
                           env=tool_env(), timeout=timeout)
        out = r.stdout + r.stderr
        m = re.search(r"DONE \((\w+)", out)
        status = m.group(1) if m else "ERROR"
    except subprocess.TimeoutExpired as e:
        out = (e.stdout or b"").decode(errors="replace") if isinstance(e.stdout, bytes) else (e.stdout or "")
        status = "TIMEOUT"
        subprocess.run(["pkill", "-f", str(workdir)], check=False)
    dt = time.time() - t0
    return Result(name, status, dt, out[-3000:], str(workdir))
