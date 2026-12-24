# SPDX-License-Identifier: MIT
"""Bounded model check of BusMaster against the formal FX3 model in gpif_bus.sv (SymbiYosys, `abc bmc3`).

The bus master is built with a 16-word FX3 buffer and an 8-word USB packet rule (buffer_words=16,
usb_packet_words=8) so that buffer ends, packets straddling buffers and pad words are reachable within a few dozen
clocks; the property module is told the same sizes. Claims (gpif_bus.sv header): the FX3 contract holds, and every
word crosses exactly once, in order, with the right buffer/packet boundaries. Two negative controls make sure the
check can fail: an FX3 read watermark of 4 (one word less than the firmware's 5) and a flag latency of 3.

Needs sby, yosys (with yosys-abc) on PATH; skipped otherwise. z3, when present, writes counterexample traces. Run: python -m pytest -m formal tests/formal
"""
import os, re, shutil, subprocess, tempfile
from pathlib import Path

import pytest

HERE = Path(__file__).parent
SCALED = {"BUFW": 16, "USBW": 8, "LOCALW": 24}

pytestmark = [pytest.mark.formal,
              pytest.mark.skipif(not (shutil.which("sby") and shutil.which("yosys")), reason="sby/yosys missing")]


def bm_rtlil():
    from amaranth import ClockDomain, Module, Signal
    from amaranth.back import rtlil
    from amaranth_fx3.slavefifo import BusMaster
    bm = BusMaster(buffer_words=16, usb_packet_words=8)
    top = Module()
    top.submodules.bm = bm
    top.domains.sync = cd = ClockDomain("sync")
    clk, rst = Signal(name="clk"), Signal(name="rst")
    top.d.comb += [cd.clk.eq(clk), cd.rst.eq(rst)]
    ports = [clk, rst, bm.enb, bm.ctl, bm.d_i, bm.d_o, bm.d_oe, bm.sloe, bm.slrd, bm.slwr, bm.pktend, bm.fifoadr]
    for j in range(2):
        ports += [bm.rd[j][k] for k in ("push_data", "push_last", "push_en", "local_empty", "guard_ok")]
        ports += [bm.wr[j][k] for k in ("avail", "data", "last", "r_en")]
    return rtlil.convert(top, name="bm", ports=ports)


def run_bmc(depth, defines, timeout=3600):
    work = Path(tempfile.mkdtemp(prefix="fx3-formal-"))
    (work / "bm.il").write_text(bm_rtlil())
    shutil.copy(HERE / "gpif_bus.sv", work)
    d = " ".join(f"-D{k}={v}" for k, v in defines.items())
    script = "\n".join(["read_rtlil bm.il", f"read_verilog -formal -sv {d} gpif_bus.sv", "prep -top gpif_bus",
                        "flatten", "opt_clean", "opt -fast", "memory_map", "opt -fast"])
    aigsmt = "z3" if shutil.which("z3") else "none"      # z3 only turns a counterexample into a trace
    (work / "p.sby").write_text(f"[options]\nmode bmc\ndepth {depth}\naigsmt {aigsmt}\n\n[engines]\nabc bmc3\n\n[script]\n{script}\n\n"
                                f"[files]\n{work / 'bm.il'}\n{work / 'gpif_bus.sv'}\n")
    r = subprocess.run(["sby", "-f", "p.sby"], cwd=work, capture_output=True, text=True, timeout=timeout)
    m = re.search(r"DONE \((\w+)", r.stdout + r.stderr)
    status = m.group(1) if m else "ERROR"
    if status not in ("PASS", "FAIL"):
        print((r.stdout + r.stderr)[-3000:])
    else:
        shutil.rmtree(work, ignore_errors=True)
    return status


def test_bus_contract_bounded_40():
    assert run_bmc(40, SCALED) == "PASS"


@pytest.mark.slow
def test_bus_contract_bounded_60():
    assert run_bmc(60, SCALED) == "PASS"


def test_negative_read_watermark_4():
    assert run_bmc(40, dict(SCALED, WM_RD=4)) == "FAIL"


def test_negative_flag_latency_3():
    assert run_bmc(40, dict(SCALED, LAT=3)) == "FAIL"


def pin_regs_rtlil(broken=False):
    """BusMaster(pin_regs=True) with free inputs and assertions that every pin register equals its output register
    (pin_t = ~sloe on every bit). `broken` drops one copy's update (a negative control: the proof must fail)."""
    from amaranth import ClockDomain, Module, Signal, Cat
    from amaranth.hdl import Assert
    from amaranth.back import rtlil
    from amaranth_fx3.slavefifo import BusMaster
    bm = BusMaster(buffer_words=16, usb_packet_words=8, pin_regs=True)
    top = Module()
    top.submodules.bm = bm
    top.domains.sync = cd = ClockDomain("sync")
    clk, rst = Signal(name="clk"), Signal(name="rst")
    top.d.comb += [cd.clk.eq(clk), cd.rst.eq(rst)]
    pairs = [(bm.pin_sloe, bm.sloe), (bm.pin_slrd, bm.slrd), (bm.pin_slwr, bm.slwr), (bm.pin_pktend, bm.pktend),
             (bm.pin_fifoadr, bm.fifoadr), (bm.pin_d_o, bm.d_o), (bm.pin_t, Cat(~bm.sloe for _ in range(32)))]
    for a, b in pairs:
        top.d.comb += Assert(a == b)
    if broken:
        top.d.comb += Assert(bm.pin_d_o == 0)       # false whenever a word is written: the check must find it
    ports = [clk, rst, bm.enb, bm.ctl, bm.d_i]
    for j in range(2):
        ports += [bm.rd[j][k] for k in ("local_empty", "guard_ok")]
        ports += [bm.wr[j][k] for k in ("avail", "data", "last")]
    return rtlil.convert(top, name="pins", ports=ports)


def run_pin_proof(broken=False, timeout=1800):
    work = Path(tempfile.mkdtemp(prefix="fx3-pins-"))
    (work / "pins.il").write_text(pin_regs_rtlil(broken))
    script = "\n".join(["read_rtlil pins.il", "prep -top pins", "flatten", "opt -fast", "async2sync", "dffunmap"])
    aigsmt = "z3" if shutil.which("z3") else "none"
    (work / "p.sby").write_text(f"[options]\nmode prove\naigsmt {aigsmt}\n\n[engines]\nabc pdr\n\n[script]\n{script}\n\n"
                                f"[files]\n{work / 'pins.il'}\n")
    r = subprocess.run(["sby", "-f", "p.sby"], cwd=work, capture_output=True, text=True, timeout=timeout)
    m = re.search(r"DONE \((\w+)", r.stdout + r.stderr)
    status = m.group(1) if m else "ERROR"
    if status not in ("PASS", "FAIL"):
        print((r.stdout + r.stderr)[-3000:])
    else:
        shutil.rmtree(work, ignore_errors=True)
    return status


def test_pin_regs_equal_their_outputs():
    """pin_regs: the pad copies equal the output registers on every clock, from reset, for all inputs (unbounded)."""
    assert run_pin_proof() == "PASS"


def test_pin_regs_negative_control():
    assert run_pin_proof(broken=True) == "FAIL"
