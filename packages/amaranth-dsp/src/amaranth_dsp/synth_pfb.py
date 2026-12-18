"""Rough resource count for the channeliser front end: Amaranth -> RTLIL -> yosys synth_xilinx (xc7).

Usage: python -m amaranth_dsp.synth_pfb OUTDIR    (yosys on PATH; AMARANTH_USE_YOSYS=system for a native one)
Writes OUTDIR/<name>.il and OUTDIR/<name>.xc7.log; the stat at the end of each log is the estimate.
Takes a few minutes per bank (the multipliers go through abc before DSP mapping is decided).
"""
import os
import subprocess
import sys

from amaranth.back import rtlil

from amaranth_dsp.pfb import Pfb, design_prototype
from amaranth_dsp.premix import Premix

YOSYS = os.environ.get("YOSYS", "yosys")


def main(out):
    os.makedirs(out, exist_ok=True)
    duts = (("premix", Premix()), ("pfb12", Pfb(*design_prototype("zigbee"))), ("pfb30", Pfb(*design_prototype("ble"))))
    procs = []
    for name, dut in duts:
        il = os.path.join(out, name + ".il")
        with open(il, "w") as f:
            f.write(rtlil.convert(dut, name=name))
        log = os.path.join(out, name + ".xc7.log")
        procs.append((name, log, subprocess.Popen(
            [YOSYS, "-q", "-l", log, "-p", f"read_rtlil {il}; synth_xilinx -family xc7 -top {name}; stat"],
            stdout=subprocess.DEVNULL)))
    for name, log, p in procs:
        if p.wait():
            raise SystemExit(f"yosys failed on {name}, see {log}")
        print(f"== {name}: {log}")


if __name__ == "__main__":
    main(sys.argv[1])
