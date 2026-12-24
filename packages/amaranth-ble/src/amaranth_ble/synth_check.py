"""Rough resource count: Amaranth -> Verilog -> yosys synth_intel_alm (Cyclone V).

Usage: python -m amaranth_ble.synth_check OUTDIR   (needs yosys on PATH, or set YOSYS)
"""
import os
import subprocess
import sys

from amaranth.back import verilog

from amaranth_ble.rx import BleRx
from amaranth_ble.fold import BleRxBank
from amaranth_ble.tx import BleTx

YOSYS = os.environ.get("YOSYS", "yosys")


def main(out):
    os.makedirs(out, exist_ok=True)
    for name, dut in (("ble_rx", BleRx()), ("ble_tx", BleTx()), ("ble_rx_bank", BleRxBank())):
        v = os.path.join(out, name + ".v")
        with open(v, "w") as f:
            f.write(verilog.convert(dut, name=name))
        log = os.path.join(out, name + ".yosys.log")
        cmd = [YOSYS, "-q", "-l", log, "-p", f"read_verilog {v}; synth_intel_alm -family cyclonev -top {name}; stat"]
        subprocess.run(cmd, check=True)
        print(f"== {name}: {log}")


if __name__ == "__main__":
    main(sys.argv[1])
