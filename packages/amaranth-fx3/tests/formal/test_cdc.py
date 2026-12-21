# SPDX-License-Identifier: MIT
"""Structural clock-domain-crossing lint of FlatSlaveFifo32, and the reset-domain check for the Unpacker (G2).

The design is flattened by Yosys (proc + flatten, no optimisation, memories kept) and written as JSON. Every flop and
memory port has a clock net. For each flop D / enable input and each memory port input, the combinational cone is
walked back to flop outputs, memory read data and top-level inputs. A path whose source flop has a different clock
from the sink is a crossing, and it is legal only when
  - the sink is the first stage of a synchroniser (FFSynchronizer / AsyncFFSynchronizer / ResetSynchronizer: a flop
    whose output net is named `...stage0`), or
  - the source is the read data of a memory (AsyncFIFO's RAM: written in one clock, read in the other through the
    Gray pointers, which are themselves synchronised), or
  - the sink is an asynchronous reset input.
Everything else is reported. Top-level inputs are not given a clock (the wrapper says which clock each belongs to).

G2 (found by fuzzing): an IN beat offered as the reset ends lost its first word, because the Unpacker ran in the
`fifo` domain and left reset two FIFO clocks before the CDC FIFO it writes. The Unpacker now runs in `fx`;
g2_check() asserts that structurally, and a source patch putting it back in `fifo` must be caught.

Needs yosys on PATH (skipped otherwise).
"""
import json
import os
import shutil
import subprocess
import tempfile
import types
from collections import defaultdict
from pathlib import Path

import pytest

pytestmark = pytest.mark.skipif(not shutil.which("yosys"), reason="yosys missing")


def _env():
    env = dict(os.environ)
    env.setdefault("AMARANTH_USE_YOSYS", "system")
    return env


def slavefifo_module(src_patch=()):
    """amaranth_fx3.slavefifo, or a copy of its source with the (old, new) replacements applied."""
    import amaranth_fx3.slavefifo as S
    if not src_patch:
        return S
    path = Path(S.__file__)
    src = path.read_text()
    for old, new in src_patch:
        assert src.count(old) == 1, f"mutant patch does not match exactly once: {old!r}"
        src = src.replace(old, new)
    mod = types.ModuleType("slavefifo_mutant")
    mod.__file__ = str(path)
    exec(compile(src, str(path), "exec"), mod.__dict__)
    return mod


FLOPS = {"$dff", "$adff", "$dffe", "$adffe", "$sdff", "$sdffe", "$sdffce", "$aldff", "$aldffe", "$dffsr", "$dffsre"}
MEMS = {"$mem_v2", "$mem"}


def netlist(il_text, top):
    with tempfile.TemporaryDirectory() as d:
        Path(d, "in.il").write_text(il_text)
        ys = f"read_rtlil in.il\nhierarchy -top {top}\nproc\nflatten\nmemory_collect\nopt_clean\nwrite_json out.json\n"
        Path(d, "s.ys").write_text(ys)
        subprocess.run(["yosys", "-q", "-s", "s.ys"], cwd=d, env=_env(), check=True, capture_output=True)
        return json.loads(Path(d, "out.json").read_text())["modules"][top]


class Cdc:
    def __init__(self, mod):
        self.mod = mod
        self.names = defaultdict(list)        # bit -> net names
        for n, v in mod["netnames"].items():
            for b in v["bits"]:
                self.names[b].append(n)
        self.driver = {}                       # bit -> (cell name, port)
        for cn, c in mod["cells"].items():
            for p, bits in c["connections"].items():
                if c["port_directions"].get(p) == "output":
                    for b in bits:
                        self.driver[b] = (cn, p)
        self.clock = {}                        # cell -> clock bit (flops); mem ports handled separately
        for cn, c in mod["cells"].items():
            if c["type"] in FLOPS:
                self.clock[cn] = c["connections"]["CLK"][0]

    def name(self, b):
        ns = self.names.get(b, [])
        ns = [n for n in ns if not n.startswith("$")] or ns or [str(b)]
        return min(ns, key=len)

    def cone(self, bits):
        """sources of the combinational cone of `bits`: (kind, cell, bit) with kind flop / mem / input."""
        seen, out, stack = set(), set(), [b for b in bits if isinstance(b, int)]
        while stack:
            b = stack.pop()
            if b in seen:
                continue
            seen.add(b)
            d = self.driver.get(b)
            if d is None:
                out.add(("input", None, b))
                continue
            cn, port = d
            c = self.mod["cells"][cn]
            if c["type"] in FLOPS:
                out.add(("flop", cn, b))
            elif c["type"] in MEMS:
                out.add(("mem", cn, b))
            else:
                for p, bs in c["connections"].items():
                    if c["port_directions"].get(p) == "input":
                        stack += [x for x in bs if isinstance(x, int)]
        return out

    def sinks(self):
        """(sink description, clock bit, input bits, is_sync_stage, is_async_reset)"""
        for cn, c in self.mod["cells"].items():
            con = c["connections"]
            if c["type"] in FLOPS:
                q = self.name(con["Q"][0])
                stage0 = q.split(".")[-1].startswith("stage0")
                for p in ("D", "EN", "SRST", "CE"):
                    if p in con:
                        yield (f"{q} ({p})", con["CLK"][0], con[p], stage0, False)
                for p in ("ARST", "SET", "CLR", "AD", "ALOAD"):
                    if p in con:
                        yield (f"{q} ({p})", con["CLK"][0], con[p], stage0, True)
            elif c["type"] in MEMS:
                prm = c["parameters"]
                for side, n in (("RD", int(prm.get("RD_PORTS", "1"), 2) if isinstance(prm.get("RD_PORTS"), str) else prm.get("RD_PORTS", 1)),
                                ("WR", int(prm.get("WR_PORTS", "1"), 2) if isinstance(prm.get("WR_PORTS"), str) else prm.get("WR_PORTS", 1))):
                    clk = con.get(f"{side}_CLK", [])
                    if not clk:
                        continue
                    pins = [p for p in con if p.startswith(side + "_") and p not in (f"{side}_CLK", "RD_DATA")]
                    pins = [p for p in pins if c["port_directions"].get(p) == "input"]
                    en = prm.get(f"{side}_CLK_ENABLE")
                    en = (en if isinstance(en, str) else format(int(en or 0), "0%db" % len(clk)))[::-1] \
                        if side == "RD" else "1" * len(clk)
                    for i in range(len(clk)):
                        if en[i:i + 1] == "0":
                            # an asynchronous read port (distributed RAM read combinationally, e.g. a table of drop
                            # counts): no clock of its own; its address cone reaches whatever samples RD_DATA, and
                            # RD_DATA is a memory source checked against the write clock below
                            continue
                        bits = []
                        for p in pins:
                            w = len(con[p]) // len(clk)
                            bits += con[p][i * w:(i + 1) * w]
                        yield (f"{cn} {side}{i}", clk[i], bits, False, False)

    def reset_selects(self, bits):
        """select nets of the multiplexer chain driving `bits` (data inputs followed through $mux / $pmux only)"""
        sel, seen, stack = set(), set(), [b for b in bits if isinstance(b, int)]
        while stack:
            b = stack.pop()
            if b in seen or b not in self.driver:
                continue
            seen.add(b)
            cn, _ = self.driver[b]
            c = self.mod["cells"][cn]
            if c["type"] in ("$mux", "$pmux"):
                sel |= {x for x in c["connections"]["S"] if isinstance(x, int)}
                stack += [x for p in ("A", "B") for x in c["connections"][p] if isinstance(x, int)]
        return sel

    def memclk(self, cn):
        """write clocks of a memory (its read data is 'clocked' by those for the crossing rule)"""
        return set(self.mod["cells"][cn]["connections"].get("WR_CLK", []))

    def lint(self):
        bad, legal = [], defaultdict(int)
        for desc, clk, bits, stage0, arst in self.sinks():
            for kind, cn, b in self.cone(bits):
                if kind == "input":
                    continue
                if kind == "flop":
                    if self.clock[cn] == clk:
                        continue
                    if stage0:
                        legal["synchroniser"] += 1
                    elif arst:
                        legal["async reset"] += 1
                    else:
                        bad.append((desc, self.name(b), self.name(clk), self.name(self.clock[cn])))
                elif kind == "mem":
                    if clk in self.memclk(cn) and len(self.memclk(cn)) == 1:
                        continue
                    legal["memory"] += 1
        return bad, dict(legal)


def lint_component(component, name, ports=None):
    os.environ.setdefault("AMARANTH_USE_YOSYS", "system")
    from amaranth.back import rtlil
    il = rtlil.convert(component, name=name, ports=ports) if ports is not None else rtlil.convert(component, name=name)
    return Cdc(netlist(il, name)).lint()


def lint_gpif(src_patch=()):
    g = slavefifo_module(src_patch).FlatSlaveFifo32()
    return lint_component(g, "gpifcdc", g.ports())


def g2_check(src_patch=()):
    """G2: every flop of the Unpacker that feeds the fx -> gpif AsyncFIFO (both IN paths: rx, resp) is reset by the
    fx reset (fifo_rst | synchronised gpif_rst), the same reset as the FIFO's write side, so a bus reset stops the
    Unpacker exactly when it stops the FIFO. Structural: the flop's next-state logic has a multiplexer selected by the
    fx reset net in its chain from D (Amaranth's synchronous reset). Returns the offenders."""
    from amaranth.back import rtlil
    os.environ.setdefault("AMARANTH_USE_YOSYS", "system")
    g = slavefifo_module(src_patch).FlatSlaveFifo32()
    c = Cdc(netlist(rtlil.convert(g, name="gpifcdc", ports=g.ports()), "gpifcdc"))
    fx_rst = set(c.mod["netnames"]["fx_rst"]["bits"])
    bad = []
    for path in ("rx_path", "resp_path"):
        flops = [cn for cn in c.clock if c.name(c.mod["cells"][cn]["connections"]["Q"][0]).startswith(f"{path}.unpack.")]
        assert flops, path
        for cn in sorted(flops):
            con = c.mod["cells"][cn]["connections"]
            if not (c.reset_selects(con["D"]) & fx_rst):
                bad.append((path, c.name(con["Q"][0])))
    return bad


G2_MUTANT = (('up = DomainRenamer("fx")(Unpacker(self.length_field))',
              'up = DomainRenamer("fifo")(Unpacker(self.length_field))'),)


def test_cdc_lint():
    bad, legal = lint_gpif()
    assert not bad, bad[:5]
    assert legal.get("synchroniser") and legal.get("memory"), legal


def test_g2_unpacker_in_fx():
    assert g2_check() == []


def test_g2_mutant_caught():
    assert g2_check(G2_MUTANT), "G2 mutant (Unpacker in fifo) not caught"
