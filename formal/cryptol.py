# SPDX-License-Identifier: MIT
"""A Cryptol specification as the reference circuit of a SymbiYosys proof.

    step_circuit("packages/amaranth-ble/spec/Link.md", "tick", "ble_ref", invariant="valid", workdir=...)
        -> path of a Verilog file defining module `ble_ref`
    function_circuit(spec, "crcByte", "crc_ref", workdir=...)
        -> the same for a function of words, as a combinational module (see its docstring)

For step_circuit the specification must have a step function over records of bits and words,

    tick : State -> Input -> (State, Output)

and may have a predicate `invariant : State -> Bit`. SAW (`write_verilog`) turns the function into combinational
Verilog; this file adds only the registers around it. The resulting module calls the function once per clock:

    clk
    i_<field>     one input per field of Input
    s_<field>     the State registers (all zero at the start), before this clock's call
    o_<field>     registers: the Output of the previous clock's call
    ok            combinational: invariant(State) holds now (1 if no invariant was named)

The record types are read back from SAW, so the field names and widths are written once, in the specification.
Before it is returned, the circuit is proved equal to the specification for every state and input, through a
second, independent path (`check_circuit`), so a proof that uses it does not rest on SAW's Verilog export.
`replace=(old, new)` builds the circuit from a specification with that one piece of text changed (old must occur
exactly once): a mutant for a proof that must fail.

Needs `saw` on PATH (https://github.com/GaloisInc/saw-script; its release bundles Cryptol).
"""
import re
import shutil
import subprocess
from pathlib import Path

from . import sby


def have_saw():
    return shutil.which("saw", path=sby.tool_env()["PATH"]) is not None


def _saw(script, cwd):
    (cwd / "run.saw").write_text(script)
    r = subprocess.run(["saw", "run.saw"], cwd=cwd, env=sby.tool_env(), capture_output=True, text=True)
    out = "\n".join(l for l in (r.stdout + r.stderr).splitlines() if "no version information" not in l)
    if r.returncode:
        raise RuntimeError(f"saw failed in {cwd}:\n{out[-3000:]}")
    return out


class _List(int):
    """The port width of a field [count][bits]: count * bits, remembering the shape."""
    def __new__(cls, count, bits):
        self = super().__new__(cls, count * bits)
        self.shape = f"[{count}][{bits}]"
        return self


def _records(type_text):
    """The record types in a printed Cryptol type, each as [(field, width)], in order of appearance. width is
    None for a Bit, n for [n], and a _List for [m][n] (one port of m * n bits, first element at the top)."""
    out = []
    for body in re.findall(r"\{([^{}]*)\}", type_text):
        fields = []
        for item in body.split(","):
            m = re.fullmatch(r"\s*(\w+)\s*:\s*(Bit|\[(\d+)\](?:\[(\d+)\])?)\s*", item)
            if not m:
                raise ValueError(f"only records of Bit, [n] and [m][n] fields can become ports; got '{item.strip()}'")
            name, kind, n, inner = m.groups()
            fields.append((name, None if kind == "Bit" else _List(int(n), int(inner)) if inner else int(n)))
        out.append(fields)
    return out


def _unpack(fields, word):
    """Cryptol: the record with these fields, taken from the bit vector `word` (first field at the top)."""
    def field(n, w):
        if w is None:
            return f"{n} = {word}_{n} ! 0"
        return f"{n} = split {word}_{n} : {w.shape}" if isinstance(w, _List) else f"{n} = {word}_{n}"
    parts = " # ".join(f"({word}_{n} : [{w or 1}])" for n, w in fields)
    return "{ " + ", ".join(field(n, w) for n, w in fields) + " }", f"{parts} = {word}"


def _pack(fields, rec):
    def field(n, w):
        if w is None:
            return f"[{rec}.{n}]"
        return f"join {rec}.{n}" if isinstance(w, _List) else f"{rec}.{n}"
    return " # ".join(field(n, w) for n, w in fields)


def _width(fields):
    return sum(w or 1 for _, w in fields)


def _types(head, step, workdir):
    recs = _records(_saw(head + f"print (type {{{{ {step} }}}});\n", workdir))
    if len(recs) != 4 or recs[0] != recs[2]:
        raise ValueError(f"{step} must have the type State -> Input -> (State, Output), all records")
    return recs[0], recs[1], recs[3]


def step_circuit(spec, step, name, workdir, invariant=None, replace=None):
    spec, workdir = Path(spec), Path(workdir)
    head = _stage(spec, workdir, replace)

    state, inp, outp = _types(head, step, workdir)
    ns, ni, no = _width(state), _width(inp), _width(outp)

    us, us_eq = _unpack(state, "s")
    ui, ui_eq = _unpack(inp, "i")
    script = head + f"""write_verilog "step.v" {{{{ \\(s : [{ns}]) (i : [{ni}]) ->
  (({_pack(state, "s'")}) # ({_pack(outp, "o")})
    where (s', o) = {step} {us} {ui}
          {us_eq}
          {ui_eq}) }}}};
"""
    if invariant:
        script += f"""write_verilog "inv.v" {{{{ \\(s : [{ns}]) -> ([{invariant} {us}] where {us_eq}) }}}};\n"""
    _saw(script, workdir)

    def module(file, mod):
        text = (workdir / file).read_text()
        if not re.search(r"\bmodule f\(var0_s, (var1_i, )?out\);", text):
            raise RuntimeError(f"unexpected Verilog from SAW in {workdir / file}")
        return re.sub(r"\bmodule f\(", f"module {mod}(", text, count=1)

    def decl(prefix, fields, kind):
        return [f"{kind} {'' if not w else f'[{w - 1}:0] '}{prefix}{n}" for n, w in fields]

    regs = [f"s_{n}" for n, _ in state] + [f"o_{n}" for n, _ in outp]
    ports = ["input clk"] + decl("i_", inp, "input") + decl("s_", state, "output reg") + decl("o_", outp, "output reg") \
        + ["output ok"]
    v = [f"// {name}: {spec.name}, function {step}, called once per clock. Generated by formal/cryptol.py.",
         f"module {name} (\n  " + ",\n  ".join(ports) + "\n);",
         f"  wire [{ns + no - 1}:0] next;",
         f"  {name}_step step (.var0_s({{{', '.join(f's_{n}' for n, _ in state)}}}), "
         f".var1_i({{{', '.join(f'i_{n}' for n, _ in inp)}}}), .out(next));"]
    if invariant:
        v.append(f"  {name}_inv inv (.var0_s({{{', '.join(f's_{n}' for n, _ in state)}}}), .out(ok));")
    else:
        v.append("  assign ok = 1'b1;")
    v += [f"  initial begin {' '.join(f'{r} = 0;' for r in regs)} end",
          f"  always @(posedge clk) {{{', '.join(regs)}}} <= next;",
          "endmodule", "", module("step.v", f"{name}_step")]
    if invariant:
        v.append(module("inv.v", f"{name}_inv"))
    out = workdir / f"{name}.sv"
    out.write_text("\n".join(v) + "\n")
    check_circuit(spec.name, step, name, workdir, invariant)
    return out


def check_circuit(spec_name, step, name, workdir, invariant=None):
    """Prove that `name`.sv in workdir (as step_circuit wrote it, beside its copy of the specification) is the
    specification; RuntimeError if not. Read it back (Yosys, then SAW's Yosys import,
    which shares nothing with its Verilog export) and show, for every state and every input, that the registers'
    next values and `ok` are what the Cryptol functions give. So neither SAW's export nor the packing and the
    registers added here are trusted by a proof that uses the circuit; what is left is the registers' reset
    value (zero, as the wrapper's `initial` says)."""
    workdir = Path(workdir)
    head = f'enable_experimental;\nimport "{spec_name}";\n'
    state, inp, outp = _types(head, step, workdir)
    ys = (f"read_verilog -sv {name}.sv\nhierarchy -top {name}\nproc\nflatten\nopt_clean -purge\n"
          f"write_json {name}.json\n")
    (workdir / "back.ys").write_text(ys)
    subprocess.run(["yosys", "-q", "-s", "back.ys"], cwd=workdir, env=sby.tool_env(), check=True, capture_output=True)

    def rec(fields, where):
        def field(n, w):
            if w is None:
                return f"{n} = {where}{n} ! 0"
            return f"{n} = split {where}{n} : {w.shape}" if isinstance(w, _List) else f"{n} = {where}{n}"
        return "{ " + ", ".join(field(n, w) for n, w in fields) + " }"

    def same(fields, where, value):
        def packed(n, w):
            if w is None:
                return f"[{value}.{n}]"
            return f"join {value}.{n}" if isinstance(w, _List) else f"{value}.{n}"
        return [f"{where}{n} == {packed(n, w)}" for n, w in fields]

    claims = same(state, "(c x).__state__.s_", "s'") + same(outp, "(c x).__state__.o_", "o")
    if invariant:
        claims.append(f"(c x).ok == [{invariant} s]")
    script = head + f"""m <- yosys_import_sequential "{name}" "{name}.json";
c <- yosys_extract_sequential_raw m;
prove_print z3 {{{{ \\x -> (({' /\\ '.join(claims)})
  where s = {rec(state, "x.__state__.s_")}
        (s', o) = {step} s {rec(inp, "x.i_")}) }}}};
print "circuit is the specification";
"""
    try:
        proved = "circuit is the specification" in _saw(script, workdir)
    except RuntimeError:
        proved = False
    if not proved:
        raise RuntimeError(f"{name}: the generated circuit could not be proved equal to {step} (see {workdir})")


def _stage(spec, workdir, replace):
    """Copy the specification (and its directory's files, for imports) to workdir, with one text replaced."""
    spec, workdir = Path(spec), Path(workdir)
    workdir.mkdir(parents=True, exist_ok=True)
    for f in spec.parent.iterdir():
        if f.is_file():
            shutil.copy(f, workdir)
    if replace:
        text = (workdir / spec.name).read_text()
        if text.count(replace[0]) != 1:
            raise ValueError(f"'{replace[0]}' occurs {text.count(replace[0])} times in {spec.name}, not once")
        (workdir / spec.name).write_text(text.replace(*replace))
    return f'enable_experimental;\nimport "{spec.name}";\n'


def function_circuit(spec, expr, name, workdir, replace=None, body=None, prover="z3"):
    """A Cryptol function of words, `expr : [a] -> [b] -> ... -> [n]`, as a combinational Verilog module `name`
    with inputs a0, a1, ... and output `out`. `expr` is any Cryptol expression of such a type in the scope of the
    specification, e.g. "crcByte" or "\\(v : [21]) -> logEncode (zext v)". Returns the path of the Verilog file.

    As for step_circuit, the module is proved equal to the expression (read back through Yosys and SAW's Yosys
    import) before it is returned, and `replace` builds a mutant.

    With `body` (Verilog statements over a0, a1, ... that assign `out`) the module is that text and not SAW's
    export; it is proved equal to the expression in the same way. This is for a circuit a solver must match
    against gateware of a particular shape: SAW normalises arithmetic as it exports (w * (a + b) becomes
    w * a + w * b), and the proof of equality is what makes the shape free to choose. `prover` is the SAW prover
    for that proof (z3, or boolector where a sum of many bits makes z3 slow)."""
    workdir = Path(workdir)
    head = _stage(spec, workdir, replace)
    shape = re.sub(r"\s+", "", _saw(head + f"print (type {{{{ {expr} }}}});\n", workdir).split("\n", 1)[1])
    widths = re.fullmatch(r"((?:\[\d+\]->)+)\[(\d+)\]", shape)
    if not widths:
        raise ValueError(f"{expr} must have a type [a] -> ... -> [n] of words; it has {shape}")
    ins = [int(w) for w in re.findall(r"\[(\d+)\]->", widths.group(1))]
    args = [f"a{k}" for k in range(len(ins))]
    lam = "\\" + " ".join(f"({a} : [{w}])" for a, w in zip(args, ins)) + f" -> ({expr}) " + " ".join(args)
    header = f"module {name} (" + ", ".join([f"input [{w - 1}:0] {a}" for a, w in zip(args, ins)]
                                             + [f"output [{int(widths.group(2)) - 1}:0] out"]) + ");"
    if body is not None:
        v = [f"// {name}: {Path(spec).name}, {expr}, in a chosen shape. Generated by formal/cryptol.py.",
             header, body, "endmodule"]
    else:
        _saw(head + f'write_verilog "f.v" {{{{ {lam} }}}};\n', workdir)
        text = (workdir / "f.v").read_text()
        ports = [f"var{k}_{a}" for k, a in enumerate(args)]
        if not re.search(r"\bmodule f\(" + ", ".join(ports) + r", out\);", text):
            raise RuntimeError(f"unexpected Verilog from SAW in {workdir / 'f.v'}")
        v = [f"// {name}: {Path(spec).name}, {expr}. Generated by formal/cryptol.py.", header,
             f"  {name}_f f (" + ", ".join(f".{p}({a})" for p, a in zip(ports, args)) + ", .out(out));",
             "endmodule", "", re.sub(r"\bmodule f\(", f"module {name}_f(", text, count=1)]
    out = workdir / f"{name}.sv"
    out.write_text("\n".join(v) + "\n")

    ys = f"read_verilog -sv {name}.sv\nhierarchy -top {name}\nproc\nflatten\nopt_clean -purge\nwrite_json {name}.json\n"
    (workdir / "back.ys").write_text(ys)
    subprocess.run(["yosys", "-q", "-s", "back.ys"], cwd=workdir, env=sby.tool_env(), check=True, capture_output=True)
    script = head + f"""m <- yosys_import "{name}.json";
prove_print {prover} {{{{ \\x -> (m.{name} x).out == ({expr}) {' '.join('x.' + a for a in args)} }}}};
print "circuit is the specification";
"""
    try:
        proved = "circuit is the specification" in _saw(script, workdir)
    except RuntimeError:
        proved = False
    if not proved:
        raise RuntimeError(f"{name}: the generated circuit could not be proved equal to {expr} (see {workdir})")
    return out


def run(spec, commands):
    """Cryptol's output lines for some REPL commands on a specification (RuntimeError if one fails)."""
    spec = Path(spec)
    cmd = ["cryptol", "--color=none", "-e", "-c", f":l {spec.name}"] + [x for c in commands for x in ("-c", c)]
    r = subprocess.run(cmd, cwd=spec.parent, env=sby.tool_env(), capture_output=True, text=True)
    if r.returncode:
        raise RuntimeError(f"cryptol failed on {spec}:\n{r.stdout[-2000:]}{r.stderr[-1000:]}")
    return [l for l in r.stdout.splitlines() if l.strip() and "no version information" not in l
            and not l.startswith("Loading module")]


def evaluate(spec, expressions):
    """The values Cryptol prints for some expressions of a specification, as strings (one line each)."""
    lines = run(spec, expressions)
    if len(lines) != len(expressions):
        raise RuntimeError(f"expected one line per expression from cryptol, got:\n" + "\n".join(lines[-20:]))
    return lines
