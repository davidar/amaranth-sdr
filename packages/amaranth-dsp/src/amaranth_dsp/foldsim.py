"""Verification harness for folded receivers (amaranth_dsp.fold): N one-channel references and one folded block on
the same bank bus, event streams compared channel by channel.

The pattern:

    bus = BankBus(m)                    # i, q, stb, bin, sel: what a ChannelBank drives
    top = Module(); top.submodules += [fold, *refs]; wire fold and refs to bus (a reference listens to sel[b])
    rec = run_bank(top, bus, frames, [watch_fold, watch_ref_0, ...])
    offsets = compare_events(ref_events, fold_events)

`frames` is what the bank carries: frames[f][b] = complex sample of bin b in frame f (`channelbank_model` gives
exactly this from 60 MS/s input, or tests can build per-bin streams directly). `run_bank` plays them gapless, one
bin per clock, bin b of frame f in clock f*m + b, which is the bank's schedule. Watchers are async simulator
processes `async def w(ctx, clock)` that read the design and append events; `clock()` gives the bus clock count,
and `sample_index(clock, b)` turns a clock into "samples of bin b strobed so far", the per-channel time base that
both a one-channel receiver and the fold can be compared on.

`compare_events(ref, fold, offsets=None)` takes per-channel lists of (sample_index, kind, payload) and checks
that kinds and payloads agree one for one, and that the sample index of each kind differs by one constant per kind
(the two designs have different pipeline latencies, but the difference must never vary). It returns the offsets.
"""
from amaranth import *
from amaranth.sim import Simulator

__all__ = ["BankBus", "run_bank", "sample_index", "compare_events"]


class BankBus:
    """The bank's output as top-level signals: i, q (signed), stb, bin, sel (one-hot)."""

    def __init__(self, m, width=16):
        self.m = m
        self.i = Signal(signed(width), name="bus_i")
        self.q = Signal(signed(width), name="bus_q")
        self.stb = Signal(name="bus_stb")
        self.bin = Signal(range(m), name="bus_bin")
        self.sel = Signal(m, name="bus_sel")


def sample_index(clock, b, m):
    """Samples of bin b strobed in clocks 0 .. clock-1 (the bus plays bin b of frame f in clock f*m + b)."""
    return max(0, (clock - 1 - b) // m + 1) if clock > b else 0


def run_bank(top, bus, frames, watchers, tail_frames=40, before=None, clock_hz=120e6, vcd=None):
    """Play `frames` on `bus` (gapless, one bin per clock) and run the watchers in the background.

    before: optional async function `f(ctx)` run once before the first frame (configuration).
    Returns the number of clocks played."""
    sim = Simulator(top)
    sim.add_clock(1 / clock_hz)
    m = bus.m
    state = {"clock": 0}

    async def drive(ctx):
        if before is not None:
            await before(ctx)
        state["clock"] = 0
        for fr in frames:
            for b in range(m):
                v = fr[b]
                ctx.set(bus.i, int(v.real)); ctx.set(bus.q, int(v.imag))
                ctx.set(bus.stb, 1); ctx.set(bus.bin, b); ctx.set(bus.sel, 1 << b)
                await ctx.tick()
                state["clock"] += 1
        ctx.set(bus.stb, 0); ctx.set(bus.sel, 0)
        for _ in range(tail_frames * m):
            await ctx.tick()
            state["clock"] += 1

    clock = lambda: state["clock"]
    sim.add_testbench(drive)
    for w in watchers:
        async def proc(ctx, w=w):
            await w(ctx, clock)
        sim.add_testbench(proc, background=True)
    if vcd:
        with sim.write_vcd(vcd):
            sim.run()
    else:
        sim.run()
    return state["clock"]


def compare_events(ref, fold, offsets=None, exempt=None):
    """ref, fold: {channel: [(sample_index, kind, payload), ...]}. Kinds and payloads must match one for one;
    sample index differences must be one constant per kind (given in `offsets`, or learnt from the first event of
    each kind). Indices may be sample indices (`sample_index`) or clocks, as long as both sides use the same.
    exempt: optional callable exempt(kind, payload) -> extra offset allowed for that one event (an event that one
    design reports later on purpose). Returns the offsets dict."""
    offsets = dict(offsets or {})
    assert set(ref) == set(fold), (sorted(ref), sorted(fold))
    for ch in sorted(ref):
        r, f = ref[ch], fold[ch]
        assert len(r) == len(f), f"channel {ch}: {len(r)} reference events, {len(f)} fold events\n{r}\n{f}"
        for k, ((rn, rk, rp), (fn, fk, fp)) in enumerate(zip(r, f)):
            assert (rk, rp) == (fk, fp), f"channel {ch} event {k}: reference {rk} {rp}, fold {fk} {fp}"
            extra = exempt(rk, rp) if exempt is not None else 0
            d = fn - rn - extra
            if rk not in offsets:
                offsets[rk] = d
            assert d == offsets[rk], f"channel {ch} event {k} ({rk}): sample offset {d}, expected {offsets[rk]}"
    return offsets
