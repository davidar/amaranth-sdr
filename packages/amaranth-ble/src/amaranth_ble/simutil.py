"""Simulation helpers for the BLE blocks (Amaranth 0.5 Python simulator)."""
import numpy as np
from amaranth.sim import Simulator

from .rx import BleRx
from .tx import BleTx


def run_rx(i, q, aa=0x8E89BED6, channel_index=37, crc_init=0x555555, spacing=30, dut=None, vcd=None, abort=()):
    """Feed int16 I/Q at one sample per `spacing` clocks; return packets like model.rx_model.

    abort: input sample indices during which the `abort` input is held high (for that sample's whole period).

    Each packet: sof (input sample index current at the sof pulse), data, crc_ok, rssi, complete.
    """
    dut = dut or BleRx()
    sim = Simulator(dut)
    sim.add_clock(8e-9)
    i = [int(v) for v in i]
    q = [int(v) for v in q]
    state = {"n": -1}
    pkts = []

    async def drive(ctx):
        ctx.set(dut.access_address, aa)
        ctx.set(dut.channel_index, channel_index)
        ctx.set(dut.crc_init, crc_init)
        for n in range(len(i)):
            ctx.set(dut.i_in, i[n]); ctx.set(dut.q_in, q[n]); ctx.set(dut.stb_in, 1)
            ctx.set(dut.abort, n in abort)
            state["n"] = n
            await ctx.tick()
            ctx.set(dut.stb_in, 0)
            await ctx.tick().repeat(spacing - 1)
        await ctx.tick().repeat(2 * spacing)

    async def watch(ctx):
        cur = None
        async for _clk, _rst, stb, data, sof, eof, ok, rssi in ctx.tick().sample(
                dut.stb, dut.data, dut.sof, dut.eof, dut.crc_ok, dut.rssi):
            if sof:
                cur = {"sof": state["n"], "data": bytearray(), "crc_ok": False, "complete": False, "rssi": None}
                pkts.append(cur)
            if stb and cur is not None:
                cur["data"].append(data)
            if sof:
                cur["rssi"] = rssi          # registered in the same clock as sof
            if eof and cur is not None:
                cur["crc_ok"] = bool(ok)
                cur["complete"] = True

    sim.add_testbench(drive)
    sim.add_testbench(watch, background=True)
    if vcd:
        with sim.write_vcd(vcd):
            sim.run()
    else:
        sim.run()
    for p in pkts:
        p["data"] = bytes(p["data"])
    return pkts


def run_tx(pdu, aa=0x8E89BED6, channel_index=37, crc_init=0x555555, gap=0, dut=None, max_clocks=None):
    """Push one PDU through BleTx; return (i, q, clocks between consecutive output strobes)."""
    dut = dut or BleTx()
    sim = Simulator(dut)
    sim.add_clock(8e-9)
    out_i, out_q, strobe_t = [], [], []
    nbits = 8 * (1 + 4 + len(pdu) + 3)
    limit = max_clocks or (nbits + 6) * 120 + 200
    done = {"v": False}

    async def feed(ctx):
        ctx.set(dut.access_address, aa)
        ctx.set(dut.channel_index, channel_index)
        ctx.set(dut.crc_init, crc_init)
        for n, b in enumerate(pdu):
            ctx.set(dut.data, b); ctx.set(dut.valid, 1); ctx.set(dut.last, int(n == len(pdu) - 1))
            await ctx.tick().until(dut.ready)
            ctx.set(dut.valid, 0)
            if gap:
                await ctx.tick().repeat(gap)
        ctx.set(dut.valid, 0)

    async def watch(ctx):
        t = 0
        seen_busy = False
        async for _clk, _rst, stb, i, q, busy in ctx.tick().sample(dut.stb, dut.i, dut.q, dut.busy):
            t += 1
            if stb:
                out_i.append(i); out_q.append(q); strobe_t.append(t)
            seen_busy |= bool(busy)
            if (seen_busy and not busy) or t > limit:
                done["v"] = True
                return

    sim.add_testbench(feed, background=True)
    sim.add_testbench(watch)
    sim.run()
    return np.array(out_i), np.array(out_q), np.diff(strobe_t)


def run_tx_frames(dut, frames, max_clocks=2_000_000):
    """Clock-by-clock trace of BleTx over a sequence of frames, each fed as soon as the last one's bytes are taken.

    frames: dicts with `payload` (bytes) and optionally aa, ch, ci (default the advertising values), gap (idle clocks
    after each byte), and any other input port of `dut` by name (a wrapper's extra settings). Returns a dict of int
    arrays, one entry per clock from the first: ready, busy, stb, i, q. Ends 400 clocks after `busy` falls with every
    byte fed.
    """
    sim = Simulator(dut)
    sim.add_clock(8e-9)
    rec = []
    state = {"fed": False}

    async def feed(ctx):
        for f in frames:
            ctx.set(dut.access_address, f.get("aa", 0x8E89BED6)); ctx.set(dut.channel_index, f.get("ch", 37))
            ctx.set(dut.crc_init, f.get("ci", 0x555555))
            for k, v in f.items():
                if k not in ("payload", "gap", "aa", "ch", "ci"):
                    ctx.set(getattr(dut, k), v)
            p = f["payload"]
            for n, b in enumerate(p):
                ctx.set(dut.data, b); ctx.set(dut.valid, 1); ctx.set(dut.last, int(n == len(p) - 1))
                await ctx.tick().until(dut.ready)
                ctx.set(dut.valid, 0)
                if f.get("gap"):
                    await ctx.tick().repeat(f["gap"])
        state["fed"] = True

    async def watch(ctx):
        t = 0
        idle = 0
        async for _c, _r, rdy, busy, stb, i, q in ctx.tick().sample(dut.ready, dut.busy, dut.stb, dut.i, dut.q):
            rec.append((rdy, busy, stb, i, q))
            t += 1
            idle = idle + 1 if (state["fed"] and not busy) else 0
            if idle > 400 or t > max_clocks:
                return

    sim.add_testbench(feed, background=True)
    sim.add_testbench(watch)
    sim.run()
    a = np.array(rec, dtype=np.int64).reshape(-1, 5)
    return {k: a[:, n] for n, k in enumerate(("ready", "busy", "stb", "i", "q"))}
