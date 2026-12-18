"""Simulation drivers shared by the tests (Amaranth 0.5 Python simulator)."""
from amaranth.sim import Simulator

from amaranth_ieee802154.rx import ZigbeeRx
from amaranth_ieee802154.tx import ZigbeeTx


def run_rx(i, q, spacing=4, tail_cycles=200, vcd=None):
    """Feed int16 samples to ZigbeeRx with a strobe every `spacing` clocks; return the event list in
    model.rx_model's format."""
    dut = ZigbeeRx()
    ev = []

    async def tb(ctx):
        def poll():
            if ctx.get(dut.sof):
                ev.append(("sof", ctx.get(dut.length), ctx.get(dut.rssi)))
            if ctx.get(dut.stb):
                ev.append(("byte", ctx.get(dut.data)))
            if ctx.get(dut.eof):
                ev.append(("eof", ctx.get(dut.crc_ok), ctx.get(dut.ack_req), ctx.get(dut.seq)))

        for a, b in zip(i, q):
            ctx.set(dut.i_in, int(a))
            ctx.set(dut.q_in, int(b))
            ctx.set(dut.stb_in, 1)
            await ctx.tick()
            poll()
            ctx.set(dut.stb_in, 0)
            for _ in range(spacing - 1):
                await ctx.tick()
                poll()
        for _ in range(tail_cycles):
            await ctx.tick()
            poll()

    sim = Simulator(dut)
    sim.add_clock(1 / 120e6)
    sim.add_testbench(tb)
    if vcd:
        with sim.write_vcd(vcd):
            sim.run()
    else:
        sim.run()
    return ev


def run_tx(frame_bytes, gen_crc=0, max_cycles=400_000, gap_valid=0):
    """Push bytes (PHR + PSDU [+ FCS]) into ZigbeeTx; return (i list, q list, cycles busy).
    `gap_valid` holds `valid` low for that many clocks after each accepted byte (exercises ready)."""
    dut = ZigbeeTx()
    out_i, out_q = [], []
    stats = {}

    async def tb(ctx):
        k = 0
        hold = 0
        ctx.set(dut.gen_crc, gen_crc)
        cyc = 0
        started = False
        busy_cycles = 0
        while cyc < max_cycles:
            if k < len(frame_bytes) and hold == 0:
                ctx.set(dut.valid, 1)
                ctx.set(dut.data, frame_bytes[k])
                ctx.set(dut.last, int(k == len(frame_bytes) - 1))
            else:
                ctx.set(dut.valid, 0)
            accepted = ctx.get(dut.ready) and k < len(frame_bytes) and hold == 0
            await ctx.tick()
            cyc += 1
            if hold:
                hold -= 1
            if accepted:
                k += 1
                hold = gap_valid
            if ctx.get(dut.stb):
                out_i.append(ctx.get(dut.i))
                out_q.append(ctx.get(dut.q))
            b = ctx.get(dut.busy)
            busy_cycles += b
            if b:
                started = True
            elif started:
                break
        stats["busy_cycles"] = busy_cycles
        stats["consumed"] = k

    sim = Simulator(dut)
    sim.add_clock(1 / 120e6)
    sim.add_testbench(tb)
    sim.run()
    return out_i, out_q, stats
