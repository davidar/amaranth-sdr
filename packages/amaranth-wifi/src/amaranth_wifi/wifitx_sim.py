"""Simulation driver for WifiTx (Amaranth pysim): arm one frame, feed its bytes, collect the 20 MS/s stream and
the 60 MS/s output from the start strobe on. Used by test_wifitx.py and for the latency measurement."""
from amaranth.sim import Simulator

from .wifitx import WifiTx, RATES, SCALE_DEFAULT, OUT_LAT


def run_frame(stream=b"", rate=6, length=None, period=1, add_fcs=False, tsf_mode=False, ack=False, ra=b"\0" * 6,
              dur=0, seed=0x5D, at=None, scale=SCALE_DEFAULT, nco_inc=None, tsf=0, tsf_adj=0, byte_gap=0,
              max_clocks=400000, cancel_at=None, rearm_at=None, vcd=None):
    """Returns dict: s20 (list of complex, live samples), out (list of complex from the start strobe's output
    onward), active (list of tx_active per output), start_clk, arm_clk, first_active_clk, status, seed, stats."""
    dut = WifiTx(period=period)
    res = {"s20": [], "out": [], "active": [], "status": None, "start_clk": None, "first_active": None,
           "clk_of_out": [], "underruns": 0, "misalign": 0, "byte_ready_clks": [], "statuses": []}
    ri = RATES.index(rate)
    if length is None:
        length = 14 if ack else len(stream) + (4 if add_fcs else 0)

    async def bench(ctx):
        ctx.set(dut.scale, scale)
        ctx.set(dut.seed_force, seed)
        ctx.set(dut.tsf, tsf)
        ctx.set(dut.tsf_adj, tsf_adj)
        if nco_inc is not None:
            ctx.set(dut.nco_en, 1)
            ctx.set(dut.nco_inc, nco_inc & 0xFFFFFFFF)
        now = 0
        clk = 0
        sub = 0
        bi = 0
        gap = 0
        started = False
        await ctx.tick()
        clk += 1
        # arm
        ctx.set(dut.rate, ri); ctx.set(dut.length, length); ctx.set(dut.add_fcs, add_fcs)
        ctx.set(dut.tsf_mode, tsf_mode); ctx.set(dut.ack, ack)
        ctx.set(dut.ack_ra, int.from_bytes(bytes(ra), "little")); ctx.set(dut.ack_dur, dur)
        if at is not None:
            ctx.set(dut.at_en, 1); ctx.set(dut.start_at, at & 0xFFFFFF)
        ctx.set(dut.arm, 1)
        res["arm_clk"] = clk
        while clk < max_clocks:
            stb = (sub == 0)
            ctx.set(dut.stb, stb)
            ctx.set(dut.now, now & 0xFFFFFF)
            ctx.set(dut.cancel, 1 if (cancel_at is not None and clk == cancel_at) else 0)
            if rearm_at is not None and clk == rearm_at:
                ctx.set(dut.arm, 1)
            # byte stream
            if bi < len(stream) and gap == 0:
                ctx.set(dut.byte_valid, 1); ctx.set(dut.byte_data, stream[bi])
            else:
                ctx.set(dut.byte_valid, 0)
            await ctx.delay(1e-12)  # settle combinational
            if ctx.get(dut.byte_ready) and ctx.get(dut.byte_valid):
                res["byte_ready_clks"].append(clk)
                bi += 1
                gap = byte_gap
            elif gap:
                gap -= 1
            if ctx.get(dut.started):
                res["start_clk"] = clk
                started = True
            if ctx.get(dut.s20_stb) and ctx.get(dut.s20_live):
                res["s20"].append(complex(ctx.get(dut.s20_i), ctx.get(dut.s20_q)))
            if started and ctx.get(dut.o_stb) and clk >= res["start_clk"] + OUT_LAT:
                res["out"].append(complex(ctx.get(dut.o_i), ctx.get(dut.o_q)))
                res["active"].append(ctx.get(dut.tx_active))
                res["clk_of_out"].append(clk)
                if ctx.get(dut.tx_active) and res["first_active"] is None:
                    res["first_active"] = clk
            if ctx.get(dut.status_stb):
                res["statuses"].append(ctx.get(dut.status))
            if ctx.get(dut.status_stb) and ctx.get(dut.status) != 4:      # 4 = REFUSED is not the frame's end
                res["status"] = ctx.get(dut.status)
                res["seed"] = ctx.get(dut.seed_used)
                res["underruns"] = ctx.get(dut.underruns)
                res["misalign"] = ctx.get(dut.cap_misalign)
                res["end_clk"] = clk
                break
            await ctx.tick()
            ctx.set(dut.arm, 0)
            clk += 1
            if stb:
                now += 1
            sub = (sub + 1) % period

    sim = Simulator(dut)
    sim.add_clock(1e-8)
    sim.add_testbench(bench)
    if vcd:
        with sim.write_vcd(vcd):
            sim.run()
    else:
        sim.run()
    res["K"] = dut.K
    res["lat_first"] = dut.lat_first
    res["lat_x0"] = dut.lat_x0
    return res
