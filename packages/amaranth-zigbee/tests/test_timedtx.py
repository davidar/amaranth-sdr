"""TimedTx and EnergyDetect in Amaranth simulation: the request on the exact sample, every result, CCA by energy and
by carrier, the ACK wait, the buffer, and the energy peaks."""
from amaranth.sim import Simulator

from amaranth_zigbee.timedtx import TimedTx, EnergyDetect, TT_NAMES, BUF_LEN

SYM = 16                          # samples per symbol: short, so a CCA is 128 clocks


def mpdu(seq=0x42, ar=1, n=6):
    """FC (data, AR), seq, then filler: the MPDU without its FCS."""
    return bytes([0x41 | ar << 5, 0x88, seq]) + bytes(range(n))


class Bench:
    def __init__(self):
        self.dut = TimedTx(sym=SYM, meta_bits=12)
        self.events = []
        self.req_at = []

    def run(self, body):
        d = self.dut
        sim = Simulator(d)
        sim.add_clock(1e-8)

        async def clock(ctx):                        # one sample a clock, starting near the 24-bit wrap
            ctx.set(d.now, 0x00FFFF00); ctx.set(d.tick, 1)
            async for _ in ctx.tick():
                ctx.set(d.now, (ctx.get(d.now) + 1) & 0xFFFFFFFF)

        async def watch(ctx):
            async for _, _, stb, st, t, seq, fp, req, now in ctx.tick().sample(
                    d.ev_stb, d.ev_status, d.ev_t, d.ev_seq, d.ev_fp, d.req, d.now):
                if stb: self.events.append((TT_NAMES[st], t, seq, fp))
                if req: self.req_at.append(now)
        sim.add_testbench(clock, background=True)
        sim.add_testbench(watch, background=True)
        sim.add_testbench(body)
        sim.run()

    async def pulse(self, ctx, sig):
        ctx.set(sig, 1); await ctx.tick(); ctx.set(sig, 0)

    async def load(self, ctx, frame):
        d = self.dut
        await self.pulse(ctx, d.clear)
        for b in bytes([len(frame) + 2]) + frame:
            ctx.set(d.push_data, b); ctx.set(d.push_stb, 1); await ctx.tick()
        ctx.set(d.push_stb, 0)

    async def arm(self, ctx, ahead, cca=0, wait_ack=0, meta=0):
        """Arm `ahead` samples from now; returns the 32-bit stamp."""
        d = self.dut
        t = ctx.get(d.now) + ahead
        ctx.set(d.arm_t, t & 0xFFFFFF); ctx.set(d.cca, cca); ctx.set(d.wait_ack, wait_ack); ctx.set(d.meta, meta)
        await self.pulse(ctx, d.arm_stb)
        return t & 0xFFFFFFFF

    async def until_req(self, ctx, grant=1, limit=2000):
        d = self.dut
        n0 = len(self.events)
        for _ in range(limit):
            if ctx.get(d.req):
                ctx.set(d.grant, grant); ctx.set(d.deny, 1 - grant); await ctx.tick()
                ctx.set(d.grant, 0); ctx.set(d.deny, 0)
                return True
            if len(self.events) > n0:                 # ended without a request
                return False
            await ctx.tick()
        raise AssertionError("no request")


def test_request_on_the_exact_sample_and_the_frame_is_read_back():
    b = Bench()
    f = mpdu(ar=0)
    seen = {}

    async def body(ctx):
        d = b.dut
        await b.load(ctx, f)
        seen["t"] = await b.arm(ctx, 300, meta=0xABC)        # crosses the 24-bit wrap
        await b.until_req(ctx)
        seen["count"], seen["meta"] = ctx.get(d.count), ctx.get(d.f_meta)
        got = []
        for k in range(1, seen["count"] + 1):
            ctx.set(d.rd_addr, k); await ctx.tick(); got.append(ctx.get(d.rd_data))
        seen["bytes"] = bytes(got)
        await b.pulse(ctx, d.done); await ctx.tick()
    b.run(body)
    assert b.req_at == [seen["t"] + 1]                    # the clock after the sample named
    assert seen["count"] == len(f) + 1 and seen["bytes"][:len(f)] == f and seen["meta"] == 0xABC
    assert b.events == [("sent", seen["t"] & 0xFFFFFF, 0x42, 0)]


def test_refused_arms_and_cancel():
    b = Bench()
    seen = {}

    async def body(ctx):
        d = b.dut
        await b.arm(ctx, 100)                                 # nothing in the buffer
        await ctx.tick()
        await b.load(ctx, mpdu())
        await b.arm(ctx, 1); await ctx.tick()                 # under 2 samples ahead
        await b.arm(ctx, -5); await ctx.tick()                # in the past
        await b.arm(ctx, 8 * SYM + 1, cca=1); await ctx.tick()      # no room for the CCA
        seen["t"] = await b.arm(ctx, 500)
        await ctx.tick().repeat(3)
        await b.arm(ctx, 700)                                 # while armed: refused, the first stays
        await ctx.tick().repeat(3)
        await b.pulse(ctx, d.cancel); await ctx.tick().repeat(600)
        seen["t2"] = await b.arm(ctx, 2 + 8 * SYM, cca=1)     # the closest arm with CCA
        await b.until_req(ctx); await b.pulse(ctx, d.kill); await ctx.tick()
    b.run(body)
    assert [e[0] for e in b.events] == ["empty", "late", "late", "late", "armed", "cancelled", "abort"]
    assert b.events[5][1] == seen["t"] & 0xFFFFFF and b.req_at == [seen["t2"] + 1]


def test_cca_by_energy_and_by_carrier():
    b = Bench()

    async def body(ctx):
        d = b.dut
        await b.load(ctx, mpdu(ar=0))
        ctx.set(d.cca_ed, 1); ctx.set(d.cca_cs, 1); ctx.set(d.cca_thresh, 40)
        ctx.set(d.energy, 44)                                 # 15 readings / 16 = 41: above the threshold
        await b.arm(ctx, 300, cca=1); assert not await b.until_req(ctx)
        ctx.set(d.energy, 43)                                 # 15 readings / 16 = 40: clear
        await b.arm(ctx, 300, cca=1); assert await b.until_req(ctx)
        await b.pulse(ctx, d.done); await ctx.tick()
        t = await b.arm(ctx, 300, cca=1)                      # one clock of carrier inside the CCA
        while ctx.get(d.now) != t - 20: await ctx.tick()
        await b.pulse(ctx, d.carrier)
        assert not await b.until_req(ctx)
        t = await b.arm(ctx, 300, cca=1)                      # carrier before the CCA starts does not count
        while ctx.get(d.now) != t - 8 * SYM - 5: await ctx.tick()
        await b.pulse(ctx, d.carrier)
        assert await b.until_req(ctx)
        await b.pulse(ctx, d.done); await ctx.tick()
        ctx.set(d.energy, 200); ctx.set(d.cca_ed, 0)          # energy detection off
        await b.arm(ctx, 300, cca=1); assert await b.until_req(ctx)
        await b.pulse(ctx, d.done); await ctx.tick()
    b.run(body)
    assert [e[0] for e in b.events] == ["cca_busy", "sent", "cca_busy", "sent", "sent"]


def test_ack_wait():
    b = Bench()
    seen = {}

    async def body(ctx):
        d = b.dut
        ctx.set(d.ack_wait, 10)
        await b.load(ctx, mpdu(seq=0x42))
        await b.arm(ctx, 50, wait_ack=1); await b.until_req(ctx); await b.pulse(ctx, d.done)
        ctx.set(d.rx_crc_ok, 1); ctx.set(d.rx_ftype, 2); ctx.set(d.rx_fp, 1)
        ctx.set(d.rx_seq, 0x43); await b.pulse(ctx, d.rx_eof)          # another frame's ACK: ignored
        ctx.set(d.rx_seq, 0x42); ctx.set(d.rx_ftype, 1); await b.pulse(ctx, d.rx_eof)    # a data frame: ignored
        ctx.set(d.rx_ftype, 2); await b.pulse(ctx, d.rx_eof); await ctx.tick()
        await b.arm(ctx, 50, wait_ack=1); await b.until_req(ctx); await b.pulse(ctx, d.done)      # a retry: no ACK
        t0 = ctx.get(d.now)
        while len(b.events) < 2: await ctx.tick()
        seen["wait"] = ctx.get(d.now) - t0
        await b.arm(ctx, 50, wait_ack=0); await b.until_req(ctx); await b.pulse(ctx, d.done); await ctx.tick()
        await b.load(ctx, mpdu(ar=0))                                   # no AR bit: nothing to wait for
        await b.arm(ctx, 50, wait_ack=1); await b.until_req(ctx); await b.pulse(ctx, d.done); await ctx.tick()
    b.run(body)
    assert [(e[0], e[3]) for e in b.events] == [("acked", 1), ("no_ack", 0), ("sent", 0), ("sent", 0)]
    assert 10 * SYM <= seen["wait"] <= 10 * SYM + 4


def test_denied_and_the_buffer():
    b = Bench()
    seen = {}

    async def body(ctx):
        d = b.dut
        await b.load(ctx, mpdu(ar=0))
        await b.arm(ctx, 50); await b.until_req(ctx, grant=0); await ctx.tick()
        await b.load(ctx, bytes(range(200)))                  # longer than the buffer: the rest is dropped
        ctx.set(d.rd_addr, BUF_LEN - 1); await ctx.tick(); seen["last"] = ctx.get(d.rd_data)
        await b.pulse(ctx, d.clear)
        await b.arm(ctx, 50); await ctx.tick()
    b.run(body)
    assert [e[0] for e in b.events] == ["busy", "empty"] and seen["last"] == BUF_LEN - 2


def test_energy_detect_peaks():
    d = EnergyDetect(4, unit=8)
    got = []

    async def body(ctx):
        async def go(mask, units):
            ctx.set(d.mask, mask); ctx.set(d.units, units); ctx.set(d.start, 1); await ctx.tick(); ctx.set(d.start, 0)
        ctx.set(d.tick, 1); ctx.set(d.ev_ready, 1)
        for k in range(4): ctx.set(d.energy[k], 10 + k)
        ctx.set(d.energy[2], 250); await ctx.tick()           # before the measurement: not counted
        ctx.set(d.energy[2], 12)
        await go(0b1101, 3)
        await ctx.tick().repeat(5)
        ctx.set(d.energy[3], 99); await ctx.tick(); ctx.set(d.energy[3], 13)      # one clock is enough
        ctx.set(d.energy[1], 77); await ctx.tick(); ctx.set(d.energy[1], 11)      # not selected
        ctx.set(d.ev_ready, 0)
        await ctx.tick().repeat(40)
        assert ctx.get(d.busy) and not got                    # held back
        ctx.set(d.ev_ready, 1)
        await ctx.tick().repeat(10)
        assert not ctx.get(d.busy)
        await go(0b0010, 2); await ctx.tick().repeat(4)
        ctx.set(d.stop, 1); await ctx.tick(); ctx.set(d.stop, 0)      # stopped: no result
        await ctx.tick().repeat(40)

    async def watch(ctx):
        async for _, _, stb, ch, peak in ctx.tick().sample(d.ev_stb, d.ev_ch, d.ev_peak):
            if stb: got.append((ch, peak))
    sim = Simulator(d); sim.add_clock(1e-8)
    sim.add_testbench(watch, background=True); sim.add_testbench(body); sim.run()
    assert got == [(0, 10), (2, 12), (3, 99)]
