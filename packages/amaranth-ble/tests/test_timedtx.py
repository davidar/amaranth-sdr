"""TimedTx in Amaranth simulation: the trigger clock, the arming window, the bank switch, T_IFS after a received
frame, the address match with re-arm, and every result status."""
from amaranth.sim import Simulator

from amaranth_ble.timedtx import TimedTx, STATUS

ADDR = 0x665544332211


class Bench:
    """One test bench drives everything; `now` advances every clock (now_stb held high) from `self.now`."""

    def __init__(self, n_rx=3, **kw):
        self.d = TimedTx(n_rx, **kw)
        self.results, self.req_at = [], []
        self.grant, self.inhibited = 1, 0

    def run(self, body, clocks=400):
        d = self.d

        async def tb(ctx):
            self.ctx = ctx
            ctx.set(d.now_stb, 1); ctx.set(d.r_ready, 1)
            await body(self)
            await self.step(20)
        sim = Simulator(d)
        sim.add_clock(1e-8)
        sim.add_testbench(tb)
        sim.run()
        return [(t, STATUS[s], q, m) for t, s, q, m in self.results]

    async def step(self, n=1, **pulse):
        """n clocks; `pulse` signals have the given value in the first of them and 0 after."""
        d, ctx = self.d, self.ctx
        for k, v in pulse.items():
            ctx.set(getattr(d, k), v)
        for i in range(n):
            ctx.set(d.grant, self.grant); ctx.set(d.inhibited, self.inhibited)
            if ctx.get(d.req):
                self.req_at.append(ctx.get(d.now))
            if ctx.get(d.r_valid):
                self.results.append(tuple(ctx.get(s) for s in (d.r_t, d.r_status, d.r_seq, d.r_meta)))
            await ctx.tick()
            ctx.set(d.now, (ctx.get(d.now) + 1) & ((1 << d.time_bits) - 1))
            for k in pulse:
                ctx.set(getattr(d, k), 0)

    async def push(self, pdu):
        for b in pdu:
            await self.step(push_stb=1, push_data=b)

    async def read(self, n):
        out = []
        for k in range(n):
            self.ctx.set(self.d.rd_pos, k)
            await self.step()
            out.append(self.ctx.get(self.d.rd_data))
        return out

    async def frame(self, k, pdu, crc_ok=True):
        """A received frame on receiver k: sof, its bytes, eof."""
        await self.step(rx_sof=1 << k)
        for b in pdu:
            await self.step(rx_stb=1 << k, rx_data=b << (8 * k))
            await self.step()
        await self.step(rx_eof=1 << k, rx_crc_ok=int(crc_ok) << k)
        return self.ctx.get(self.d.now) - 1          # `now` in the eof clock


def adv(addr=ADDR, pdu_type=0):
    return [pdu_type, 6] + [(addr >> (8 * k)) & 0xFF for k in range(6)] + [0xAA]


def test_fires_in_the_clock_where_now_is_t():
    b = Bench()

    async def body(b):
        await b.push([1, 2, 3, 4, 5])
        await b.step(arm_at=1, t=50, meta=0x5A)
        assert b.ctx.get(b.d.armed) and b.ctx.get(b.d.count) == 5 and b.ctx.get(b.d.f_meta) == 0x5A
        assert await b.read(5) == [1, 2, 3, 4, 5]
        await b.step(60)
        await b.step(done=1)
    assert b.run(body) == [(50, "sent", 1, 0x5A), (50, "done", 1, 0x5A)]
    assert b.req_at == [50]


def test_arming_window():
    """t - now must be in [2, 2^(time_bits-1)): one sample ahead and anything behind are LATE; LATE counts in seq."""
    b = Bench(time_bits=12)

    async def body(b):
        for lead in (1, 0, -3, 2048):
            await b.step(arm_at=1, t=(b.ctx.get(b.d.now) + lead) & 0xFFF)
            assert not b.ctx.get(b.d.armed)
        await b.step(arm_at=1, t=(b.ctx.get(b.d.now) + 2) & 0xFFF)
        assert b.ctx.get(b.d.armed)
        await b.step(5)
        await b.step(done=1)
    res = b.run(body)
    assert [(s, q) for _, s, q, _ in res] == [("late", 0), ("late", 1), ("late", 2), ("late", 3), ("sent", 5),
                                              ("done", 5)]
    assert len(b.req_at) == 1


def test_next_pdu_goes_to_the_other_bank_and_a_second_arm_is_refused():
    b = Bench()

    async def body(b):
        await b.push([10, 11, 12])
        await b.step(arm_at=1, t=200, meta=1)
        await b.push([20, 21])                       # the next PDU, while the first waits
        assert await b.read(3) == [10, 11, 12]
        await b.step(arm_at=1, t=300, meta=2)        # refused: the armed frame is untouched, the pushed bytes are gone
        assert b.ctx.get(b.d.count) == 3 and await b.read(3) == [10, 11, 12]
        await b.step(cancel=1)
        assert not b.ctx.get(b.d.armed)
        await b.push([30])
        await b.step(arm_at=1, t=b.ctx.get(b.d.now) + 10, meta=3)
        assert b.ctx.get(b.d.count) == 1 and await b.read(1) == [30]
        await b.step(20)
        await b.step(preempted=1)
    res = b.run(body)
    assert [(s, q, m) for _, s, q, m in res] == [("armed", 1, 2), ("cancelled", 1, 1), ("sent", 2, 3),
                                                 ("preempted", 2, 3)]
    assert res[0][0] == 300                          # a refused arm reports the time it asked for


def test_refused_at_the_trigger():
    for inhibited, want in ((0, "busy"), (1, "inhibited")):
        b = Bench()
        b.grant, b.inhibited = 0, inhibited

        async def body(b):
            await b.push([1])
            await b.step(arm_at=1, t=30)
            await b.step(40)
            assert not b.ctx.get(b.d.armed)
        assert [s for _, s, _, _ in b.run(body)] == [want]


def test_after_a_received_frame():
    """d samples after the eof of the selected receiver; other receivers and bad CRCs (with need_crc) do not count."""
    b = Bench()
    got = {}

    async def body(b):
        await b.push([7, 8])
        await b.step(arm_after=1, d=40, sel=0b010, need_crc=1)
        await b.frame(0, adv())                      # another receiver
        await b.frame(1, adv(), crc_ok=False)        # the right one, bad CRC
        assert not b.req_at
        got["eof"] = await b.frame(1, adv())
        await b.step(60)
        await b.step(done=1)
    res = b.run(body)
    assert b.req_at == [got["eof"] + 40]
    assert res == [(got["eof"] + 40, "sent", 1, 0), (got["eof"] + 40, "done", 1, 0)]


def test_after_with_d_below_two_is_late():
    b = Bench()

    async def body(b):
        await b.step(arm_after=1, d=1, sel=1, t=0x123)
    assert b.run(body) == [(0x123, "late", 0, 0)]


def test_match_and_rearm():
    """Active scanning: only a frame of a type in the mask from the wanted address fires; with re-arm the frame waits
    again after each use, sequence number + 1."""
    b = Bench(match_rx=[1])
    eofs = []

    async def body(b):
        ctx, d = b.ctx, b.d
        ctx.set(d.match_addr, ADDR); ctx.set(d.match_types, 1 << 0 | 1 << 6); ctx.set(d.match_en, 1)
        ctx.set(d.match_rearm, 1)
        await b.push([0x83, 12])
        await b.step(arm_after=1, d=10, sel=0b010)
        await b.frame(1, adv(ADDR ^ 0x100))          # another advertiser
        await b.frame(1, adv(pdu_type=2))            # the right address, a type outside the mask
        assert not b.req_at
        for pdu_type in (0, 6):
            eofs.append(await b.frame(1, adv(pdu_type=pdu_type)))
            await b.step(20)
            await b.step(done=1)
            assert ctx.get(d.armed)                  # waiting again
        await b.step(cancel=1)
        assert not ctx.get(d.armed)
    res = b.run(body, clocks=800)
    assert b.req_at == [e + 10 for e in eofs]
    assert [(s, q) for _, s, q, _ in res] == [("sent", 1), ("done", 1), ("sent", 2), ("done", 2), ("cancelled", 3)]


def test_match_ignores_receivers_outside_match_rx():
    b = Bench(match_rx=[1])

    async def body(b):
        b.ctx.set(b.d.match_addr, ADDR); b.ctx.set(b.d.match_types, 0xFFFF); b.ctx.set(b.d.match_en, 1)
        await b.push([1])
        await b.step(arm_after=1, d=10, sel=0b001)   # receiver 0 is not in match_rx: never fires while the match is on
        await b.frame(0, adv())
        await b.step(30)
        assert b.ctx.get(b.d.armed) and not b.req_at
        b.ctx.set(b.d.match_en, 0)
        await b.frame(0, adv())
        await b.step(30)
    b.run(body)
    assert len(b.req_at) == 1
