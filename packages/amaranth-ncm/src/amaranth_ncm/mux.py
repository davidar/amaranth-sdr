"""NtbMux: several sources of whole NTBs onto one IN endpoint, as one NTB sequence."""
from amaranth import *


class NtbMux(Elaboratable):
    """Whole NTBs from n sources to one output, strict priority (index 0 first), arbitration only at NTB boundaries
    (a started NTB completes); word 1 of each NTB (wHeaderLength | wSequence) is rewritten with the mux's own sequence
    counter, so the host sees one sequence.

    Ports (domain "sync"): i[k] and o are dicts of data (32), last, valid, ready; word 0 of a packet is the NTH16's
    signature, `last` marks the NTB's last word.
    start_ok[k] (in, default 1): input k may START an NTB only while 1, e.g. while the store behind the output is
    nearly empty, so that a bulk source cannot queue up in front of a more urgent one. A gate never cuts an NTB that
    has started. A source that decides its NTB's contents when it raises valid should gate itself with the same
    condition instead, so it does not commit early; both forms compose.
    sent[k] (out, 32 bits): NTBs input k has sent."""

    def __init__(self, n=2):
        self.n = n
        self.i = [dict(data=Signal(32, name=f"i{k}_data"), last=Signal(name=f"i{k}_last"),
                       valid=Signal(name=f"i{k}_valid"), ready=Signal(name=f"i{k}_ready")) for k in range(n)]
        self.o = dict(data=Signal(32, name="o_data"), last=Signal(name="o_last"), valid=Signal(name="o_valid"),
                      ready=Signal(name="o_ready"))
        self.start_ok = [Signal(init=1, name=f"i{k}_start_ok") for k in range(n)]
        self.sent = [Signal(32, name=f"i{k}_sent") for k in range(n)]

    def elaborate(self, platform):
        m = Module()
        lock = Signal(); sel = Signal(range(self.n)); cur = Signal(range(self.n)); any_ = Signal()
        widx = Signal(2); seq = Signal(16)
        with m.If(lock):
            m.d.comb += [cur.eq(sel), any_.eq(1)]
        with m.Else():
            for k in reversed(range(self.n)):
                with m.If(self.i[k]["valid"] & self.start_ok[k]):
                    m.d.comb += [cur.eq(k), any_.eq(1)]
        for k, s in enumerate(self.i):
            with m.If(any_ & (cur == k)):
                m.d.comb += [self.o["data"].eq(Mux(widx == 1, Cat(s["data"][0:16], seq), s["data"])),
                             self.o["last"].eq(s["last"]), self.o["valid"].eq(s["valid"]),
                             s["ready"].eq(self.o["ready"])]
        with m.If(self.o["valid"]):
            m.d.sync += [lock.eq(~(self.o["ready"] & self.o["last"])), sel.eq(cur)]
        with m.If(self.o["valid"] & self.o["ready"]):
            with m.If(self.o["last"]):
                m.d.sync += [widx.eq(0), seq.eq(seq + 1)]
                for k in range(self.n):
                    with m.If(cur == k):
                        m.d.sync += self.sent[k].eq(self.sent[k] + 1)
            with m.Elif(widx != 3):
                m.d.sync += widx.eq(widx + 1)
        return m
