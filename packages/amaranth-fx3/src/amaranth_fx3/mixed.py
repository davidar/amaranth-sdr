"""MixedFlatSlaveFifo32: a flat-port block whose two thread pairs are framed differently.

Threads 0/1 (data) are FlatSlaveFifo32's: 64-bit streams, packets framed by the length field of their first word.
Threads 2/3 (FlatSlaveFifo32's ctrl / resp pair) are plain 32-bit packet streams on the bus clock instead, for traffic
that has no length word of its own, such as the NTBs of a CDC-NCM function ("net" in the port names):

  nout_*  (bus clock, 32-bit) OUT thread 2: OutPath(width=32, framing="buffer"): tlast = the end of an FX3 buffer (one
          host transfer, or a buffer-sized piece of it)
  nin_*   (bus clock, 32-bit, tlast = a packet's last word) IN thread 3: a whole-packet store (PacketStore, nin_depth
          words, no clock crossing) -> BusMaster. A packet that fits the store goes out in one burst with PKTEND (or
          PKTEND + the bus master's pad word on a USB-packet multiple). For packets longer than the store use
          longpackets.BufferGateStore.

BusMaster's buffer_words is per block: 4096 (16 KiB) for every thread, and the FX3 firmware's buffers on all IN
threads must match.

Ports: FLAT_PORTS without ctrl_* / resp_*, plus nout_tdata[31:0], nout_tlast, nout_tvalid (out), nout_tready (in),
nin_tdata[31:0], nin_tlast, nin_tvalid (in), nin_tready (out), nin_level[13:0] (out: words in the IN store, so that a
low-priority source can hold back a packet while the store is not nearly empty). bus_error[1] = 0: buffer framing has
no framing error.

    python -m amaranth_fx3.mixed fx3_slave_fifo32_mixed.v
"""
from amaranth import *
from amaranth.hdl._ir import PortDirection
from amaranth.lib import io
from amaranth.lib.cdc import FFSynchronizer

from .slavefifo import BusMaster, OutPath, InPath, PacketStore, FlatSlaveFifo32, bus_pads

MODULE = "fx3_slave_fifo32_mixed"
NIN_DEPTH = 8192                 # words (32 KiB): two 16 KiB packets (one draining, one written), whole-packet gate
NET_PORTS = [("nout_tdata", "o", 32), ("nout_tlast", "o", 1), ("nout_tvalid", "o", 1), ("nout_tready", "i", 1),
             ("nin_tdata", "i", 32), ("nin_tlast", "i", 1), ("nin_tvalid", "i", 1), ("nin_tready", "o", 1),
             ("nin_level", "o", 14)]
SIZES = dict(DATA_RX_FIFO_SIZE=14, DATA_TX_FIFO_SIZE=14, CTRL_RX_FIFO_SIZE=5, CTRL_TX_FIFO_SIZE=5)   # the defaults here
DROPPED = ("ctrl_tdata", "ctrl_tlast", "ctrl_tvalid", "ctrl_tready", "resp_tdata", "resp_tlast", "resp_tvalid",
           "resp_tready")


class MixedFlatSlaveFifo32(FlatSlaveFifo32):
    """FlatSlaveFifo32 with the second thread pair as 32-bit packet streams on the bus clock (the module docstring has
    the ports). nin_depth: words in the IN store, at least the longest packet; the other arguments (FIFO sizes,
    addresses, `rename`, `pin_regs`) are FlatSlaveFifo32's."""

    def __init__(self, nin_depth=NIN_DEPTH, **kw):
        kw = {**SIZES, **kw}
        super().__init__(**kw)
        self.nin_depth = nin_depth
        for n, d, w in NET_PORTS:
            self.s[n] = Signal(w, name=n)

    def ports(self):
        p = super().ports()
        for n in DROPPED:
            p.pop(n)
        D = {"i": PortDirection.Input, "o": PortDirection.Output}
        for n, d, w in NET_PORTS:
            p[n] = (self.s[n], D[d])
        return p

    def elaborate(self, platform):
        # FlatSlaveFifo32.elaborate with threads 2/3 replaced
        m = Module()
        s = self.s
        fifo_rst_g = Signal(); gpif_rst_f = Signal()
        for name, clk, rst in (("gpif", "gpif_clk", s["gpif_rst"]), ("fifo", "fifo_clk", s["fifo_rst"]),
                               ("gx", "gpif_clk", s["gpif_rst"] | fifo_rst_g),
                               ("fx", "fifo_clk", s["fifo_rst"] | gpif_rst_f)):
            m.domains += ClockDomain(name, local=True)
            m.d.comb += [ClockSignal(name).eq(s[clk]), ResetSignal(name).eq(rst)]
        m.submodules.rs_g = FFSynchronizer(s["fifo_rst"], fifo_rst_g, o_domain="gpif", reset_less=True)
        m.submodules.rs_f = FFSynchronizer(s["gpif_rst"], gpif_rst_f, o_domain="fifo", reset_less=True)

        if not self.pin_regs:
            m.submodules.bus = bus = DomainRenamer("gpif")(BusMaster(**self.addrs))
            m.submodules.buf = buf = io.Buffer("io", io.SingleEndedPort(s["gpif_d"]))
            m.d.comb += [bus.d_i.eq(buf.i), buf.o.eq(bus.d_o), buf.oe.eq(bus.d_oe),
                         bus.enb.eq(s["gpif_enb"]), bus.ctl.eq(s["gpif_ctl"]),
                         s["sloe"].eq(bus.sloe), s["slrd"].eq(bus.slrd), s["slwr"].eq(bus.slwr), s["slcs"].eq(0),
                         s["pktend"].eq(bus.pktend), s["fifoadr"].eq(bus.fifoadr)]
        else:
            # pin registers (BusMaster(pin_regs=True)): the pads get copies of the output registers that the tools can
            # put in the I/O tiles
            m.submodules.bus = bus = DomainRenamer("gpif")(BusMaster(**self.addrs, pin_regs=True))
            m.d.comb += bus_pads(m, bus, s) + [bus.enb.eq(s["gpif_enb"]), bus.ctl.eq(s["gpif_ctl"])]

        tx = OutPath(self.sizes["data_tx"])
        nout = OutPath(self.sizes["ctrl_tx"], width=32, framing="buffer")
        rx = InPath(self.sizes["data_rx"])
        m.submodules.tx_path = tx
        m.submodules.nout_path = nout
        m.submodules.rx_path = rx
        m.submodules.nin_store = nin = DomainRenamer("gpif")(PacketStore(32, self.nin_depth, release_when_full=True))
        for j, (op, pre) in enumerate(((tx, "tx"), (nout, "nout"))):
            r = bus.rd[j]
            m.d.comb += [op.push_data.eq(r["push_data"]), op.push_last.eq(r["push_last"]),
                         op.push_en.eq(r["push_en"]), r["local_empty"].eq(op.local_empty),
                         r["guard_ok"].eq(op.guard_ok),
                         s[pre + "_tdata"].eq(op.tdata), s[pre + "_tlast"].eq(op.tlast),
                         s[pre + "_tvalid"].eq(op.tvalid), op.tready.eq(s[pre + "_tready"])]
        m.d.comb += [rx.tdata.eq(s["rx_tdata"]), rx.tlast.eq(s["rx_tlast"]), rx.tvalid.eq(s["rx_tvalid"]),
                     s["rx_tready"].eq(rx.tready)]
        m.d.comb += [nin.w_data.eq(s["nin_tdata"]), nin.w_last.eq(s["nin_tlast"]), nin.w_en.eq(s["nin_tvalid"]),
                     s["nin_tready"].eq(nin.w_rdy), s["nin_level"].eq(nin.level)]
        w0, w1 = bus.wr
        m.d.comb += [w0["avail"].eq(rx.avail), w0["data"].eq(rx.data), w0["last"].eq(rx.last), rx.r_en.eq(w0["r_en"]),
                     w1["avail"].eq(nin.r_valid), w1["data"].eq(nin.r_data), w1["last"].eq(nin.r_last),
                     nin.r_en.eq(w1["r_en"])]
        m.d.comb += s["bus_error"].eq(Cat(tx.error, C(0, 1)))
        m.d.comb += s["debug"].eq(Cat(bus.state, bus.fifoadr, rx.avail, nin.r_valid, bus.held_valid,
                                      bus.collision, tx.overflow, nout.overflow, tx.local_empty,
                                      nout.local_empty, bus.probe))
        return m


def generate(path, nin_depth=NIN_DEPTH, pin_regs=False, name=MODULE, rename=None):
    """Write the block as Verilog module `name`. `rename` maps FLAT_PORTS names to other port names."""
    from amaranth.back import verilog
    top = MixedFlatSlaveFifo32(nin_depth=nin_depth, rename=rename, **({"pin_regs": True} if pin_regs else {}))
    v = verilog.convert(top, name=name, ports=top.ports(), emit_src=False)
    with open(path, "w") as f:
        f.write("// %s: FX3 slave-FIFO bus master, threads 2/3 32-bit (buffer-framed OUT, whole-packet IN),\n"
                "// generated by amaranth_fx3 (MIT). IN store %d words.\n"
                % (name, nin_depth))
        f.write(v)


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("out", nargs="?", default=MODULE + ".v")
    ap.add_argument("--pin-regs", action="store_true", help="pads driven by I/O-tile copies of the bus registers")
    a = ap.parse_args(argv)
    generate(a.out, pin_regs=a.pin_regs)


if __name__ == "__main__":
    main()
