# SPDX-License-Identifier: MIT
"""AD9361 (and AD9363/AD9364) CMOS data-port interface: dual port, full duplex, DDR, 12 lanes per direction.

Receive on P1_D[11:0] (I captured at the falling edge of DATA_CLK, Q and RX_FRAME at the rising edge), transmit on
P0_D[11:0] (I in the FB_CLK-high half, Q in the low half, FB_CLK and TX_FRAME driven by the FPGA), one complex sample
per DATA_CLK period, one-channel (1R1T) or two-channel (2R2T: the channels alternate periods, RX_FRAME/TX_FRAME high
for channel 1) chosen at run time.

Layers:
  FrameTrack   the two-channel frame-tracking rule (one register).
  CmosCore     every register of the block in one clock domain (its `clk`/`rst` ports), no primitives: the input
               DDR registers' outputs come in as plain words, the output DDR registers' inputs and the tristate go out
               as plain words. This is the unit the equivalence proof covers (docs/VERIFICATION.md).
  CmosXilinx7  CmosCore plus Xilinx 7-series primitives (BUFG, BUFGCE, IDDR, ODDR, IOBUF) and two reset
               synchronisers, with flat Verilog-style ports.
  Ad9361Cmos   CmosXilinx7 as an `amaranth.lib.wiring.Component` with `amaranth.lib.stream` sample interfaces.

Data timing inside the io domain ("edge E" = an io-clock rising edge; docs/SPEC.md sections 2, 4, 5):
  IDDR at E:     Q2 = I of the period that ended at E (captured at its falling edge), Q1 = Q and RX_FRAME of it.
  FrameTrack decides from the IDDR's frame Q1 and the radio-CE register whether that period is a first half.
  outputs:       loaded directly from the IDDR outputs at the next edge (E+1); at a second-half edge rx_i1/q1 <= held
                 first-half sample, rx_i0/q0 <= this sample, rx_stb 1.
  radio clock:   the BUFGCE CE register follows rx_stb in two-channel mode (1 in one-channel mode), so the radio
                 clock pulse is the edge after the sample outputs changed.
  transmit:      tx_* are registered once into the drive registers; od1/od2 (14 lanes: [11:0] data, [12]
                 TX_FRAME, [13] FB_CLK) = those registers through the combinational test-mode mux, taken by the ODDRs
                 at the next edge (high half / low half of the following period).

Board parameters (docs/SPEC.md section 8), with defaults taken from the board the block was first built for:
  index0_channel  which AD9361 channel the flat ports' index 0 (`rx_i0`, `tx_i0`, ...) carries: 2 (default; index 1
                  is then channel 1) or 1 (index 0 = channel 1, index 1 = channel 2). In two-channel mode the
                  channel-1 period always comes first on the wire, whatever the index.
  tx_1r1t_source  the sample transmitted in one-channel mode: "ch2_if_nonzero" (default: chip channel 2's sample when
                  it is non-zero, else channel 1's), "ch1_if_nonzero", "ch1" or "ch2".
Ad9361Cmos names the channels by chip number, so for it only `tx_1r1t_source` matters.
"""

from amaranth.hdl import (Cat, ClockDomain, ClockSignal, Const, Elaboratable, Instance, IOPort, Module, Mux, ResetSignal,
                          Signal)
from amaranth.hdl._ir import PortDirection
from amaranth.back import verilog
from amaranth.hdl import signed
from amaranth.lib import data, stream, wiring
from amaranth.lib.wiring import In, Out


LANES = 14              # [11:0] data, [12] TX_FRAME, [13] FB_CLK
LANE_FRAME = 12
LANE_FBCLK = 13

TX_1R1T_SOURCES = ("ch2_if_nonzero", "ch1_if_nonzero", "ch1", "ch2")


def _check_params(index0_channel, tx_1r1t_source):
    if index0_channel not in (1, 2):
        raise ValueError(f"index0_channel must be 1 or 2, not {index0_channel!r}")
    if tx_1r1t_source not in TX_1R1T_SOURCES:
        raise ValueError(f"tx_1r1t_source must be one of {TX_1R1T_SOURCES}, not {tx_1r1t_source!r}")

_ASYNC = {"ASYNC_REG": "TRUE"}


def gray(x):
    return x ^ (x >> 1)


class FrameTrack(Elaboratable):
    """Two-channel frame tracking (docs/SPEC.md section 3).

    Each io clock one period's captured RX_FRAME level comes in on `frame`. `first` (combinational) says whether
    that period is a first half (channel 1): `frame != frame_prev ? frame : ce`, where `ce` is the radio-CE register
    after the previous edge (the alternation state: 0 after a first half, 1 after a second half, 1 in one-channel
    mode and at reset) and `frame_prev` the previous period's level (a register in `domain`, 0 after reset). So a
    changing frame sets the kind, a stuck frame free-runs, and the first two-channel period after a mode switch or a
    reset with a steady frame is a first half.
    """

    def __init__(self, domain="io"):
        self.domain = domain
        self.frame = Signal()
        self.ce = Signal()
        self.first = Signal()
        self.prev_frame = Signal()

    def elaborate(self, platform):
        m = Module()
        m.d.comb += self.first.eq(Mux(self.frame != self.prev_frame, self.frame, self.ce))
        m.d[self.domain] += self.prev_frame.eq(self.frame)
        return m


class CmosCore(Elaboratable):
    """All io-domain logic of the block, primitive-free (docs/SPEC.md section 7); the primitives are outside
    (CmosXilinx7).

    The io clock and reset come in as the ports `clk`/`rst` (the core defines its own local "adio" domain on them).
    `tri` is a Verilog keyword, so the generated port is the escaped identifier `\\tri ` (Yosys name `tri`)."""

    def ports(self):
        I, O = PortDirection.Input, PortDirection.Output
        names_in = ["clk", "rst", "mimo", "rx_q1", "rx_q2", "frame_q1", "frame_q2", "tx_i0", "tx_q0", "tx_i1",
                    "tx_q1", "pad", "pins_oe", "pins_test", "pins_level", "pins_clear"]
        names_out = ["radio_ce", "rx_i0", "rx_q0", "rx_i1", "rx_q1_out", "rx_stb", "rx_frame_q", "tx_stb", "od1",
                     "od2", "tri", "pins_oe_q", "io_tog", "run_lane", "run_cmp_g", "run_mis_g"]
        return {**{n: (getattr(self, n), I) for n in names_in}, **{n: (getattr(self, n), O) for n in names_out}}

    def __init__(self, *, index0_channel=2, tx_1r1t_source="ch2_if_nonzero"):
        _check_params(index0_channel, tx_1r1t_source)
        self.index0_channel = index0_channel
        self.tx_1r1t_source = tx_1r1t_source
        # from the IDDRs (Q1 = rising-edge capture, Q2 = preceding falling-edge capture)
        self.clk = Signal()              # the io clock
        self.rst = Signal()              # the io-domain reset (synchronous; the io reset synchroniser's output)
        self.rx_q1 = Signal(12)          # Q
        self.rx_q2 = Signal(12)          # I
        self.frame_q1 = Signal()
        self.frame_q2 = Signal()
        # asynchronous controls (synchronised here)
        self.mimo = Signal()
        self.pins_oe = Signal()
        self.pins_test = Signal()
        self.pins_level = Signal()
        self.pins_clear = Signal()
        # radio side
        self.rx_i0 = Signal(12)
        self.rx_q0 = Signal(12)
        self.rx_i1 = Signal(12)
        self.rx_q1_out = Signal(12)
        self.rx_stb = Signal()
        self.rx_frame_q = Signal(2)
        self.tx_i0 = Signal(12)
        self.tx_q0 = Signal(12)
        self.tx_i1 = Signal(12)
        self.tx_q1 = Signal(12)
        self.tx_stb = Signal()
        self.radio_ce = Signal(init=1)   # the BUFGCE CE register
        # to the ODDRs / IOBUFs
        self.od1 = Signal(LANES)      # ODDR D1 (clock-high half)
        self.od2 = Signal(LANES)      # ODDR D2 (clock-low half)
        self.tri = Signal(init=1)     # IOBUF T, all lanes
        self.pad = Signal(LANES)      # IOBUF O readback (asynchronous)
        # pin-guard outputs
        self.pins_oe_q = Signal()
        self.io_tog = Signal()
        self.run_lane = Signal(LANES)
        self.run_cmp_g = Signal(32)
        self.run_mis_g = Signal(32)

    def _sync2(self, m, src, name, domain="adio_nr"):
        s1 = Signal(name=f"{name}_s1", attrs=_ASYNC)
        s2 = Signal(name=f"{name}_s2", attrs=_ASYNC)
        m.d[domain] += [s1.eq(src), s2.eq(s1)]
        return s2

    def elaborate(self, platform):
        m = Module()
        # "adio" carries the io-domain reset (rx_stb, tx_stb, CE, the transmit frame state); "adio_nr" is the same clock
        # for the registers that need no reset (sample data, pin guard, comparator).
        m.domains.adio = io = ClockDomain("adio", local=True)
        m.domains.adio_nr = adio_nr = ClockDomain(reset_less=True, local=True)
        m.d.comb += [io.clk.eq(self.clk), io.rst.eq(self.rst), adio_nr.clk.eq(self.clk)]

        # the mode synchroniser is cleared by the io reset: during the reset the block follows the one-channel rule
        mimo = self._sync2(m, self.mimo, "mimo", domain="adio")
        oe = self._sync2(m, self.pins_oe, "pins_oe")
        test = self._sync2(m, self.pins_test, "pins_test")
        level = self._sync2(m, self.pins_level, "pins_level")
        clear = self._sync2(m, self.pins_clear, "pins_clear")

        # ---- receive -------------------------------------------------------------------------------------------
        # The output registers load straight from the IDDR outputs (docs/SPEC.md "Latency"): no intermediate stage.
        d_i = self.rx_q2
        d_q = self.rx_q1
        d_f = self.frame_q1
        m.d.adio_nr += self.rx_frame_q.eq(Cat(self.frame_q2, self.frame_q1))

        m.submodules.frame = ft = FrameTrack("adio")
        m.d.comb += [ft.frame.eq(d_f), ft.ce.eq(self.radio_ce)]
        first = Signal()
        m.d.comb += first.eq(ft.first)

        # chip-channel views of the index-named ports (section 8: index0_channel)
        idx0 = ((self.rx_i0, self.rx_q0), (self.tx_i0, self.tx_q0))
        idx1 = ((self.rx_i1, self.rx_q1_out), (self.tx_i1, self.tx_q1))
        (c1_rx, c1_tx), (c2_rx, c2_tx) = (idx1, idx0) if self.index0_channel == 2 else (idx0, idx1)

        hold_i = Signal(12)
        hold_q = Signal(12)
        with m.If(~mimo):
            m.d.adio_nr += [c2_rx[0].eq(d_i), c2_rx[1].eq(d_q), c1_rx[0].eq(d_i), c1_rx[1].eq(d_q)]
            m.d.adio += [self.rx_stb.eq(1), self.radio_ce.eq(1)]
        with m.Elif(first):
            m.d.adio_nr += [hold_i.eq(d_i), hold_q.eq(d_q)]
            m.d.adio += [self.rx_stb.eq(0), self.radio_ce.eq(0)]
        with m.Else():
            m.d.adio_nr += [c1_rx[0].eq(hold_i), c1_rx[1].eq(hold_q), c2_rx[0].eq(d_i), c2_rx[1].eq(d_q)]
            m.d.adio += [self.rx_stb.eq(1), self.radio_ce.eq(1)]
        m.d.comb += self.tx_stb.eq(self.rx_stb)

        # ---- transmit ------------------------------------------------------------------------------------------
        out_i = Signal(12)
        out_q = Signal(12)
        tx_hi_frame = Signal(init=1)     # transmit frame state: TX_FRAME level for the next driven period
        hold0_i = Signal(12)             # the held chip-channel-2 sample
        hold0_q = Signal(12)
        with m.If(~mimo):
            src = self.tx_1r1t_source
            if src.endswith("_if_nonzero"):
                pref, other = (c2_tx, c1_tx) if src.startswith("ch2") else (c1_tx, c2_tx)
                with m.If(Cat(*pref) != 0):
                    m.d.adio_nr += [out_i.eq(pref[0]), out_q.eq(pref[1])]
                with m.Else():
                    m.d.adio_nr += [out_i.eq(other[0]), out_q.eq(other[1])]
            else:
                only = c2_tx if src == "ch2" else c1_tx
                m.d.adio_nr += [out_i.eq(only[0]), out_q.eq(only[1])]
            m.d.adio += tx_hi_frame.eq(1)
        with m.Elif(~first):
            # second half: chip channel 1 goes out next (TX_FRAME high); chip channel 2 waits
            m.d.adio_nr += [out_i.eq(c1_tx[0]), out_q.eq(c1_tx[1]), hold0_i.eq(c2_tx[0]), hold0_q.eq(c2_tx[1])]
            m.d.adio += tx_hi_frame.eq(1)
        with m.Else():
            m.d.adio_nr += [out_i.eq(hold0_i), out_q.eq(hold0_q)]
            m.d.adio += tx_hi_frame.eq(0)

        frame_lo = Signal()
        # TX_FRAME second half = txf(E) & mode(E), combinational in the CURRENT synchroniser output (docs/SPEC.md
        # "Transmit frame bit timing at a mode change"): low in the second half in one-channel mode.
        m.d.comb += frame_lo.eq(tx_hi_frame & mimo)
        norm_hi = Cat(out_i, tx_hi_frame, Const(1, 1))
        norm_lo = Cat(out_q, frame_lo, Const(0, 1))
        # out_i/out_q/tx_hi_frame are the drive registers (tx_* registered once); the test-mode mux between
        # them and the ODDR D1/D2 is combinational (docs/SPEC.md "Latency").
        m.d.comb += [
            self.od1.eq(Mux(test, level.replicate(LANES), norm_hi)),
            self.od2.eq(Mux(test, level.replicate(LANES), norm_lo)),
        ]

        # ---- pin guard -----------------------------------------------------------------------------------------
        m.d.adio_nr += [self.tri.eq(~oe), self.io_tog.eq(~self.io_tog)]
        m.d.comb += self.pins_oe_q.eq(~self.tri)

        # The window, exactly (docs/SPEC.md section 6). After edge E: h0/l0 = D1(E)/D2(E), the values the ODDRs latched at E;
        # h1/l1 = D1(E-1)/D2(E-1); cap = pad(E); en0/en1 = drv(E-1)/drv(E-2), the tristate register's "driving"
        # state after edges E-1 and E-2. The counters below are registers, so they update at E+1 from these.
        #   eligible iff D1(E-1) == D2(E-1) == D1(E);  mismatch iff eligible and pad(E) != D1(E).
        h0 = Signal(LANES)
        l0 = Signal(LANES)
        h1 = Signal(LANES)
        l1 = Signal(LANES)
        cap = Signal(LANES)
        en0 = Signal()
        en1 = Signal()
        m.d.adio_nr += [h0.eq(self.od1), l0.eq(self.od2), h1.eq(h0), l1.eq(l0),
                        cap.eq(self.pad), en0.eq(~self.tri), en1.eq(en0)]
        elig = Signal(LANES)
        mis = Signal(LANES)
        m.d.comb += [elig.eq(~((h1 ^ l1) | (h1 ^ h0))), mis.eq(elig & (cap ^ h0))]
        enabled = en0 & en1               # drv(E-1) and drv(E-2)

        cnt_cmp = Signal(32)
        cnt_mis = Signal(32)
        with m.If(clear):
            m.d.adio_nr += [cnt_cmp.eq(0), cnt_mis.eq(0), self.run_lane.eq(0)]
        with m.Elif(enabled):
            with m.If(elig.any()):
                m.d.adio_nr += cnt_cmp.eq(cnt_cmp + 1)
            with m.If(mis.any()):
                m.d.adio_nr += cnt_mis.eq(cnt_mis + 1)
            m.d.adio_nr += self.run_lane.eq(self.run_lane | mis)
        m.d.adio_nr += [self.run_cmp_g.eq(gray(cnt_cmp)), self.run_mis_g.eq(gray(cnt_mis))]
        return m


class CmosXilinx7(Elaboratable):
    """CmosCore plus the Xilinx 7-series primitives and the two reset synchronisers; flat ports as
    docs/SPEC.md section 1 (`ports()` gives `verilog.convert` the port dict)."""

    def __init__(self, *, index0_channel=2, tx_1r1t_source="ch2_if_nonzero"):
        _check_params(index0_channel, tx_1r1t_source)
        self.index0_channel = index0_channel
        self.tx_1r1t_source = tx_1r1t_source
        s = Signal
        self.areset = s()
        self.mimo = s()
        self.radio_clk = s()
        self.radio_rst = s()
        self.rx_i0, self.rx_q0, self.rx_i1, self.rx_q1 = s(12), s(12), s(12), s(12)
        self.rx_stb = s()
        self.rx_frame_q = s(2)
        self.tx_i0, self.tx_q0, self.tx_i1, self.tx_q1 = s(12), s(12), s(12), s(12)
        self.tx_stb = s()
        self.rx_clk = s()
        self.rx_frame = s()
        self.rx_data = s(12)
        self.tx_clk = IOPort(1, name="tx_clk")
        self.tx_frame = IOPort(1, name="tx_frame")
        self.tx_data = IOPort(12, name="tx_data")
        self.pins_oe, self.pins_test, self.pins_level, self.pins_clear = s(), s(), s(), s()
        self.tx_pad = s(LANES)
        self.pins_oe_q = s()
        self.io_tog = s()
        self.run_lane = s(LANES)
        self.run_cmp_g = s(32)
        self.run_mis_g = s(32)

    def ports(self):
        I, O, IO = PortDirection.Input, PortDirection.Output, PortDirection.Inout
        return {
            "areset": (self.areset, I), "mimo": (self.mimo, I),
            "radio_clk": (self.radio_clk, O), "radio_rst": (self.radio_rst, O),
            "rx_i0": (self.rx_i0, O), "rx_q0": (self.rx_q0, O), "rx_i1": (self.rx_i1, O), "rx_q1": (self.rx_q1, O),
            "rx_stb": (self.rx_stb, O), "rx_frame_q": (self.rx_frame_q, O),
            "tx_i0": (self.tx_i0, I), "tx_q0": (self.tx_q0, I), "tx_i1": (self.tx_i1, I), "tx_q1": (self.tx_q1, I),
            "tx_stb": (self.tx_stb, O),
            "rx_clk": (self.rx_clk, I), "rx_frame": (self.rx_frame, I), "rx_data": (self.rx_data, I),
            "tx_clk": (self.tx_clk, IO), "tx_frame": (self.tx_frame, IO), "tx_data": (self.tx_data, IO),
            "pins_oe": (self.pins_oe, I), "pins_test": (self.pins_test, I), "pins_level": (self.pins_level, I),
            "pins_clear": (self.pins_clear, I),
            "tx_pad": (self.tx_pad, O), "pins_oe_q": (self.pins_oe_q, O), "io_tog": (self.io_tog, O),
            "run_lane": (self.run_lane, O), "run_cmp_g": (self.run_cmp_g, O), "run_mis_g": (self.run_mis_g, O),
        }

    @staticmethod
    def _rst_sync(m, name, clk, arst, out):
        """3-stage reset synchroniser: flops initialised to 1, set asynchronously by `arst`, released by `clk`."""
        cd = ClockDomain(name, async_reset=True, local=True)
        m.domains += cd
        m.d.comb += [cd.clk.eq(clk), cd.rst.eq(arst)]
        st = [Signal(init=1, name=f"{name}_{k}", attrs=_ASYNC) for k in range(3)]
        m.d[name] += [st[0].eq(0), st[1].eq(st[0]), st[2].eq(st[1])]
        m.d.comb += out.eq(st[2])

    def elaborate(self, platform):
        m = Module()
        io_clk = Signal()
        io_rst = Signal()
        m.submodules.bufg_io = Instance("BUFG", i_I=self.rx_clk, o_O=io_clk)
        self._rst_sync(m, "io_rs", io_clk, self.areset, io_rst)
        self._rst_sync(m, "radio_rs", self.radio_clk, self.areset, self.radio_rst)

        m.submodules.core = core = CmosCore(index0_channel=self.index0_channel, tx_1r1t_source=self.tx_1r1t_source)
        m.d.comb += [
            core.clk.eq(io_clk), core.rst.eq(io_rst),
            core.mimo.eq(self.mimo), core.pins_oe.eq(self.pins_oe), core.pins_test.eq(self.pins_test),
            core.pins_level.eq(self.pins_level), core.pins_clear.eq(self.pins_clear),
            core.tx_i0.eq(self.tx_i0), core.tx_q0.eq(self.tx_q0), core.tx_i1.eq(self.tx_i1), core.tx_q1.eq(self.tx_q1),
            self.rx_i0.eq(core.rx_i0), self.rx_q0.eq(core.rx_q0), self.rx_i1.eq(core.rx_i1), self.rx_q1.eq(core.rx_q1_out),
            self.rx_stb.eq(core.rx_stb), self.tx_stb.eq(core.tx_stb), self.rx_frame_q.eq(core.rx_frame_q),
            self.tx_pad.eq(core.pad), self.pins_oe_q.eq(core.pins_oe_q), self.io_tog.eq(core.io_tog),
            self.run_lane.eq(core.run_lane), self.run_cmp_g.eq(core.run_cmp_g), self.run_mis_g.eq(core.run_mis_g),
        ]

        m.submodules.bufgce_radio = Instance("BUFGCE", p_SIM_DEVICE="7SERIES",
                                             i_I=self.rx_clk, i_CE=core.radio_ce, o_O=self.radio_clk)

        def iddr(name, d, q1, q2):
            m.submodules[name] = Instance("IDDR", p_DDR_CLK_EDGE="SAME_EDGE", p_INIT_Q1=0, p_INIT_Q2=0,
                                          p_SRTYPE="SYNC", i_C=io_clk, i_CE=1, i_D=d, i_R=0, i_S=0,
                                          o_Q1=q1, o_Q2=q2)

        for n in range(12):
            iddr(f"iddr_d{n}", self.rx_data[n], core.rx_q1[n], core.rx_q2[n])
        iddr("iddr_frame", self.rx_frame, core.frame_q1, core.frame_q2)

        pads = [self.tx_data[n] for n in range(12)] + [self.tx_frame[0], self.tx_clk[0]]
        for n, pad in enumerate(pads):
            q = Signal(name=f"oddr_q{n}")
            m.submodules[f"oddr_{n}"] = Instance("ODDR", p_DDR_CLK_EDGE="SAME_EDGE", p_INIT=0, p_SRTYPE="SYNC",
                                                 i_C=io_clk, i_CE=1, i_D1=core.od1[n], i_D2=core.od2[n],
                                                 i_R=0, i_S=0, o_Q=q)
            m.submodules[f"iobuf_{n}"] = Instance("IOBUF", io_IO=pad, i_I=q, i_T=core.tri, o_O=core.pad[n])
        return m


FLAT_PORTS = ["areset", "mimo", "radio_clk", "radio_rst", "rx_i0", "rx_q0", "rx_i1", "rx_q1", "rx_stb", "rx_frame_q",
              "tx_i0", "tx_q0", "tx_i1", "tx_q1", "tx_stb", "rx_clk", "rx_frame", "rx_data", "tx_clk", "tx_frame",
              "tx_data", "pins_oe", "pins_test", "pins_level", "pins_clear", "tx_pad", "pins_oe_q", "io_tog",
              "run_lane", "run_cmp_g", "run_mis_g"]


CORE_PORTS = ["clk", "rst", "mimo", "rx_q1", "rx_q2", "frame_q1", "frame_q2", "radio_ce", "rx_i0", "rx_q0", "rx_i1",
              "rx_q1_out", "rx_stb", "rx_frame_q", "tx_stb", "tx_i0", "tx_q0", "tx_i1", "tx_q1", "od1", "od2", "tri",
              "pad", "pins_oe", "pins_test", "pins_level", "pins_clear", "pins_oe_q", "io_tog", "run_lane",
              "run_cmp_g", "run_mis_g"]


# ---------------------------------------------------------------------------------------------- wiring component

def sample_layout():
    """One sample time: both chip channels, signed 12-bit I and Q. In one-channel mode both carry the same sample."""
    return data.StructLayout({"ch1_i": signed(12), "ch1_q": signed(12), "ch2_i": signed(12), "ch2_q": signed(12)})


class PinGuardSignature(wiring.Signature):
    """Pin guard controls and readbacks (docs/SPEC.md section 6). Controls are asynchronous to the data clock
    (synchronised inside); `cmp_gray`/`mis_gray` are Gray-coded counters for a reader in another clock domain."""

    def __init__(self):
        super().__init__({
            "oe": In(1), "test": In(1), "level": In(1), "clear": In(1),
            "pad": Out(LANES), "oe_q": Out(1), "io_tog": Out(1), "lanes": Out(LANES),
            "cmp_gray": Out(32), "mis_gray": Out(32),
        })


class Ad9361Cmos(wiring.Component):
    """The CMOS port as a component, built on CmosXilinx7 (Xilinx 7-series).

    Members:
      `rx_clk`, `rx_frame`, `rx_data` (12)  In: from the platform's input buffers (BUFG and IDDRs are inside).
      `two_channel`  In, asynchronous: 0 = 1R1T, 1 = 2R2T (two data-clock periods of synchroniser latency).
      `areset`       In: asynchronous reset, active high.
      `rx`           Out: stream of sample_layout() in the radio domain, `always_ready`; valid = rx_stb, which is 1 on
                     every radio clock once out of reset (the radio clock is gated to one pulse per sample time). No
                     back-pressure.
      `tx`           In: stream of sample_layout(), `always_valid`: the producer keeps a sample on the payload at all
                     times (zeros when idle); ready = tx_stb marks the radio clocks at which it is taken.
      `guard`        PinGuardSignature: the transmit pads stay high-impedance until `oe` is set while a data clock runs.
    The transmit pads `tx_clk` (FB_CLK), `tx_frame`, `tx_data` (12) are `IOPort`s given at construction: they are
    bidirectional so the pin guard can read them back.

    Clocks: the component drives domain `radio_domain` (default "radio") with its gated clock and reset; the radio
    logic runs in it, one clock per sample time (DATA_CLK in 1R1T, DATA_CLK / 2 in 2R2T). The radio reset asserts with
    `areset` and releases on the third radio-clock edge after it. When the AD9361 stops DATA_CLK the radio domain stops
    with it (no clock, no reset release); watch `guard.io_tog` from another clock to see that.
    `tx_1r1t_source` chooses the one-channel transmit sample (default "ch2_if_nonzero": chip channel 2's sample when
    it is non-zero, else channel 1's; also "ch1_if_nonzero", "ch1", "ch2").
    """

    def __init__(self, tx_clk, tx_frame, tx_data, *, radio_domain="radio", tx_1r1t_source="ch2_if_nonzero"):
        _check_params(2, tx_1r1t_source)
        self.tx_1r1t_source = tx_1r1t_source
        self._tx_ports = (tx_clk, tx_frame, tx_data)
        self.radio_domain = radio_domain
        super().__init__({
            "rx_clk": In(1), "rx_frame": In(1), "rx_data": In(12),
            "two_channel": In(1), "areset": In(1),
            "rx": Out(stream.Signature(sample_layout(), always_ready=True)),
            "tx": In(stream.Signature(sample_layout(), always_valid=True)),
            "guard": Out(PinGuardSignature()),
        })

    def elaborate(self, platform):
        m = Module()
        m.submodules.phy = phy = CmosXilinx7(tx_1r1t_source=self.tx_1r1t_source)   # index 0 = chip channel 2
        phy.tx_clk, phy.tx_frame, phy.tx_data = self._tx_ports
        m.domains += ClockDomain(self.radio_domain)
        g = self.guard
        m.d.comb += [
            phy.rx_clk.eq(self.rx_clk), phy.rx_frame.eq(self.rx_frame), phy.rx_data.eq(self.rx_data),
            phy.mimo.eq(self.two_channel), phy.areset.eq(self.areset),
            ClockSignal(self.radio_domain).eq(phy.radio_clk), ResetSignal(self.radio_domain).eq(phy.radio_rst),
            self.rx.valid.eq(phy.rx_stb),
            self.rx.payload.ch1_i.eq(phy.rx_i1), self.rx.payload.ch1_q.eq(phy.rx_q1),
            self.rx.payload.ch2_i.eq(phy.rx_i0), self.rx.payload.ch2_q.eq(phy.rx_q0),
            phy.tx_i1.eq(self.tx.payload.ch1_i), phy.tx_q1.eq(self.tx.payload.ch1_q),
            phy.tx_i0.eq(self.tx.payload.ch2_i), phy.tx_q0.eq(self.tx.payload.ch2_q),
            self.tx.ready.eq(phy.tx_stb),
            phy.pins_oe.eq(g.oe), phy.pins_test.eq(g.test), phy.pins_level.eq(g.level), phy.pins_clear.eq(g.clear),
            g.pad.eq(phy.tx_pad), g.oe_q.eq(phy.pins_oe_q), g.io_tog.eq(phy.io_tog), g.lanes.eq(phy.run_lane),
            g.cmp_gray.eq(phy.run_cmp_g), g.mis_gray.eq(phy.run_mis_g),
        ]
        return m


def generate(path, name="ad9361_cmos", core_path=None, core_name="ad9361_cmos_core", *, index0_channel=2,
             tx_1r1t_source="ch2_if_nonzero"):
    """Write CmosXilinx7 as Verilog module `name`; with `core_path`, also CmosCore as `core_name`. No source-location
    attributes, so the text depends only on the design, the parameters and the tool versions."""
    kw = dict(index0_channel=index0_channel, tx_1r1t_source=tx_1r1t_source)
    top = CmosXilinx7(**kw)
    with open(path, "w") as f:
        f.write(verilog.convert(top, name=name, ports=top.ports(), emit_src=False))
    if core_path is not None:
        core = CmosCore(**kw)
        with open(core_path, "w") as f:
            f.write(verilog.convert(core, name=core_name, ports=core.ports(), emit_src=False))
    return path


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description="Write the AD9361 CMOS data-port interface as Verilog")
    ap.add_argument("out")
    ap.add_argument("--name", default="ad9361_cmos")
    ap.add_argument("--core", help="also write the primitive-free core here")
    ap.add_argument("--index0-channel", type=int, choices=(1, 2), default=2,
                    help="AD9361 channel carried by the index-0 ports (default 2)")
    ap.add_argument("--tx-1r1t-source", choices=TX_1R1T_SOURCES, default="ch2_if_nonzero",
                    help="one-channel transmit sample (default ch2_if_nonzero)")
    a = ap.parse_args(argv)
    generate(a.out, a.name, a.core, index0_channel=a.index0_channel, tx_1r1t_source=a.tx_1r1t_source)


if __name__ == "__main__":
    main()
