# SPDX-License-Identifier: MIT
"""AD9361 (and AD9363/AD9364) LVDS data-port interface: dual port, full duplex, DDR, two channels (2R2T), for Xilinx
7-series FPGAs.

Receive on the six RX_D pairs plus RX_FRAME, captured by ISERDESE2 (8 bits per lane per sample period) behind a
per-lane IDELAYE2; transmit on the six TX_D pairs plus TX_FRAME and FB_CLK through OSERDESE2 and ODELAYE2. One
sample period is 8 DDR bits = 4 DATA_CLK periods and carries one 12-bit complex sample of each channel, in the
order ch1 I MSBs, ch1 Q MSBs, ch1 I LSBs, ch1 Q LSBs, ch2 I MSBs, ch2 Q MSBs, ch2 I LSBs, ch2 Q LSBs. The block
finds the frame boundary itself (BITSLIP until RX_FRAME reads 1111 0000) and includes a checker for data-port
loopback and for the chip's receive PRBS, so that the host can calibrate the delay taps. Behaviour: docs/LVDS.md.

Layers:
  LvdsCore     every register of the block, no primitives (docs/LVDS.md section 8), on two clock ports: `clk_sdr`
               (the BUFR output: SERDES parallel side and the "sdr" registers) and `clk_radio` (the BUFG copy of
               it: the "radio" registers, plus the falling-edge hand-over copy of docs/LVDS.md section 4.2).
  LvdsXilinx7  LvdsCore plus the 7-series primitives and the two reset synchronisers, with flat Verilog-style
               ports (`generate()` writes it).
  Ad9361Lvds   LvdsXilinx7 as an `amaranth.lib.wiring.Component` with `amaranth.lib.stream` sample interfaces.

Board parameters (docs/LVDS.md section 9), with defaults taken from the board the block was first built for:
  chain_a_channel  which AD9361 channel the "chain A" ports carry (`rx_ia/rx_qa`, the transmit input
                   `tx_i/tx_q`, checker counter `chk_bad_a`): 2 (default; chain B is then channel 1) or 1.
  taps             power-up delay taps (receive, transmit data/frame, transmit clock); default (8, 14, 1).
  iodelay_group    the IODELAY_GROUP attribute shared by the IDELAYCTRL and the delay elements.
  sync_wait        sdr clocks between reset release and the first frame search (default 64; formal checks use a
                   small value so that the search falls inside their bound).
"""

import argparse

from amaranth.back import verilog
from amaranth.hdl import (Cat, ClockDomain, ClockSignal, Const, Elaboratable, Instance, IOPort, Module, Mux,
                          ResetSignal, Signal, signed)
from amaranth.hdl._ir import PortDirection
from amaranth.lib import data, stream, wiring
from amaranth.lib.wiring import In, Out

from .cmos import sample_layout


FRAME_PATTERN = 0xF0          # RX_FRAME byte, Q8..Q1: channel-1 half high first
SYNC_WAIT = 64
CHK_OFF, CHK_LOOP, CHK_BIST = 0, 1, 2
PRBS_TAPS = (23, 22, 21, 16)
TAP_DEFAULTS = (8, 14, 1)     # (IDELAY rx, ODELAY tx data/frame, ODELAY FB_CLK)
RAIL_THR_DEFAULT = 2047
RX_LATENCY = 2
TX_LATENCY = 3
IODELAY_GROUP = "ad9361_lvds"
TX_LANES = 8                  # tx_pad: [5:0] TX_D, [6] TX_FRAME, [7] FB_CLK
RX_LANES = 7                  # rx_pad: [5:0] RX_D, [6] RX_FRAME

_ASYNC = {"ASYNC_REG": "TRUE"}


def _check_params(chain_a_channel, taps=TAP_DEFAULTS, sync_wait=SYNC_WAIT):
    if chain_a_channel not in (1, 2):
        raise ValueError(f"chain_a_channel must be 1 or 2, not {chain_a_channel!r}")
    taps = tuple(taps)
    if len(taps) != 3 or not all(isinstance(t, int) and 0 <= t <= 31 for t in taps):
        raise ValueError(f"taps must be three integers 0..31, not {taps!r}")
    if not isinstance(sync_wait, int) or sync_wait < 1:
        raise ValueError(f"sync_wait must be a positive integer, not {sync_wait!r}")


def prbs_next(w):
    """The transmit generator and loop checker's rule: x^24 + x^23 + x^22 + x^17 + 1, shifting left."""
    return ((w << 1) | (((w >> 23) ^ (w >> 22) ^ (w >> 21) ^ (w >> 16)) & 1)) & 0xFFFFFF


def _prbs_next_hw(w):
    fb = w[23] ^ w[22] ^ w[21] ^ w[16]
    return Cat(fb, w[:23])


FLAT_PORTS = ["areset", "ctl_rst", "clk100", "radio_clk", "rx_ia", "rx_qa", "rx_ib", "rx_qb", "rx_stb", "rail_a",
              "rail_b", "rx_aligned", "frame_errs", "align_changes", "slips", "chk_n", "chk_bad_a", "chk_bad_b",
              "tx_i", "tx_q", "ctl", "rail_thr", "delay_ld", "tap_rx", "tap_txd", "tap_txc", "tx_out_en",
              "pins_test", "pins_level", "tx_pad", "rx_pad", "clk_tog", "pll_locked", "dly_rdy", "rx_clk_p",
              "rx_clk_n", "rx_frame_p", "rx_frame_n", "rx_d_p", "rx_d_n", "tx_clk_p", "tx_clk_n", "tx_frame_p",
              "tx_frame_n", "tx_d_p", "tx_d_n"]

CORE_PORTS = [
    ("clk_sdr", "i", 1), ("rst_sdr", "i", 1), ("clk_radio", "i", 1), ("rst_radio", "i", 1),
    ("des_d", "i", 48), ("des_f", "i", 8),
    ("bitslip", "o", 1), ("od", "o", 48), ("of", "o", 8), ("oc", "o", 8), ("tristate", "o", 1),
    ("rx_ia", "o", 12), ("rx_qa", "o", 12), ("rx_ib", "o", 12), ("rx_qb", "o", 12), ("rx_stb", "o", 1),
    ("rail_a", "o", 1), ("rail_b", "o", 1), ("rx_aligned", "o", 1), ("frame_errs", "o", 32),
    ("align_changes", "o", 32), ("slips", "o", 32), ("chk_n", "o", 32), ("chk_bad_a", "o", 32),
    ("chk_bad_b", "o", 32), ("clk_tog", "o", 1),
    ("tx_i", "i", 12), ("tx_q", "i", 12),
    ("ctl", "i", 4), ("rail_thr", "i", 12), ("tx_out_en", "i", 1), ("pins_test", "i", 1), ("pins_level", "i", 1),
]

_SIGNED = {"rx_ia", "rx_qa", "rx_ib", "rx_qb", "tx_i", "tx_q"}


class LvdsCore(Elaboratable):
    """All registers of the LVDS port, primitive-free (docs/LVDS.md section 8). Attributes are named as CORE_PORTS;
    `ports()` gives `verilog.convert` the port dict."""

    def __init__(self, sync_wait=SYNC_WAIT, *, chain_a_channel=2):
        _check_params(chain_a_channel, sync_wait=sync_wait)
        self.sync_wait = sync_wait
        self.chain_a_channel = chain_a_channel
        self._prbs_init = 1      # loop generator start word; tests move it to reach rare words (all-ones) quickly
        for name, _, width in CORE_PORTS:
            # samples are two's complement; the bits are the same either way
            shape = signed(width) if name in _SIGNED else width
            setattr(self, name, Signal(shape, name=name))

    def ports(self):
        return {n: (getattr(self, n), PortDirection.Input if d == "i" else PortDirection.Output)
                for n, d, _ in CORE_PORTS}

    def elaborate(self, platform):
        m = Module()
        sdr = ClockDomain("lv_sdr", local=True)
        radio = ClockDomain("lv_radio", local=True)
        radio_neg = ClockDomain("lv_radio_neg", clk_edge="neg", local=True)
        radio_nr = ClockDomain("lv_radio_nr", reset_less=True, local=True)
        m.domains += [sdr, radio, radio_neg, radio_nr]
        m.d.comb += [sdr.clk.eq(self.clk_sdr), sdr.rst.eq(self.rst_sdr),
                     radio.clk.eq(self.clk_radio), radio.rst.eq(self.rst_radio),
                     radio_neg.clk.eq(self.clk_radio), radio_neg.rst.eq(self.rst_radio),
                     radio_nr.clk.eq(self.clk_radio)]

        # ---- synchronisers (8.2) ---------------------------------------------------------------------------------
        ctl_s1 = Signal(4, name="ctl_s1", attrs=_ASYNC)
        ctl_s2 = Signal(4, name="ctl_s2", attrs=_ASYNC)
        thr_s1 = Signal(12, name="rail_thr_s1", init=RAIL_THR_DEFAULT, attrs=_ASYNC)
        thr_s2 = Signal(12, name="rail_thr_s2", init=RAIL_THR_DEFAULT, attrs=_ASYNC)
        m.d.lv_radio_nr += [ctl_s1.eq(self.ctl), ctl_s2.eq(ctl_s1), thr_s1.eq(self.rail_thr), thr_s2.eq(thr_s1)]
        pg_s1 = Signal(2, name="pg_s1", attrs=_ASYNC)      # [0] test, [1] level
        pg_s2 = Signal(2, name="pg_s2", attrs=_ASYNC)
        m.d.lv_sdr += [pg_s1.eq(Cat(self.pins_test, self.pins_level)), pg_s2.eq(pg_s1)]
        mode = ctl_s2[0:2]
        mirror = ctl_s2[2]
        clr = ctl_s2[3]
        thr = thr_s2
        test = pg_s2[0]
        level = pg_s2[1]

        m.d.lv_radio_nr += self.clk_tog.eq(~self.clk_tog)

        # ---- frame search (5) ------------------------------------------------------------------------------------
        sw = self.sync_wait
        wait = Signal(range(sw + 1), name="sync_wait_cnt")
        run = Signal(name="run")
        with m.If(wait != sw):
            m.d.lv_sdr += wait.eq(wait + 1)
        with m.Else():
            m.d.lv_sdr += run.eq(1)

        al = Signal(name="al")
        slip = Signal(name="slip")
        slip_wait = Signal(range(5), name="slip_wait")
        is_al = Signal(name="is_al")
        m.d.comb += [is_al.eq(self.des_f == FRAME_PATTERN), self.bitslip.eq(slip)]
        with m.FSM(domain="lv_sdr", name="search"):
            with m.State("IDLE"):
                m.d.lv_sdr += [slip.eq(0), al.eq(0)]
                with m.If(run):
                    m.next = "SEARCH"
            with m.State("SEARCH"):
                with m.If(is_al):
                    m.d.lv_sdr += [al.eq(1), slip.eq(0)]
                    m.next = "SYNC"
                with m.Else():
                    m.d.lv_sdr += [al.eq(0), slip.eq(1), slip_wait.eq(0)]
                    m.next = "SLIP"
            with m.State("SLIP"):
                m.d.lv_sdr += [slip.eq(0), slip_wait.eq(slip_wait + 1)]
                with m.If(slip_wait == 3):
                    m.next = "SEARCH"
            with m.State("SYNC"):
                with m.If(~is_al):
                    m.d.lv_sdr += al.eq(0)
                    m.next = "SEARCH"

        # ---- receive: word assembly (4.1) ------------------------------------------------------------------------
        def word(bitpos):
            """12-bit word: bit k (0..5) from lane k's byte bit `bitpos[1]`, bit 6+k from byte bit `bitpos[0]`."""
            hi, lo = bitpos
            return Cat(*[self.des_d[8 * k + lo] for k in range(6)], *[self.des_d[8 * k + hi] for k in range(6)])

        I1s = Signal(12, name="I1s"); Q1s = Signal(12, name="Q1s")
        I2s = Signal(12, name="I2s"); Q2s = Signal(12, name="Q2s")
        bad_s = Signal(name="bad_s"); slip_s = Signal(name="slip_s"); al_s = Signal(name="al_s")
        live_s = Signal(name="live_s")
        m.d.lv_sdr += [I1s.eq(word((7, 5))), Q1s.eq(word((6, 4))), I2s.eq(word((3, 1))), Q2s.eq(word((2, 0))),
                       bad_s.eq(run & (self.des_f != FRAME_PATTERN)), slip_s.eq(slip), al_s.eq(al), live_s.eq(1)]

        # ---- falling-edge copy (4.2) -----------------------------------------------------------------------------
        I1r = Signal(12, name="I1r"); Q1r = Signal(12, name="Q1r")
        I2r = Signal(12, name="I2r"); Q2r = Signal(12, name="Q2r")
        bad_r = Signal(name="bad_r"); slip_r = Signal(name="slip_r"); al_r = Signal(name="al_r")
        live_r = Signal(name="live_r")
        m.d.lv_radio_neg += [I1r.eq(I1s), Q1r.eq(Q1s), I2r.eq(I2s), Q2r.eq(Q2s),
                             bad_r.eq(bad_s), slip_r.eq(slip_s), al_r.eq(al_s), live_r.eq(live_s)]

        # chain A / chain B as the parameter maps them onto the chip's channels
        if self.chain_a_channel == 2:
            Iar, Qar, Ibr, Qbr = I2r, Q2r, I1r, Q1r
        else:
            Iar, Qar, Ibr, Qbr = I1r, Q1r, I2r, Q2r

        # ---- outputs (4.3) and counters (5.3, 5.4) ---------------------------------------------------------------
        def mag(x):
            return Mux(x[11], -x, x)[:12]

        def railed(i, q):
            return (mag(i) >= thr) | (mag(q) >= thr)

        m.d.lv_radio += [self.rx_ia.eq(Iar), self.rx_qa.eq(Qar), self.rx_ib.eq(Ibr), self.rx_qb.eq(Qbr),
                         self.rx_stb.eq(live_r), self.rx_aligned.eq(al_r),
                         self.rail_a.eq(railed(Iar, Qar)), self.rail_b.eq(railed(Ibr, Qbr))]
        al_prev = Signal(name="al_prev")
        m.d.lv_radio += al_prev.eq(al_r)
        with m.If(bad_r):
            m.d.lv_radio += self.frame_errs.eq(self.frame_errs + 1)
        with m.If(al_r != al_prev):
            m.d.lv_radio += self.align_changes.eq(self.align_changes + 1)
        with m.If(slip_r):
            m.d.lv_radio += self.slips.eq(self.slips + 1)

        # ---- transmit (6) ----------------------------------------------------------------------------------------
        gen = Signal(24, name="gen", init=self._prbs_init)
        is_loop = Signal(name="is_loop")
        m.d.comb += is_loop.eq(mode == CHK_LOOP)
        src2 = Signal(24, name="src2")
        m.d.comb += src2.eq(Mux(is_loop, gen, Cat(self.tx_i, self.tx_q)))
        T2 = Signal(24, name="T2"); T1 = Signal(24, name="T1")      # channel 2 and channel 1 words
        Ta, Tb = (T2, T1) if self.chain_a_channel == 2 else (T1, T2)
        m.d.lv_radio += [Ta.eq(src2), Tb.eq(Mux(is_loop | mirror, ~src2, 0))]
        with m.If(is_loop):
            m.d.lv_radio += gen.eq(_prbs_next_hw(gen))
        T2s = Signal(24, name="T2s"); T1s = Signal(24, name="T1s")
        m.d.lv_sdr += [T2s.eq(T2), T1s.eq(T1)]

        I2, Q2 = T2s[0:12], T2s[12:24]
        I1, Q1 = T1s[0:12], T1s[12:24]
        lanes = []
        for k in range(6):
            lanes.append(Cat(I1[6 + k], Q1[6 + k], I1[k], Q1[k], I2[6 + k], Q2[6 + k], I2[k], Q2[k]))
        norm_od = Cat(*lanes)
        with m.If(test):
            m.d.lv_sdr += [self.od.eq(level.replicate(48)), self.of.eq(level.replicate(8)),
                           self.oc.eq(level.replicate(8))]
        with m.Else():
            m.d.lv_sdr += [self.od.eq(norm_od), self.of.eq(Const(0b00001111, 8)), self.oc.eq(Const(0b01010101, 8))]

        m.d.comb += self.tristate.eq(~self.tx_out_en)

        # ---- checker (7) -----------------------------------------------------------------------------------------
        wa = Signal(24, name="wa"); wb = Signal(24, name="wb")
        m.d.comb += [wa.eq(Cat(Iar, Qar)), wb.eq(~Cat(Ibr, Qbr))]
        pa = Signal(24, name="pa"); pb = Signal(24, name="pb")
        m.d.lv_radio += [pa.eq(wa), pb.eq(wb)]

        def bitrev8(x):
            return Cat(*[x[7 - j] for j in range(8)])

        ok_a = Signal(name="ok_a"); ok_b = Signal(name="ok_b")
        with m.If(is_loop):
            m.d.comb += [ok_a.eq((wa == _prbs_next_hw(pa)) & (wa != 0)),
                         ok_b.eq((wb == _prbs_next_hw(pb)) & (wb != 0))]   # wb is re-inverted: the
                         # sequence itself, whose stuck word is 0 as on chain A (it passes all-ones once a period)
        with m.Else():
            m.d.comb += [ok_a.eq((Iar[0:8] == bitrev8(Qar[0:8])) & (Cat(Iar, Qar) != 0)),
                         ok_b.eq((Ibr[0:8] == bitrev8(Qbr[0:8])) & (Cat(Ibr, Qbr) != 0))]

        mode_d = Signal(2, name="mode_d"); clr_d = Signal(name="clr_d")
        m.d.lv_radio += [mode_d.eq(mode), clr_d.eq(clr)]
        clear = Signal(name="chk_clear")
        m.d.comb += clear.eq((mode != mode_d) | (clr != clr_d))
        primed = Signal(name="primed")
        with m.If(clear):
            m.d.lv_radio += [self.chk_n.eq(0), self.chk_bad_a.eq(0), self.chk_bad_b.eq(0), primed.eq(0)]
        with m.Elif((mode != CHK_OFF) & live_r):
            m.d.lv_radio += primed.eq(1)
            with m.If(primed | ~is_loop):
                m.d.lv_radio += [self.chk_n.eq(self.chk_n + 1),
                                 self.chk_bad_a.eq(self.chk_bad_a + ~ok_a),
                                 self.chk_bad_b.eq(self.chk_bad_b + ~ok_b)]
        return m


class LvdsXilinx7(Elaboratable):
    """LvdsCore plus the 7-series primitives and the two reset synchronisers; flat ports as FLAT_PORTS
    (docs/LVDS.md section 1). `ports()` gives `verilog.convert` the port dict.

    With `radio_rst_port=True` the radio-domain reset (the radio reset synchroniser's output) is also available as
    the output `radio_rst` (not one of FLAT_PORTS; Ad9361Lvds uses it to drive its radio domain's reset)."""

    def __init__(self, taps=TAP_DEFAULTS, sync_wait=SYNC_WAIT, *, chain_a_channel=2, iodelay_group=IODELAY_GROUP,
                 radio_rst_port=False):
        _check_params(chain_a_channel, taps, sync_wait)
        self.taps = tuple(taps)
        self.sync_wait = sync_wait
        self.chain_a_channel = chain_a_channel
        self.iodelay_group = iodelay_group
        s = Signal
        self.areset, self.ctl_rst, self.clk100 = s(name="areset"), s(name="ctl_rst"), s(name="clk100")
        self.radio_clk = s(name="radio_clk")
        self.radio_rst = s(name="radio_rst") if radio_rst_port else None
        self.rx_ia, self.rx_qa, self.rx_ib, self.rx_qb = s(12), s(12), s(12), s(12)
        self.rx_stb, self.rail_a, self.rail_b, self.rx_aligned = s(), s(), s(), s()
        self.frame_errs, self.align_changes, self.slips = s(32), s(32), s(32)
        self.chk_n, self.chk_bad_a, self.chk_bad_b = s(32), s(32), s(32)
        self.tx_i, self.tx_q = s(12), s(12)
        self.ctl = s(4)
        self.rail_thr = s(12)
        self.delay_ld = s()
        self.tap_rx, self.tap_txd, self.tap_txc = s(5), s(5), s(5)
        self.tx_out_en, self.pins_test, self.pins_level = s(), s(), s()
        self.tx_pad = s(TX_LANES)
        self.rx_pad = s(RX_LANES)
        self.clk_tog, self.pll_locked, self.dly_rdy = s(), s(), s()
        self.rx_clk_p, self.rx_clk_n = s(), s()
        self.rx_frame_p, self.rx_frame_n = s(), s()
        self.rx_d_p, self.rx_d_n = s(6), s(6)
        self.tx_clk_p = IOPort(1, name="tx_clk_p")
        self.tx_clk_n = IOPort(1, name="tx_clk_n")
        self.tx_frame_p = IOPort(1, name="tx_frame_p")
        self.tx_frame_n = IOPort(1, name="tx_frame_n")
        self.tx_d_p = IOPort(6, name="tx_d_p")
        self.tx_d_n = IOPort(6, name="tx_d_n")

    _INOUT = {"tx_clk_p", "tx_clk_n", "tx_frame_p", "tx_frame_n", "tx_d_p", "tx_d_n"}
    _OUT = {"radio_clk", "radio_rst", "rx_ia", "rx_qa", "rx_ib", "rx_qb", "rx_stb", "rail_a", "rail_b", "rx_aligned",
            "frame_errs", "align_changes", "slips", "chk_n", "chk_bad_a", "chk_bad_b", "tx_pad", "rx_pad", "clk_tog",
            "pll_locked", "dly_rdy"}

    def ports(self):
        I, O, IO = PortDirection.Input, PortDirection.Output, PortDirection.Inout
        names = FLAT_PORTS + (["radio_rst"] if self.radio_rst is not None else [])
        return {n: (getattr(self, n), IO if n in self._INOUT else O if n in self._OUT else I) for n in names}

    @staticmethod
    def _rst_sync(m, name, clk, arst, out):
        """Two flops initialised to 1, set asynchronously by `arst`, shifting in 0 on `clk`."""
        cd = ClockDomain(name, async_reset=True, local=True)
        m.domains += cd
        m.d.comb += [cd.clk.eq(clk), cd.rst.eq(arst)]
        st = [Signal(init=1, name=f"{name}_stage{k}", attrs=_ASYNC) for k in range(2)]
        m.d[name] += [st[0].eq(0), st[1].eq(st[0])]
        m.d.comb += out.eq(st[1])

    def elaborate(self, platform):
        m = Module()
        tap_rx0, tap_txd0, tap_txc0 = self.taps
        group = self.iodelay_group

        # ---- clocks (2) ------------------------------------------------------------------------------------------
        clk_in = Signal(name="data_clk")
        clk_io = Signal(name="clk_io")
        clk_sdr = Signal(name="clk_sdr")
        m.submodules.ibufds_clk = Instance("IBUFDS", p_DIFF_TERM="TRUE",
                                           i_I=self.rx_clk_p, i_IB=self.rx_clk_n, o_O=clk_in)
        m.submodules.bufio_clk = Instance("BUFIO", i_I=clk_in, o_O=clk_io)
        m.submodules.bufr_sdr = Instance("BUFR", p_BUFR_DIVIDE="4", p_SIM_DEVICE="7SERIES",
                                         i_I=clk_in, i_CE=1, i_CLR=0, o_O=clk_sdr)
        m.submodules.bufg_radio = Instance("BUFG", i_I=clk_sdr, o_O=self.radio_clk)

        pll_fb = Signal(name="pll_fb")
        pll_out = Signal(name="pll_clk200")
        ref200 = Signal(name="ref200")
        m.submodules.pll_ref200 = Instance("PLLE2_BASE", p_CLKIN1_PERIOD=10.0, p_CLKFBOUT_MULT=10, p_DIVCLK_DIVIDE=1,
                                           p_CLKOUT0_DIVIDE=5,
                                           i_CLKIN1=self.clk100, i_CLKFBIN=pll_fb, i_PWRDWN=0, i_RST=0,
                                           o_CLKFBOUT=pll_fb, o_CLKOUT0=pll_out, o_LOCKED=self.pll_locked)
        m.submodules.bufg_ref200 = Instance("BUFG", i_I=pll_out, o_O=ref200)
        ctl_rst = Signal(name="idelayctrl_rst")
        m.d.comb += ctl_rst.eq(self.ctl_rst | ~self.pll_locked)
        m.submodules.idelayctrl = Instance("IDELAYCTRL", a_IODELAY_GROUP=group,
                                           i_REFCLK=ref200, i_RST=ctl_rst, o_RDY=self.dly_rdy)

        rst_sdr = Signal(name="rst_sdr")
        rst_radio = Signal(name="rst_radio")
        self._rst_sync(m, "rs_sdr", clk_sdr, self.areset, rst_sdr)
        self._rst_sync(m, "rs_radio", self.radio_clk, self.areset, rst_radio)
        if self.radio_rst is not None:
            m.d.comb += self.radio_rst.eq(rst_radio)

        # ---- core ------------------------------------------------------------------------------------------------
        m.submodules.core = core = LvdsCore(sync_wait=self.sync_wait, chain_a_channel=self.chain_a_channel)
        m.d.comb += [
            core.clk_sdr.eq(clk_sdr), core.rst_sdr.eq(rst_sdr),
            core.clk_radio.eq(self.radio_clk), core.rst_radio.eq(rst_radio),
            core.tx_i.eq(self.tx_i), core.tx_q.eq(self.tx_q), core.ctl.eq(self.ctl), core.rail_thr.eq(self.rail_thr),
            core.tx_out_en.eq(self.tx_out_en), core.pins_test.eq(self.pins_test), core.pins_level.eq(self.pins_level),
            self.rx_ia.eq(core.rx_ia), self.rx_qa.eq(core.rx_qa), self.rx_ib.eq(core.rx_ib), self.rx_qb.eq(core.rx_qb),
            self.rx_stb.eq(core.rx_stb), self.rail_a.eq(core.rail_a), self.rail_b.eq(core.rail_b),
            self.rx_aligned.eq(core.rx_aligned), self.frame_errs.eq(core.frame_errs),
            self.align_changes.eq(core.align_changes), self.slips.eq(core.slips), self.chk_n.eq(core.chk_n),
            self.chk_bad_a.eq(core.chk_bad_a), self.chk_bad_b.eq(core.chk_bad_b), self.clk_tog.eq(core.clk_tog),
        ]

        # ---- receive lanes (3) -----------------------------------------------------------------------------------
        rx_lanes = [(f"rxd{k}", self.rx_d_p[k], self.rx_d_n[k]) for k in range(6)]
        rx_lanes.append(("rxf", self.rx_frame_p, self.rx_frame_n))
        for n, (lane, p, nn) in enumerate(rx_lanes):
            buf = Signal(name=f"{lane}_ibuf")
            dly = Signal(name=f"{lane}_dly")
            q = Signal(8, name=f"{lane}_q")
            m.submodules[f"ibufds_{lane}"] = Instance("IBUFDS", p_DIFF_TERM="TRUE", i_I=p, i_IB=nn, o_O=buf)
            m.submodules[f"idelay_{lane}"] = Instance(
                "IDELAYE2", a_IODELAY_GROUP=group,
                p_CINVCTRL_SEL="FALSE", p_DELAY_SRC="IDATAIN", p_HIGH_PERFORMANCE_MODE="FALSE",
                p_IDELAY_TYPE="VAR_LOAD", p_IDELAY_VALUE=tap_rx0, p_PIPE_SEL="FALSE", p_REFCLK_FREQUENCY=200.0,
                p_SIGNAL_PATTERN="DATA",
                i_IDATAIN=buf, i_C=self.clk100, i_LD=self.delay_ld, i_CNTVALUEIN=self.tap_rx,
                i_CE=0, i_INC=0, i_CINVCTRL=0, i_LDPIPEEN=0, i_REGRST=0, i_DATAIN=0,
                o_DATAOUT=dly)
            m.submodules[f"iserdes_{lane}"] = Instance(
                "ISERDESE2",
                p_DATA_RATE="DDR", p_DATA_WIDTH=8, p_INTERFACE_TYPE="NETWORKING", p_IOBDELAY="BOTH",
                p_SERDES_MODE="MASTER", p_NUM_CE=1, p_OFB_USED="FALSE", p_DYN_CLKDIV_INV_EN="FALSE",
                p_DYN_CLK_INV_EN="FALSE",
                p_INIT_Q1=0, p_INIT_Q2=0, p_INIT_Q3=0, p_INIT_Q4=0,
                p_SRVAL_Q1=0, p_SRVAL_Q2=0, p_SRVAL_Q3=0, p_SRVAL_Q4=0,
                p_IS_CLKB_INVERTED=1,
                i_DDLY=dly, i_D=0, i_CLK=clk_io, i_CLKB=clk_io, i_CLKDIV=clk_sdr, i_RST=rst_sdr,
                i_BITSLIP=core.bitslip, i_CE1=1, i_CE2=1,
                i_CLKDIVP=0, i_OCLK=0, i_OCLKB=0, i_DYNCLKDIVSEL=0, i_DYNCLKSEL=0, i_OFB=0,
                i_SHIFTIN1=0, i_SHIFTIN2=0,
                o_O=self.rx_pad[n],
                o_Q1=q[0], o_Q2=q[1], o_Q3=q[2], o_Q4=q[3], o_Q5=q[4], o_Q6=q[5], o_Q7=q[6], o_Q8=q[7])
            if lane == "rxf":
                m.d.comb += core.des_f.eq(q)
            else:
                m.d.comb += core.des_d[8 * n:8 * n + 8].eq(q)

        # ---- transmit lanes (3) ----------------------------------------------------------------------------------
        tx_lanes = [(f"txd{k}", self.tx_d_p[k], self.tx_d_n[k], core.od[8 * k:8 * k + 8]) for k in range(6)]
        tx_lanes.append(("txf", self.tx_frame_p[0], self.tx_frame_n[0], core.of))
        tx_lanes.append(("txc", self.tx_clk_p[0], self.tx_clk_n[0], core.oc))
        for n, (lane, p, nn, d) in enumerate(tx_lanes):
            oq = Signal(name=f"{lane}_oq")
            tq = Signal(name=f"{lane}_tq")
            dly = Signal(name=f"{lane}_dly")
            m.submodules[f"oserdes_{lane}"] = Instance(
                "OSERDESE2",
                p_DATA_RATE_OQ="DDR", p_DATA_RATE_TQ="BUF", p_DATA_WIDTH=8, p_INIT_OQ=0, p_INIT_TQ=1,
                p_SRVAL_OQ=0, p_SRVAL_TQ=1, p_SERDES_MODE="MASTER", p_TBYTE_CTL="FALSE", p_TBYTE_SRC="FALSE",
                p_TRISTATE_WIDTH=1,
                i_CLK=clk_io, i_CLKDIV=clk_sdr,
                i_D1=d[0], i_D2=d[1], i_D3=d[2], i_D4=d[3], i_D5=d[4], i_D6=d[5], i_D7=d[6], i_D8=d[7],
                i_OCE=1, i_RST=rst_sdr, i_T1=core.tristate, i_T2=0, i_T3=0, i_T4=0, i_TBYTEIN=0, i_TCE=0,
                i_SHIFTIN1=0, i_SHIFTIN2=0,
                o_OQ=oq, o_TQ=tq)
            clock = lane == "txc"
            m.submodules[f"odelay_{lane}"] = Instance(
                "ODELAYE2", a_IODELAY_GROUP=group,
                p_CINVCTRL_SEL="FALSE", p_DELAY_SRC="ODATAIN", p_HIGH_PERFORMANCE_MODE="FALSE",
                p_ODELAY_TYPE="VAR_LOAD", p_ODELAY_VALUE=tap_txc0 if clock else tap_txd0, p_PIPE_SEL="FALSE",
                p_REFCLK_FREQUENCY=200.0, p_SIGNAL_PATTERN="CLOCK" if clock else "DATA",
                i_ODATAIN=oq, i_C=self.clk100, i_LD=self.delay_ld,
                i_CNTVALUEIN=self.tap_txc if clock else self.tap_txd,
                i_CE=0, i_INC=0, i_CINVCTRL=0, i_CLKIN=0, i_LDPIPEEN=0, i_REGRST=0,
                o_DATAOUT=dly)
            m.submodules[f"iobufds_{lane}"] = Instance("IOBUFDS", io_IO=p, io_IOB=nn, i_I=dly, i_T=tq,
                                                       o_O=self.tx_pad[n])
        return m


# ---------------------------------------------------------------------------------------------- wiring component

def tx_layout():
    """The one transmitted sample per sample time: signed 12-bit I and Q (sent on chain A's channel)."""
    return data.StructLayout({"i": signed(12), "q": signed(12)})


class LvdsStatusSignature(wiring.Signature):
    """Receive status in the radio domain: frame alignment, per-channel rail flags (|I| or |Q| >= the threshold, on
    the same clock as the sample) and the free-running frame counters (32-bit, wrapping, cleared by the port reset)."""

    def __init__(self):
        super().__init__({
            "aligned": Out(1), "rail_ch1": Out(1), "rail_ch2": Out(1),
            "frame_errs": Out(32), "align_changes": Out(32), "slips": Out(32),
        })


class LvdsCheckSignature(wiring.Signature):
    """The checker (docs/LVDS.md section 7). `mode`, `mirror`, `clear` and `rail_thr` are asynchronous (synchronised
    inside; any change of `mode` and any toggle of `clear` zeroes the counters; `rail_thr` defaults to 2047). `n`, `bad_ch1`, `bad_ch2` are
    radio-domain counters: samples checked and failures per chip channel."""

    def __init__(self):
        super().__init__({
            "mode": In(2), "mirror": In(1), "clear": In(1), "rail_thr": In(12, init=RAIL_THR_DEFAULT),
            "n": Out(32), "bad_ch1": Out(32), "bad_ch2": Out(32),
        })


class LvdsDelaySignature(wiring.Signature):
    """Delay-tap control in the reference domain (100 MHz): while `load` is 1 at a clock edge every delay element
    takes its tap. `ready` is the IDELAYCTRL's RDY, `pll_locked` the 200 MHz reference PLL's LOCKED."""

    def __init__(self):
        super().__init__({
            "load": In(1), "tap_rx": In(5), "tap_tx_data": In(5), "tap_tx_clk": In(5),
            "ready": Out(1), "pll_locked": Out(1),
        })


class LvdsPinGuardSignature(wiring.Signature):
    """Pin guard: `oe` enables the transmit outputs (combinational: high-impedance at once when it drops, clock or
    not); `test` makes every transmit lane drive `level` (needs DATA_CLK). `tx_pad` ([5:0] TX_D, [6] TX_FRAME, [7]
    FB_CLK) and `rx_pad` ([5:0] RX_D, [6] RX_FRAME, after the input delay) are asynchronous pad readbacks; `clk_tog`
    toggles on every radio clock, for a watcher in another clock domain."""

    def __init__(self):
        super().__init__({
            "oe": In(1), "test": In(1), "level": In(1),
            "tx_pad": Out(TX_LANES), "rx_pad": Out(RX_LANES), "clk_tog": Out(1),
        })


class Ad9361Lvds(wiring.Component):
    """The LVDS port as a component, built on LvdsXilinx7 (Xilinx 7-series).

    Members:
      `rx_clk_p/_n`, `rx_frame_p/_n`, `rx_d_p/_n` (6)  In: the receive pairs straight from the pins (the IBUFDS, delays
                     and deserialisers are inside).
      `areset`       In: asynchronous port reset, active high (taps survive it).
      `rx`           Out: stream of sample_layout() (both chip channels, same sampling instant) in the radio domain,
                     `always_ready`; valid = 1 on every radio clock from the second edge after reset release, aligned
                     or not (watch `status.aligned`).
      `tx`           In: stream of tx_layout(), `always_valid`, taken on every radio clock (ready is always 1): the
                     sample for chain A's channel. The other channel transmits 0, or the complement of this sample
                     while `check.mirror` is set.
      `status`, `check`, `delay`, `guard`: LvdsStatusSignature, LvdsCheckSignature, LvdsDelaySignature,
                     LvdsPinGuardSignature.
    The transmit pairs (FB_CLK, TX_FRAME, TX_D) are `IOPort`s given at construction: bidirectional, so the pin guard
    can read them back.

    Clocks: the component drives domain `radio_domain` (default "radio") with DATA_CLK / 4 (one clock per sample
    period) and the port's radio reset, which asserts with `areset` and releases on the second radio-clock edge after
    it. `ref_domain` (default "sync") must be a 100 MHz clock: it feeds the PLL that makes the 200 MHz delay
    reference and clocks the tap loads; its reset resets the IDELAYCTRL.
    """

    def __init__(self, tx_clk_p, tx_clk_n, tx_frame_p, tx_frame_n, tx_d_p, tx_d_n, *, radio_domain="radio",
                 ref_domain="sync", chain_a_channel=2, taps=TAP_DEFAULTS, iodelay_group=IODELAY_GROUP,
                 sync_wait=SYNC_WAIT):
        _check_params(chain_a_channel, taps, sync_wait)
        self._tx_ports = (tx_clk_p, tx_clk_n, tx_frame_p, tx_frame_n, tx_d_p, tx_d_n)
        self.radio_domain = radio_domain
        self.ref_domain = ref_domain
        self.chain_a_channel = chain_a_channel
        self.taps = tuple(taps)
        self.iodelay_group = iodelay_group
        self.sync_wait = sync_wait
        super().__init__({
            "rx_clk_p": In(1), "rx_clk_n": In(1), "rx_frame_p": In(1), "rx_frame_n": In(1),
            "rx_d_p": In(6), "rx_d_n": In(6), "areset": In(1),
            "rx": Out(stream.Signature(sample_layout(), always_ready=True)),
            "tx": In(stream.Signature(tx_layout(), always_valid=True)),
            "status": Out(LvdsStatusSignature()),
            "check": Out(LvdsCheckSignature()),
            "delay": Out(LvdsDelaySignature()),
            "guard": Out(LvdsPinGuardSignature()),
        })

    def elaborate(self, platform):
        m = Module()
        m.submodules.phy = phy = LvdsXilinx7(self.taps, self.sync_wait, chain_a_channel=self.chain_a_channel,
                                             iodelay_group=self.iodelay_group, radio_rst_port=True)
        (phy.tx_clk_p, phy.tx_clk_n, phy.tx_frame_p, phy.tx_frame_n, phy.tx_d_p, phy.tx_d_n) = self._tx_ports
        m.domains += ClockDomain(self.radio_domain)
        # chain A / chain B onto chip channels
        if self.chain_a_channel == 2:
            ch1 = (phy.rx_ib, phy.rx_qb, phy.rail_b, phy.chk_bad_b)
            ch2 = (phy.rx_ia, phy.rx_qa, phy.rail_a, phy.chk_bad_a)
        else:
            ch1 = (phy.rx_ia, phy.rx_qa, phy.rail_a, phy.chk_bad_a)
            ch2 = (phy.rx_ib, phy.rx_qb, phy.rail_b, phy.chk_bad_b)
        st, ck, dl, g = self.status, self.check, self.delay, self.guard
        m.d.comb += [
            phy.rx_clk_p.eq(self.rx_clk_p), phy.rx_clk_n.eq(self.rx_clk_n),
            phy.rx_frame_p.eq(self.rx_frame_p), phy.rx_frame_n.eq(self.rx_frame_n),
            phy.rx_d_p.eq(self.rx_d_p), phy.rx_d_n.eq(self.rx_d_n), phy.areset.eq(self.areset),
            ClockSignal(self.radio_domain).eq(phy.radio_clk), ResetSignal(self.radio_domain).eq(phy.radio_rst),
            phy.clk100.eq(ClockSignal(self.ref_domain)), phy.ctl_rst.eq(ResetSignal(self.ref_domain)),
            self.rx.valid.eq(phy.rx_stb),
            self.rx.payload.ch1_i.eq(ch1[0]), self.rx.payload.ch1_q.eq(ch1[1]),
            self.rx.payload.ch2_i.eq(ch2[0]), self.rx.payload.ch2_q.eq(ch2[1]),
            phy.tx_i.eq(self.tx.payload.i), phy.tx_q.eq(self.tx.payload.q), self.tx.ready.eq(1),
            st.aligned.eq(phy.rx_aligned), st.rail_ch1.eq(ch1[2]), st.rail_ch2.eq(ch2[2]),
            st.frame_errs.eq(phy.frame_errs), st.align_changes.eq(phy.align_changes), st.slips.eq(phy.slips),
            phy.ctl.eq(Cat(ck.mode, ck.mirror, ck.clear)), phy.rail_thr.eq(ck.rail_thr),
            ck.n.eq(phy.chk_n), ck.bad_ch1.eq(ch1[3]), ck.bad_ch2.eq(ch2[3]),
            phy.delay_ld.eq(dl.load), phy.tap_rx.eq(dl.tap_rx), phy.tap_txd.eq(dl.tap_tx_data),
            phy.tap_txc.eq(dl.tap_tx_clk), dl.ready.eq(phy.dly_rdy), dl.pll_locked.eq(phy.pll_locked),
            phy.tx_out_en.eq(g.oe), phy.pins_test.eq(g.test), phy.pins_level.eq(g.level),
            g.tx_pad.eq(phy.tx_pad), g.rx_pad.eq(phy.rx_pad), g.clk_tog.eq(phy.clk_tog),
        ]
        return m


def generate(path, name="ad9361_lvds", core_path=None, core_name="ad9361_lvds_core", *, sync_wait=SYNC_WAIT,
             taps=TAP_DEFAULTS, chain_a_channel=2, iodelay_group=IODELAY_GROUP):
    """Write LvdsXilinx7 as Verilog module `name`; with `core_path`, also LvdsCore as `core_name`. No source-location
    attributes, so the text depends only on the design, the parameters and the tool versions."""
    top = LvdsXilinx7(taps, sync_wait, chain_a_channel=chain_a_channel, iodelay_group=iodelay_group)
    with open(path, "w") as f:
        f.write(verilog.convert(top, name=name, ports=top.ports(), emit_src=False))
    if core_path is not None:
        core = LvdsCore(sync_wait, chain_a_channel=chain_a_channel)
        with open(core_path, "w") as f:
            f.write(verilog.convert(core, name=core_name, ports=core.ports(), emit_src=False))
    return path


def main(argv=None):
    ap = argparse.ArgumentParser(description="Write the AD9361 LVDS data-port interface as Verilog")
    ap.add_argument("out")
    ap.add_argument("--name", default="ad9361_lvds")
    ap.add_argument("--core", help="also write the primitive-free core here")
    ap.add_argument("--core-name", default="ad9361_lvds_core")
    ap.add_argument("--sync-wait", type=int, default=SYNC_WAIT, help="frame-search start wait (default 64)")
    ap.add_argument("--chain-a-channel", type=int, choices=(1, 2), default=2,
                    help="AD9361 channel carried by the chain-A ports (default 2)")
    ap.add_argument("--taps", default=",".join(map(str, TAP_DEFAULTS)),
                    help="power-up taps rx,tx_data,tx_clk (default 8,14,1)")
    ap.add_argument("--iodelay-group", default=IODELAY_GROUP)
    a = ap.parse_args(argv)
    taps = tuple(int(t) for t in a.taps.split(","))
    generate(a.out, a.name, a.core, a.core_name, sync_wait=a.sync_wait, taps=taps,
             chain_a_channel=a.chain_a_channel, iodelay_group=a.iodelay_group)


if __name__ == "__main__":
    main()
