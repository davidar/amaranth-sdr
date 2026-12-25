# SPDX-License-Identifier: MIT
"""Automatic transmit/receive (ATR) control of a two-chain radio front end's GPIO.

  GpioAtr  the front-end byte of each chain (switches, amplifier enables, LEDs) from four state registers (idle, RX,
           TX, full duplex) and a control word, with an optional transmit permit that keeps the transmit amplifiers'
           enable bits off unless a permitted transmit state is selected.

Runs in "sync", a clock that does not depend on the radio's (the outputs hold while the AD9361 clock is absent);
rename it with `DomainRenamer`. Behaviour: docs/CONTROL.md section 2.
"""
from amaranth.hdl import Elaboratable, Module, Mux, Signal

__all__ = ["GpioAtr", "ATR_HOLD", "ATR_RX_ON", "ATR_MANUAL_ON", "ATR_FROM_PHY", "ATR_FROM_TXIQ"]

# ctl bits
ATR_HOLD, ATR_RX_ON, ATR_MANUAL_ON, ATR_FROM_PHY, ATR_FROM_TXIQ = 1, 2, 4, 8, 16


class GpioAtr(Elaboratable):
    """Front-end GPIO of both chains from the ATR registers ("sync" domain).

    State = {tx, rx}; tx = hold | phy | txiq (each enabled by its `ctl` bit: [0] hold, [3] the modem transmit path's
    activity, [4] the streamed-IQ transmit path's activity), rx = `ctl` [1]. The 16-bit value is `fdx` (tx and rx),
    `tx`, `rx` or `idle`; `ctl` [2] (manual) replaces the state machine with `manual`. `swap` exchanges the two chains
    (byte 0 goes to fe1, byte 1 to fe0: boards whose radio 0 is front end 2). The outputs are registered.

    Parameters:
      permit       build the transmit permit (below)
      tx_en_mask   with permit: the bits of the 16-bit value that enable the transmit amplifiers (one per chain's byte);
                   forced to 0 in every value unless the front end is in a permitted transmit state

    Ports (all "sync"):
      idle, rx, tx, fdx, manual   in  16-bit values, [7:0] chain 0, [15:8] chain 1
      ctl          in   control bits (ATR_*)
      swap         in   exchange the chains
      phy_active, txiq_active  in  the two transmit sources (already synchronised to "sync")
      kill         in   a host-liveness watchdog's trip: no transmit state from any source and no manual value: the
                        RX state when `ctl` has rx on (receive keeps running), else idle
      permit_phy, permit_iq, hold_ok   in  (permit) each source keys the transmit state only while its permit holds;
                        the hold and the manual value need hold_ok
      fe0, fe1     out  the two front-end bytes"""

    def __init__(self, permit=False, tx_en_mask=None):
        if permit and tx_en_mask is None:
            raise ValueError("GpioAtr(permit=True) needs tx_en_mask (the transmit amplifier enable bits)")
        self.permit, self.tx_en_mask = permit, tx_en_mask
        self.idle = Signal(16); self.rx = Signal(16); self.tx = Signal(16); self.fdx = Signal(16)
        self.ctl = Signal(8); self.manual = Signal(16); self.swap = Signal()
        self.phy_active = Signal(); self.txiq_active = Signal()      # already synchronised to sync
        self.kill = Signal()
        self.permit_phy = Signal(); self.permit_iq = Signal(); self.hold_ok = Signal()
        self.fe0 = Signal(8); self.fe1 = Signal(8)

    def elaborate(self, platform):
        m = Module()
        if self.permit:
            tx = ((self.ctl[0] & self.hold_ok) | (self.ctl[3] & self.phy_active & self.permit_phy)
                  | (self.ctl[4] & self.txiq_active & self.permit_iq)) & ~self.kill
        else:
            tx = (self.ctl[0] | (self.ctl[3] & self.phy_active) | (self.ctl[4] & self.txiq_active)) & ~self.kill
        rx = self.ctl[1]
        v = Signal(16); te = Signal()        # te: the TX enables may pass in this value (permit only)
        tes = (lambda x: [te.eq(x)]) if self.permit else (lambda x: [])
        with m.If(self.ctl[2] & ~self.kill):
            m.d.comb += [v.eq(self.manual)] + tes(self.hold_ok)
        with m.Elif(tx & rx):
            m.d.comb += [v.eq(self.fdx)] + tes(1)
        with m.Elif(tx):
            m.d.comb += [v.eq(self.tx)] + tes(1)
        with m.Elif(rx):
            m.d.comb += v.eq(self.rx)
        with m.Else():
            m.d.comb += v.eq(self.idle)
        if self.permit:
            v = Mux(te, v, v & ~self.tx_en_mask)
        m.d.sync += [self.fe0.eq(Mux(self.swap, v[8:16], v[0:8])), self.fe1.eq(Mux(self.swap, v[0:8], v[8:16]))]
        return m

