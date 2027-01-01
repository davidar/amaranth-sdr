"""GainStepper: one receive chain's gain stepped down by CTRL_IN pulses while the radio transmits, and back after.

For a receiver that keeps listening during its own transmissions (a second chain, full duplex tests, a monitor):
the transmitter's leakage would clip it at its normal gain. With 0x0FB[D0] set the AD9361 moves Rx1's full-table
gain index up by 0x0FC[7:5] + 1 on each rising edge of CTRL_IN0 and down by 0x0FE[7:5] + 1 on each rising edge of
CTRL_IN1; high and low must each last at least 2 ClkRF (UG-570, "Manual gain control"). This block drives those two
pins: while a transmission is pending or on the air it issues n down pulses; once the trigger has been low for the
holdoff it issues as many up pulses. A new trigger during the restore turns the pulses round: `down` counts the
outstanding down pulses, so the ups always equal the downs.

Open loop by design: nothing reads the index back here. The caller checks the chip's index register between bursts,
and the configuration guard (base >= n x step) keeps the chip from clamping at index 0, which would make the ups
overshoot.

Ports (one clock domain, all inputs synchronous to it):
  soon                 a transmission is coming (as early as the caller knows)
  act / act_opt        a transmitter is driving the DAC; act_opt counts only while opt_en (a second source that can be
                       left out, set by ctl_opt)
  resetb               low = the chip is in reset (its pin mode is gone): everything back to power-up
  cfg_stb + cfg_n, cfg_step1, cfg_base, cfg_wf, cfg_hold
                       configuration: pulses per step-down, the chip's step size - 1 and base index (used only for
                       the guard), pulse = cfg_wf + w_min clocks high and one more low, holdoff in units of 2^hold_log2 clocks.
                       Refused while running or when base < n x step
  pulse_stb + pulse_count, pulse_down      manual pulses (for setting up: walking the index to the base); taken only
                       while owning, not running and idle
  ctl_stb + ctl_run, ctl_own, ctl_opt, ctl_clear     own the pins; run (needs own); count act_opt; clear `refused`
                       and the lag figures
  bad_stb              the caller's decoder saw a malformed command: sets `refused`
  (one strobe per clock; cfg has priority, then pulse, ctl, bad)
  pins                 out, registered: [0] CTRL_IN0 (index up), [1] CTRL_IN1 (index down); 0 when idle
  own                  out: drive the chip's CTRL_IN[1:0] from `pins`; drops only once nothing is outstanding
  stepped              out: the chain's gain is (or may be) off the base
  status               down, n, run, own, refused, idle, trig, holding, manual, opt_en, steps (episodes, mod 2^16),
                       lag_last / lag_max (clocks from an episode's first `act` to its last down edge, saturating)
"""
from amaranth import *

__all__ = ["GainStepper", "step_clocks", "restore_clocks"]


def step_clocks(n, w, sync=0):
    """Clocks from the trigger to the last down pulse's end: the caller's `sync` synchroniser clocks + n pulse
    periods (a pulse is w clocks high and w + 1 low)."""
    return sync + n * (2 * w + 1)


def restore_clocks(n, w, hold, hold_log2=6):
    """Clocks from the trigger falling to the last up pulse's end."""
    return (hold << hold_log2) + n * (2 * w + 1)


class GainStepper(Elaboratable):
    def __init__(self, n=4, step=1, base=65, w=4, hold=8, w_min=2, hold_log2=6):
        assert 1 <= step <= 8 and w_min <= w < w_min + 16 and base >= n * step
        self.w_min, self.hold_log2 = w_min, hold_log2
        self.soon = Signal(); self.act = Signal(); self.act_opt = Signal(); self.resetb = Signal()
        self.cfg_stb = Signal(); self.cfg_n = Signal(4); self.cfg_step1 = Signal(3); self.cfg_base = Signal(7)
        self.cfg_wf = Signal(4); self.cfg_hold = Signal(4)
        self.pulse_stb = Signal(); self.pulse_count = Signal(8); self.pulse_down = Signal()
        self.ctl_stb = Signal(); self.ctl_run = Signal(); self.ctl_own = Signal(); self.ctl_opt = Signal()
        self.ctl_clear = Signal(); self.bad_stb = Signal()
        self.pins = Signal(2); self.own = Signal(); self.stepped = Signal()
        # configuration in use and status
        self.n = Signal(4, init=n); self.step1 = Signal(3, init=step - 1); self.base = Signal(7, init=base)
        self.wf = Signal(4, init=w - w_min); self.hold = Signal(4, init=hold)
        self.down = Signal(4); self.run = Signal(); self.refused = Signal(); self.trig = Signal()
        self.idle = Signal(); self.holding = Signal(); self.manual = Signal(); self.opt_en = Signal()
        self.steps = Signal(16); self.lag_last = Signal(16); self.lag_max = Signal(16)

    def elaborate(self, platform):
        m = Module()
        n, s1, base, wf, hold = self.n, self.step1, self.base, self.wf, self.hold
        run, own, down, refused, trig = self.run, self.own, self.down, self.refused, self.trig
        own_req = Signal(); iq_en = self.opt_en
        W_MIN, HOLD_LOG2 = self.w_min, self.hold_log2
        w = Signal(5)
        m.d.comb += w.eq(wf + W_MIN)
        pc = Signal(6); pdir = Signal()                 # pulse phase (2W .. 1), direction (1 = down)
        mp = Signal(8); mdir = Signal()                 # manual pulses pending
        hc = Signal(4 + HOLD_LOG2)                      # holdoff
        steps = self.steps
        ep = Signal(); lag_on = Signal(); lag_done = Signal(); lag = Signal(16)
        lag_last, lag_max = self.lag_last, self.lag_max

        act = Signal()
        m.d.comb += [act.eq(self.act | (iq_en & self.act_opt)),
                     trig.eq(run & (self.soon | act))]
        # holdoff: reloaded while triggered, counts down after
        with m.If(trig):
            m.d.sync += hc.eq(hold << HOLD_LOG2)
        with m.Elif(hc != 0):
            m.d.sync += hc.eq(hc - 1)
        target = Signal(4)
        m.d.comb += target.eq(Mux(run & (trig | (hc != 0)), n, 0))

        # the pulse generator: W clocks high, W low; the pins are registered (edge-triggered inputs: no comb glitches)
        idle = self.idle
        m.d.comb += idle.eq(pc == 0)
        with m.If(~idle):
            m.d.sync += pc.eq(pc - 1)
        hi = Signal()
        m.d.comb += hi.eq(~idle & (pc > w))
        m.d.sync += self.pins.eq(Mux(hi, Mux(pdir, 0b10, 0b01), 0))

        full = Signal()
        m.d.comb += full.eq(down == n)
        with m.If(idle & own):
            with m.If(mp != 0):
                m.d.sync += [pc.eq(w << 1), pdir.eq(mdir), mp.eq(mp - 1)]
            with m.Elif(down < target):
                m.d.sync += [pc.eq(w << 1), pdir.eq(1), down.eq(down + 1)]
                with m.If(down == 0):                   # a new episode
                    m.d.sync += [steps.eq(steps + 1), ep.eq(1), lag_on.eq(0), lag_done.eq(0), lag.eq(0)]
            with m.Elif(down > target):
                m.d.sync += [pc.eq(w << 1), pdir.eq(0), down.eq(down - 1)]
        with m.If(ep & idle & (down == 0) & (target == 0)):
            m.d.sync += ep.eq(0)

        # lag: from the episode's first DAC-mux sample to the last down edge (down == n)
        with m.If(ep & ~lag_done):
            with m.If(lag_on):
                with m.If(full):
                    m.d.sync += [lag_done.eq(1), lag_last.eq(lag)]
                    with m.If(lag > lag_max):
                        m.d.sync += lag_max.eq(lag)
                with m.Elif(lag != 0xFFFF):
                    m.d.sync += lag.eq(lag + 1)
            with m.Elif(act):
                with m.If(full):
                    m.d.sync += [lag_done.eq(1), lag_last.eq(0)]
                with m.Else():
                    m.d.sync += [lag_on.eq(1), lag.eq(1)]

        # own drops only once nothing is outstanding
        m.d.sync += own.eq(own_req | (own & ((down != 0) | ~idle | (mp != 0))))

        # commands
        prod = Signal(8)
        m.d.comb += prod.eq(self.cfg_n * (self.cfg_step1 + 1))
        with m.If(self.cfg_stb):
            with m.If(run | (self.cfg_base < prod)):
                m.d.sync += refused.eq(1)
            with m.Else():
                m.d.sync += [n.eq(self.cfg_n), s1.eq(self.cfg_step1), base.eq(self.cfg_base),
                             wf.eq(self.cfg_wf), hold.eq(self.cfg_hold)]
        with m.Elif(self.pulse_stb):
            with m.If(own_req & ~run & (down == 0) & (mp == 0) & idle):
                m.d.sync += [mp.eq(self.pulse_count), mdir.eq(self.pulse_down)]
            with m.Else():
                m.d.sync += refused.eq(1)
        with m.Elif(self.ctl_stb):
            m.d.sync += [own_req.eq(self.ctl_own), run.eq(self.ctl_run & self.ctl_own), iq_en.eq(self.ctl_opt)]
            with m.If(self.ctl_run & ~self.ctl_own):
                m.d.sync += refused.eq(1)
            with m.If(self.ctl_clear):
                m.d.sync += [refused.eq(0), lag_last.eq(0), lag_max.eq(0)]
        with m.Elif(self.bad_stb):
            m.d.sync += refused.eq(1)

        # a chip reset takes its pin mode away: back to power-up (configuration kept)
        with m.If(~self.resetb):
            m.d.sync += [run.eq(0), own_req.eq(0), own.eq(0), down.eq(0), pc.eq(0), mp.eq(0), hc.eq(0), ep.eq(0),
                         self.pins.eq(0), iq_en.eq(0)]

        m.d.comb += [self.stepped.eq(own & ((down != 0) | ~idle)), self.holding.eq(hc != 0), self.manual.eq(mp != 0)]
        return m
