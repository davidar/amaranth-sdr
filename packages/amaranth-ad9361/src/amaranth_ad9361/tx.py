# SPDX-License-Identifier: MIT
"""Transmit-side helpers for an AD9361-class radio: sample-rate selection in front of the DAC, and two safety
primitives that bound how long a transmitter can stay keyed when the software feeding it misbehaves or dies.

  TxRate   one transmit sample stream at a host-chosen rate, interpolated up to one DAC sample per radio clock
           (halfband x2 + CIC per ratio, from amaranth-dsp), with a tail that keeps the path "active" while the
           filters ring out. Needs the amaranth-dsp package (`pip install amaranth-ad9361[tx]`).
  IqGuard  a watchdog and duty ceiling for a streamed transmit path: cuts a key-down that lasts too long, a burst
           whose samples stop arriving, and more than half of each long window on air.
  HostWdt  a host-liveness watchdog: trips when the host has sent nothing for a programmable time, and stays
           tripped until the host re-arms it.

All three are plain `Elaboratable`s with the ports as attributes, as in the rest of this package. IqGuard and
HostWdt run in "sync" (rename it with `DomainRenamer`); TxRate runs in the domain given by its `domain` parameter
(default "radio", one clock per DAC sample). Behaviour, timing and limits: docs/TX.md.

`hostwdt_units()` converts a timeout in seconds to HostWdt's `timeout` value.
"""

from amaranth.hdl import DomainRenamer, Elaboratable, Module, Mux, Signal, signed

__all__ = ["TxRate", "IqGuard", "HostWdt", "hostwdt_units",
           "TX_RATES", "TX_TAIL", "IQG_LEN_SHIFT", "IQG_LEN_DEFAULT", "IQG_IDLE_SHIFT", "IQG_IDLE_DEFAULT",
           "IQG_HOLD_CLOCKS", "IQG_WINDOW_LOG2", "HOSTWDT_UNIT_LOG2"]

# ---------------------------------------------------------------------------------------------------- TxRate
TX_RATES = (1, 4, 8, 16, 30, 60)   # interpolation ratios: at 60 MS/s, 60, 15, 7.5, 3.75, 2 and 1 MS/s from the host
TX_TAIL = 4095                     # radio clocks the path stays active after a burst: covers the filters' ring-out


class TxRate(Elaboratable):
    """A transmit sample stream at one of several host rates, out at one DAC sample per clock of `domain`.

    One `amaranth_dsp.interp.Interp` per ratio in `rates` (halfband x2 then CIC for even ratios, CIC alone for odd
    ones; ratio 1 is a straight path), all running all the time; `sel` picks which one drives the output. The
    unselected interpolators are fed zeros, so a later switch finds them flushed (once their own tail has passed).
    Change `sel` only between bursts.

    Parameters:
      rates      interpolation ratios, indexed by `sel` (default TX_RATES)
      tail_clocks  clocks the path stays `active` after `tx_active` falls (default TX_TAIL = 4095: at least the
                 longest filter's impulse response, so the transmitter stays keyed until the last output sample)
      in_bits / out_bits  sample widths in and out (16 and 12: sc16 samples in, the AD9361's 12-bit DAC out; the raw
                 path takes the top `out_bits` of each input sample)
      domain     the clock domain (default "radio")

    Ports (all in `domain`):
      sel        in   index into `rates`
      tx_i, tx_q in   signed(in_bits) the current sample of the source
      tx_stb     in   the source has a sample on tx_i/tx_q this clock (raw path: it goes straight to the DAC)
      tx_active  in   the source's burst is on (start of `active` and of the tail count)
      adv        out  the sample on tx_i/tx_q has been consumed: the source moves to its next sample only then.
                      Raw path: 1 every clock. Interpolated: the selected interpolator's `take`, so a burst plays at
                      the host rate
      dac_i, dac_q out signed(out_bits) the DAC sample
      use        out  this path drives the DAC this clock: raw, `tx_stb`; interpolated, `active` (the burst plus the
                      tail, during which the filters still produce output)
      active     out  `tx_active`, or within `tail_clocks` of its fall: key the transmitter with this

    Timing: the raw path is combinational (dac = tx on the same clock). An interpolated path's output follows its
    input by the interpolator's fixed latency (see amaranth-dsp's interp module)."""

    def __init__(self, rates=TX_RATES, tail_clocks=TX_TAIL, in_bits=16, out_bits=12, domain="radio"):
        rates = tuple(rates)
        if not rates or not all(isinstance(r, int) and r >= 1 for r in rates):
            raise ValueError(f"rates must be a non-empty sequence of positive integers, not {rates!r}")
        if not (isinstance(tail_clocks, int) and tail_clocks >= 0):
            raise ValueError(f"tail_clocks must be a non-negative integer, not {tail_clocks!r}")
        if not (0 < out_bits <= in_bits):
            raise ValueError(f"need 0 < out_bits <= in_bits, not out_bits={out_bits!r} in_bits={in_bits!r}")
        self.rates, self.tail_clocks, self.in_bits, self.out_bits, self.domain = (rates, tail_clocks, in_bits,
                                                                                 out_bits, domain)
        self.sel = Signal(range(len(self.rates)))
        self.tx_i = Signal(signed(in_bits)); self.tx_q = Signal(signed(in_bits)); self.tx_stb = Signal()
        self.tx_active = Signal()
        self.adv = Signal()
        self.dac_i = Signal(signed(out_bits)); self.dac_q = Signal(signed(out_bits)); self.use = Signal()
        self.active = Signal()

    def elaborate(self, platform):
        try:
            from amaranth_dsp.interp import Interp
        except ImportError as e:              # pragma: no cover
            raise ImportError("TxRate needs the amaranth-dsp package (pip install amaranth-ad9361[tx])") from e
        m = Module()
        tail = Signal(range(self.tail_clocks + 1))
        with m.If(self.tx_active):
            m.d[self.domain] += tail.eq(self.tail_clocks)
        with m.Elif(tail != 0):
            m.d[self.domain] += tail.eq(tail - 1)
        m.d.comb += self.active.eq(self.tx_active | (tail != 0))
        ips = {}
        for k, r in enumerate(self.rates):
            if r == 1: continue
            ip = DomainRenamer({"sync": self.domain})(Interp(r, halfband=r % 2 == 0, in_bits=self.in_bits,
                                                             out_bits=self.out_bits))
            m.submodules["interp%d" % r] = ips[k] = ip
            on = self.sel == k                 # the others run on zeros, so a later switch finds them flushed
            m.d.comb += [ip.i_in.eq(Mux(on, self.tx_i, 0)), ip.q_in.eq(Mux(on, self.tx_q, 0)), ip.stb.eq(1)]
        lo = self.in_bits - self.out_bits
        with m.Switch(self.sel):
            for k, r in enumerate(self.rates):
                with m.Case(k):
                    if r == 1:
                        m.d.comb += [self.adv.eq(1), self.use.eq(self.tx_stb),
                                     self.dac_i.eq(self.tx_i[lo:self.in_bits]),
                                     self.dac_q.eq(self.tx_q[lo:self.in_bits])]
                    else:
                        ip = ips[k]
                        m.d.comb += [self.adv.eq(ip.take), self.use.eq(self.active),
                                     self.dac_i.eq(ip.i), self.dac_q.eq(ip.q)]
        return m


# ---------------------------------------------------------------------------------------------------- IqGuard
IQG_LEN_SHIFT, IQG_LEN_DEFAULT = 16, 256       # burst limit unit 2**16 clocks; default 256 units (280 ms at 60 MHz)
IQG_IDLE_SHIFT, IQG_IDLE_DEFAULT = 12, 64      # starvation unit 2**12 clocks; default 64 units (4.4 ms at 60 MHz)
IQG_HOLD_CLOCKS = 1 << 20                      # minimum cut: 17.5 ms at 60 MHz
IQG_WINDOW_LOG2 = 30                           # duty windows of 2**30 clocks (17.9 s at 60 MHz), at most half on air


class IqGuard(Elaboratable):
    """Watchdog and duty ceiling for a transmit path fed by a host sample stream, "sync" domain (rename it to the
    domain of the path it guards).

    A streamed transmitter has two ways to stay keyed that the stream's own logic cannot see: a burst that never
    ends (the host sent no end of burst, or a bug keeps the burst open), and a burst whose samples stop arriving
    (the host died mid-burst; the player sends zeros and keeps the transmitter keyed while it waits). IqGuard watches
    three levels and cuts:

      length      `chain` (the transmitter is keyed by this path) continuously high for the burst limit;
      starvation  `busy & starved` (inside a burst with no sample to play) continuously high for the starvation
                  limit;
      duty        `chain & ~hold` high for half of an aligned window of 2**window_log2 clocks.

    Parameters (clock counts; the limits are `limit << shift`):
      len_shift, len_bits, len_default     burst limit = len_lim (or len_default when len_lim is 0) x 2**len_shift
                                           clocks; len_lim is len_bits wide (defaults 16, 12, 256)
      idle_shift, idle_bits, idle_default  starvation limit = idle_lim (or idle_default) x 2**idle_shift clocks;
                                           idle_lim is idle_bits wide (defaults 12, 8, 64)
      hold_clocks                          the shortest cut (default 2**20)
      window_log2                          duty window 2**window_log2 clocks (default 30)

    Ports (all "sync"):
      busy       in   the burst is on (playing or starved)
      starved    in   inside a burst, no sample to play this clock
      chain      in   this path keys the transmitter (the burst plus any filter tail after it: bursts closer
                      together than the tail are one key-down for the length limit)
      len_lim    in   len_bits: burst limit in units of 2**len_shift clocks, 0 = len_default
      idle_lim   in   idle_bits: starvation limit in units of 2**idle_shift clocks, 0 = idle_default
      cut        out  a length or starvation cut is in force
      duty_block out  the duty ceiling is in force (until the end of the current window)
      hold       out  cut | duty_block: gate the transmit samples and the transmit enable with this, and make the
                      sample source drop what it holds (see "What it does not guarantee")
      ev_len, ev_idle, ev_duty  out  one clock at each length cut, starvation cut (when both trip on the same clock,
                      only ev_len) and duty block: count them

    Guarantees, for the ports as wired:
      - `cut` is set by the (burst limit + 1)-th consecutive clock edge at which `chain` is high, or by the
        (starvation limit + 1)-th consecutive edge at which `busy & starved` is high, so with `hold` gating the
        path a key-down lasts at most burst limit + 1 clocks; the limit compared is the one on len_lim / idle_lim
        at that edge;
      - once cut, `cut` stays high for at least hold_clocks, and then until `busy` and `chain` are both low; a source
        that keeps its burst open therefore stays cut;
      - in each aligned window of 2**window_log2 clocks, `chain & ~hold` is high for at most half the window (plus
        the one clock in which the block registers);
      - it does not depend on the sample source's state machine: a stuck source is cut the same way.
      - There is no off switch: len_lim = 0 selects the default limit, not "unlimited".

    What it does not guarantee:
      - it only raises `hold`; the transmitter stops only if `hold` gates the DAC samples and the transmit enable
        (and the source discards the rest of the cut burst, or it plays out once the hold ends);
      - it bounds time on air, not power, frequency or content;
      - its counters reset with its domain, and it stops with its clock: the guarded path must run on the same clock,
        so that a stopped clock stops both;
      - the duty count restarts at each window boundary, so two half windows can be back to back across one; the
        length limit still applies to each key-down.
    """

    def __init__(self, len_shift=IQG_LEN_SHIFT, idle_shift=IQG_IDLE_SHIFT, hold_clocks=IQG_HOLD_CLOCKS,
                 window_log2=IQG_WINDOW_LOG2, len_default=IQG_LEN_DEFAULT, idle_default=IQG_IDLE_DEFAULT,
                 len_bits=12, idle_bits=8):
        for n, v in (("len_shift", len_shift), ("idle_shift", idle_shift), ("hold_clocks", hold_clocks)):
            if not (isinstance(v, int) and v >= 0):
                raise ValueError(f"{n} must be a non-negative integer, not {v!r}")
        if not (isinstance(window_log2, int) and window_log2 >= 2):
            raise ValueError(f"window_log2 must be an integer >= 2, not {window_log2!r}")
        if not (isinstance(len_bits, int) and len_bits >= 1 and 1 <= len_default < 1 << len_bits):
            raise ValueError(f"len_default must be in 1..2**len_bits-1, not {len_default!r} (len_bits={len_bits!r})")
        if not (isinstance(idle_bits, int) and idle_bits >= 1 and 1 <= idle_default < 1 << idle_bits):
            raise ValueError(f"idle_default must be in 1..2**idle_bits-1, not {idle_default!r} "
                             f"(idle_bits={idle_bits!r})")
        self.len_shift, self.idle_shift, self.hold_clocks = len_shift, idle_shift, hold_clocks
        self.window_log2, self.len_default, self.idle_default = window_log2, len_default, idle_default
        self.len_bits, self.idle_bits = len_bits, idle_bits
        self.busy = Signal(); self.starved = Signal(); self.chain = Signal()
        self.len_lim = Signal(len_bits); self.idle_lim = Signal(idle_bits)
        self.cut = Signal(); self.duty_block = Signal(); self.hold = Signal()
        self.ev_len = Signal(); self.ev_idle = Signal(); self.ev_duty = Signal()

    def elaborate(self, platform):
        m = Module()
        lw = self.len_bits + self.len_shift; iw = self.idle_bits + self.idle_shift
        len_eff = Mux(self.len_lim == 0, self.len_default, self.len_lim)
        idle_eff = Mux(self.idle_lim == 0, self.idle_default, self.idle_lim)
        lmax = Signal(lw); imax = Signal(iw)
        m.d.comb += [lmax.eq(len_eff << self.len_shift), imax.eq(idle_eff << self.idle_shift),
                     self.hold.eq(self.cut | self.duty_block)]
        run = Signal(lw + 1); srun = Signal(iw + 1); holdc = Signal(range(self.hold_clocks + 1))
        m.d.sync += [self.ev_len.eq(0), self.ev_idle.eq(0), self.ev_duty.eq(0)]
        with m.If(self.chain & ~self.cut):
            m.d.sync += run.eq(run + 1)
        with m.Else():
            m.d.sync += run.eq(0)
        with m.If(self.busy & self.starved & ~self.cut):
            m.d.sync += srun.eq(srun + 1)
        with m.Else():
            m.d.sync += srun.eq(0)
        t_len = self.chain & ~self.cut & (run >= lmax)
        t_idle = self.busy & self.starved & ~self.cut & (srun >= imax)
        with m.If(holdc != 0):
            m.d.sync += holdc.eq(holdc - 1)
        with m.If(t_len | t_idle):
            m.d.sync += [self.cut.eq(1), holdc.eq(self.hold_clocks), self.ev_len.eq(t_len),
                         self.ev_idle.eq(t_idle & ~t_len)]
        with m.Elif(self.cut & (holdc == 0) & ~self.busy & ~self.chain):
            m.d.sync += self.cut.eq(0)
        wcnt = Signal(self.window_log2); on = Signal(self.window_log2)
        m.d.sync += wcnt.eq(wcnt + 1)
        with m.If(wcnt == (1 << self.window_log2) - 1):
            m.d.sync += [on.eq(0), self.duty_block.eq(0)]
        with m.Else():
            with m.If(self.chain & ~self.hold):
                m.d.sync += on.eq(on + 1)
            with m.If(~self.duty_block & (on >= (1 << (self.window_log2 - 1)))):
                m.d.sync += [self.duty_block.eq(1), self.ev_duty.eq(1)]
        return m


# ---------------------------------------------------------------------------------------------------- HostWdt
HOSTWDT_UNIT_LOG2 = 20             # timeout unit 2**20 clocks: 10.49 ms at 100 MHz


def hostwdt_units(timeout_s, clk_hz, unit_log2=HOSTWDT_UNIT_LOG2, timeout_bits=16):
    """HostWdt's `timeout` value for a timeout in seconds at a clock of `clk_hz` (0 or None = off). Rounds up, so the
    watchdog never trips before `timeout_s`; raises ValueError past what `timeout_bits` can hold."""
    if not timeout_s: return 0
    u = -(-int(timeout_s * clk_hz) >> unit_log2)
    top = (1 << timeout_bits) - 1
    if u > top: raise ValueError("host watchdog timeout %.1f s is past the field's %.1f s"
                                 % (timeout_s, top * (1 << unit_log2) / clk_hz))
    return max(1, u)


class HostWdt(Elaboratable):
    """Host-liveness watchdog, "sync" domain.

    A gateware transmitter that keeps running on its own (an auto-acknowledging MAC, a timed transmit queue, a
    streamed burst) keeps doing so after the host software that configured it has died. HostWdt turns "no message
    from the host for T" into a level, `tripped`, that the design uses to force every transmitter off. It latches:
    only a deliberate re-arm (`load`) clears it, not the next message, so a new host session finds the trip and has
    to acknowledge it.

    Run it on a clock that does not depend on the radio (a bus clock), and keep its domain out of any reset the host
    can cause at attach (for example a USB interface reset): then the trip survives the radio's clock stopping and
    the next host's attach.

    Parameters: unit_log2 (timeout unit 2**unit_log2 clocks, default 20), timeout_bits (width of `timeout`,
    default 16), count_bits (width of `trips`, default 8).

    Ports (all "sync"):
      timeout   in   timeout in units of 2**unit_log2 clocks; 0 = off (no count, never trips). `hostwdt_units()`
                     computes it
      load      in   one-clock strobe when the host (re)writes the timeout: restarts the count and clears `tripped`
      feed      in   one-clock strobe per message from the host: restarts the count (does not clear `tripped`)
      tripped   out  the safe-state request, a level, from the trip until the next `load`
      trips     out  count_bits: number of trips (wraps)
      ev        out  one clock at each trip

    Guarantees: with `timeout` = T > 0 held constant, `tripped` is set by the clock edge T x 2**unit_log2 edges after
    the edge that took the last `feed` or `load` (the count restarts exactly with each one); it stays high until
    `load`; while tripped, the count stays at zero. Lowering `timeout` below the units already counted trips at the next unit boundary;
    setting it to 0 stops and clears the count but not a trip already latched.

    What it does not guarantee: it only raises `tripped`, which must gate every transmit path itself; it detects a
    silent host, not a host that keeps sending while misbehaving (what counts as a feed is the design's choice:
    feed it from messages the host must send deliberately, not from traffic that flows by itself); `tripped`
    resets with its domain (keep that reset to power-up); it does not run, or trip, while its clock is stopped."""

    def __init__(self, unit_log2=HOSTWDT_UNIT_LOG2, timeout_bits=16, count_bits=8):
        for n, v in (("unit_log2", unit_log2), ("timeout_bits", timeout_bits), ("count_bits", count_bits)):
            if not (isinstance(v, int) and v >= 1):
                raise ValueError(f"{n} must be a positive integer, not {v!r}")
        self.unit_log2, self.timeout_bits, self.count_bits = unit_log2, timeout_bits, count_bits
        self.timeout = Signal(timeout_bits); self.load = Signal(); self.feed = Signal()
        self.tripped = Signal(); self.trips = Signal(count_bits); self.ev = Signal()

    def elaborate(self, platform):
        m = Module()
        pre = Signal(self.unit_log2); units = Signal(self.timeout_bits)
        m.d.sync += self.ev.eq(0)
        with m.If(self.load):
            m.d.sync += [pre.eq(0), units.eq(0), self.tripped.eq(0)]
        with m.Elif(self.feed | (self.timeout == 0) | self.tripped):
            m.d.sync += [pre.eq(0), units.eq(0)]
        with m.Else():
            m.d.sync += pre.eq(pre + 1)
            with m.If(pre.all()):
                with m.If(units + 1 >= self.timeout):
                    m.d.sync += [self.tripped.eq(1), self.trips.eq(self.trips + 1), self.ev.eq(1), units.eq(0)]
                with m.Else():
                    m.d.sync += units.eq(units + 1)
        return m
