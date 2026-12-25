"""BLE data-channel selection: Python references for both algorithms, and Csa2, algorithm #2 as a small FSM.

References (Bluetooth Core Specification v5.4, Vol 6 Part B 4.5.8): `csa1` (4.5.8.2), `csa2` with `csa2_prn_e` and
`csa2_chan_id` (4.5.8.3). Checked against the specification's sample data for algorithm #2 (Vol 6 Part C 3) in
tests/test_csa.py; algorithm #1 against hand-computed vectors.

Csa2 is the heaviest per-connection-event computation a central has to do in gateware, so its clock count is
measured (tests/test_csa.py) rather than estimated:

  start (pulse) with counter (event counter, 16 bits), chan_id (AA[31:16] ^ AA[15:0]) and chm (37-bit map, bit n =
  data channel n used) -> some clocks later `done` (one clock) with `channel` (0-36).

Clocks: 1 (load) + 3 (one PERM + MAM round each: PERM is wiring, 17 a + b is one adder of three terms) + 1 (XOR with
the id, popcount of the map) + 11 (prn_e mod 37 by restoring division, one compare-subtract per clock) + 1 (used?)
+ remap only if unused: 1 (index = N prn_e >> 16, one small product) + up to 37 (walk the map to the index-th used
channel). So 17 clocks when the unmapped channel is used and at most 56 otherwise: 0.14 / 0.47 us at 120 MHz.
"""
from amaranth import *


def _rev8(v):
    return Cat(*[v[7 - k] for k in range(8)])


def _popcount(bits):
    """Adder tree (depth log2 n), not Python's left-to-right sum chain."""
    terms = [b for b in bits]
    while len(terms) > 1:
        terms = [terms[k] + terms[k + 1] if k + 1 < len(terms) else terms[k] for k in range(0, len(terms), 2)]
    return terms[0]


class Csa2(Elaboratable):
    def __init__(self):
        self.start = Signal(); self.counter = Signal(16); self.chan_id = Signal(16); self.chm = Signal(37)
        self.done = Signal(); self.channel = Signal(6); self.busy = Signal()

    def elaborate(self, platform):
        m = Module()
        v = Signal(16); cid = Signal(16); chm = Signal(37); rnd = Signal(2)
        prn = Signal(16); rem = Signal(17); k = Signal(4)
        n_used = Signal(6); idx = Signal(6); walk = Signal(6); seen = Signal(6)
        perm = Cat(_rev8(v[0:8]), _rev8(v[8:16]))
        with m.FSM() as fsm:
            with m.State("IDLE"):
                with m.If(self.start):
                    m.d.sync += [v.eq(self.counter ^ self.chan_id), cid.eq(self.chan_id), chm.eq(self.chm), rnd.eq(0)]
                    m.next = "ROUND"
            with m.State("ROUND"):                      # v = 17 perm(v) + id (mod 2^16), three times
                m.d.sync += [v.eq((perm << 4) + perm + cid), rnd.eq(rnd + 1)]
                with m.If(rnd == 2):
                    m.next = "XOR"
            with m.State("XOR"):
                m.d.sync += [prn.eq(v ^ cid), rem.eq(v ^ cid), k.eq(10),
                             n_used.eq(_popcount(chm[n] for n in range(37)))]
                m.next = "MOD"
            with m.State("MOD"):                        # rem mod 37: subtract 37 << k where it fits, k = 10 .. 0
                d = Const(37, 17) << k
                with m.If(rem >= d):
                    m.d.sync += rem.eq(rem - d)
                m.d.sync += k.eq(k - 1)
                with m.If(k == 0):
                    m.next = "USED"
            with m.State("USED"):
                with m.If(chm.bit_select(rem[:6], 1)):
                    m.d.sync += self.channel.eq(rem[:6])
                    m.next = "DONE"
                with m.Else():
                    m.next = "INDEX"
            with m.State("INDEX"):                      # remapping index = floor(N prn_e / 2^16)
                m.d.sync += [idx.eq((n_used * prn) >> 16), walk.eq(0), seen.eq(0)]
                m.next = "WALK"
            with m.State("WALK"):                       # the idx-th used channel, one map bit per clock
                with m.If(chm.bit_select(walk, 1)):
                    with m.If(seen == idx):
                        m.d.sync += self.channel.eq(walk)
                        m.next = "DONE"
                    m.d.sync += seen.eq(seen + 1)
                m.d.sync += walk.eq(walk + 1)
            with m.State("DONE"):
                m.d.comb += self.done.eq(1)
                m.next = "IDLE"
        m.d.comb += self.busy.eq(~fsm.ongoing("IDLE"))
        return m


# ---------------------------------------------------------------------------------------------- references

def used_channels(chm):
    """37-bit channel map (int, bit n = data channel n) -> sorted list of the used channel indices."""
    return [n for n in range(37) if (chm >> n) & 1]


def csa1(counter, hop, used):
    """Channel selection algorithm #1 (Vol 6 Part B 4.5.8.2) for connection event `counter` (0 = the first event).

    lastUnmappedChannel starts at 0 and grows by hopIncrement every event, so unmappedChannel = (counter + 1) * hop
    mod 37. An unused channel is remapped to used[unmappedChannel mod numUsedChannels]."""
    unmapped = ((counter + 1) * hop) % 37
    if unmapped in used:
        return unmapped
    return used[unmapped % len(used)]


def _perm(v):
    """PERM (4.5.8.3.2): bit-reverse each byte of a 16-bit value."""
    rb = lambda b: int(f"{b:08b}"[::-1], 2)
    return (rb(v >> 8) << 8) | rb(v & 0xFF)


def csa2_chan_id(aa):
    """channelIdentifier (4.5.8.3.1): AA[31:16] XOR AA[15:0]."""
    return ((aa >> 16) ^ aa) & 0xFFFF


def csa2_prn_e(counter, chan_id):
    """prn_e (4.5.8.3.3): counter XOR id, three rounds of PERM then MAM (17 a + b mod 2^16), XOR with the id."""
    v = (counter ^ chan_id) & 0xFFFF
    for _ in range(3):
        v = (17 * _perm(v) + chan_id) & 0xFFFF
    return v ^ chan_id


def csa2(counter, chan_id, used):
    """Channel selection algorithm #2 (4.5.8.3.4): prn_e mod 37 if used, else used[floor(N * prn_e / 2^16)]."""
    prn_e = csa2_prn_e(counter, chan_id)
    unmapped = prn_e % 37
    if unmapped in used:
        return unmapped
    return used[(len(used) * prn_e) >> 16]
