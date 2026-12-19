"""Pipelined CORDIC: vectoring (magnitude and angle) and rotation, chosen per sample, one sample per clock.

Phase is a 32-bit unsigned number, 2^32 = one turn. Inputs are signed with |x|, |y| < 2^(in_width - 1); the
datapath is in_width + 3 bits wide, which holds K |x + jy| < 1.647 x sqrt(2) x 2^(in_width - 1) with a bit to spare.

Vectoring (rotate = 0): x -> K |x + jy|, y -> ~0, z -> z + angle(x + jy). A vector in the left half plane is first
negated and z advanced by half a turn.
Rotation (rotate = 1): (x, y) -> K (x + jy) e^{jz}, z -> residual angle. An angle beyond a quarter turn either way
is first reduced by half a turn and the vector negated.

Every iteration is one pipeline stage (arithmetic shifts, i.e. floor), after one pre-rotation stage: latency is
iters + 1 clocks. `cordic_golden` is the bit-exact model on Python ints. K = prod sqrt(1 + 2^-2i) = 1.6467602581
for 20 iterations (CORDIC_K). An optional tag travels with each sample.
"""
import math

from amaranth import *
from amaranth.lib import wiring
from amaranth.lib.wiring import In, Out

PHASE = 32
TURN = 1 << PHASE
HALF = 1 << (PHASE - 1)
QUARTER = 1 << (PHASE - 2)


def atan_table(iters):
    """atan(2^-i) in phase units (2^32 per turn), rounded."""
    return [int(round(math.atan(2.0 ** -i) / (2 * math.pi) * TURN)) for i in range(iters)]


def gain(iters):
    return float(math.prod(math.sqrt(1 + 2.0 ** (-2 * i)) for i in range(iters)))


CORDIC_K = gain(20)


def _s32(v):
    v &= TURN - 1
    return v - TURN if v & HALF else v


def cordic_golden(x, y, z, rotate, iters=20):
    """Bit-exact model of Cordic(iters). Returns (x, y, z) with z in [0, 2^32)."""
    x, y, z = int(x), int(y), int(z) & (TURN - 1)
    at = atan_table(iters)
    if not rotate:
        if x < 0:
            x, y, z = -x, -y, (z + HALF) & (TURN - 1)
        for i, a in enumerate(at):
            if y < 0:
                x, y, z = x - (y >> i), y + (x >> i), (z - a) & (TURN - 1)
            else:
                x, y, z = x + (y >> i), y - (x >> i), (z + a) & (TURN - 1)
        return x, y, z
    zs = _s32(z)
    if zs > QUARTER or zs < -QUARTER:
        x, y, z = -x, -y, (z + HALF) & (TURN - 1)
    for i, a in enumerate(at):
        if _s32(z) >= 0:
            x, y, z = x - (y >> i), y + (x >> i), (z - a) & (TURN - 1)
        else:
            x, y, z = x + (y >> i), y - (x >> i), (z + a) & (TURN - 1)
    return x, y, z


class Cordic(wiring.Component):
    """x_in, y_in signed(in_width), z_in 32 bits, rotate, stb_in, tag_in -> x, y signed(in_width + 3), z, stb, tag
    after `latency` = iters + 1 clocks. One sample per clock, no stalls."""

    def __init__(self, iters=20, in_width=31, tag_width=1):
        self.iters = iters
        self.in_width = in_width
        self.width = in_width + 3
        self.tag_width = max(1, tag_width)
        self.latency = iters + 1
        super().__init__({
            "x_in": In(signed(in_width)), "y_in": In(signed(in_width)), "z_in": In(PHASE), "rotate": In(1),
            "stb_in": In(1), "tag_in": In(self.tag_width),
            "x": Out(signed(self.width)), "y": Out(signed(self.width)), "z": Out(PHASE), "stb": Out(1),
            "tag": Out(self.tag_width),
        })

    def elaborate(self, platform):
        m = Module()
        W = self.width
        at = atan_table(self.iters)

        # pre-rotation stage
        x = Signal(signed(W), name="x0"); y = Signal(signed(W), name="y0"); z = Signal(PHASE, name="z0")
        rot = Signal(name="rot0"); v = Signal(name="v0"); tag = Signal(self.tag_width, name="tag0")
        zs = self.z_in.as_signed()
        flip = Mux(self.rotate, (zs > QUARTER) | (zs < -QUARTER), self.x_in < 0)
        with m.If(flip):
            m.d.sync += [x.eq(-self.x_in), y.eq(-self.y_in), z.eq(self.z_in + HALF)]
        with m.Else():
            m.d.sync += [x.eq(self.x_in), y.eq(self.y_in), z.eq(self.z_in)]
        m.d.sync += [rot.eq(self.rotate), v.eq(self.stb_in), tag.eq(self.tag_in)]

        for i, a in enumerate(at):
            xn = Signal(signed(W), name=f"x{i + 1}"); yn = Signal(signed(W), name=f"y{i + 1}")
            zn = Signal(PHASE, name=f"z{i + 1}"); rn = Signal(name=f"rot{i + 1}"); vn = Signal(name=f"v{i + 1}")
            tn = Signal(self.tag_width, name=f"tag{i + 1}")
            # d = +1: x - (y >> i), y + (x >> i), z - a ; d = -1: the other way
            up = Mux(rot, ~z[PHASE - 1], y[W - 1])         # rotation: z >= 0 ; vectoring: y < 0
            with m.If(up):
                m.d.sync += [xn.eq(x - (y >> i)), yn.eq(y + (x >> i)), zn.eq(z - a)]
            with m.Else():
                m.d.sync += [xn.eq(x + (y >> i)), yn.eq(y - (x >> i)), zn.eq(z + a)]
            m.d.sync += [rn.eq(rot), vn.eq(v), tn.eq(tag)]
            x, y, z, rot, v, tag = xn, yn, zn, rn, vn, tn

        m.d.comb += [self.x.eq(x), self.y.eq(y), self.z.eq(z), self.stb.eq(v), self.tag.eq(tag)]
        return m
