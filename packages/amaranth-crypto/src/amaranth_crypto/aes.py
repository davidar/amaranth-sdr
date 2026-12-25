"""AES-128 encryption in gateware: three encrypt-only cores with the key schedule computed on the fly, and a
pure-Python FIPS-197 reference.

All three cores have the same interface (`AesCoreBase`) and keep no expanded-key memory; the key register is the
only key state:
  AesCoreLut32    column-serial, 4 S-boxes in LUTs shared by data and key schedule: 5 clocks per round, 51 per block
  AesCoreLut128   1 round per clock, 16 + 4 S-boxes in LUTs: 11 clocks per block
  AesCoreTbox128  1 round per clock, T-tables in block RAM (8 x 256x32 dual-port) + 4 key S-boxes in LUTs: 11 clocks

`CORES` maps the names "lut32", "lut128" and "tbox128" to these classes. `aes128_encrypt(key, block)` is the
FIPS-197 reference; `SBOX` is the S-box table the gateware ROMs are built from.

Byte order: key, din and dout carry the FIPS-197 byte string with byte b in bits [8b+7:8b].
"""
from amaranth import *
from amaranth.lib import memory

__all__ = ["SBOX", "aes128_encrypt", "AesCoreBase", "AesCoreLut32", "AesCoreLut128", "AesCoreTbox128", "CORES"]


# ---- pure-Python AES-128 (FIPS-197): the S-box for the gateware ROMs and the reference for the tests ---------------
def _xtime(a):
    return ((a << 1) ^ 0x1B) & 0xFF if a & 0x80 else a << 1


def _gmul(a, b):
    p = 0
    while b:
        if b & 1:
            p ^= a
        a, b = _xtime(a), b >> 1
    return p


def _make_sbox():
    inv = [0] * 256
    for a in range(1, 256):
        inv[a] = next(b for b in range(1, 256) if _gmul(a, b) == 1)
    s = []
    for a in range(256):
        b = inv[a]
        r = b
        for k in range(1, 5):
            r ^= ((b << k) | (b >> (8 - k))) & 0xFF
        s.append(r ^ 0x63)
    return s


SBOX = _make_sbox()


def _expand(key):
    w = [list(key[4 * i:4 * i + 4]) for i in range(4)]
    rcon = 1
    for i in range(4, 44):
        t = list(w[i - 1])
        if i % 4 == 0:
            t = [SBOX[b] for b in t[1:] + t[:1]]
            t[0] ^= rcon
            rcon = _xtime(rcon)
        w.append([a ^ b for a, b in zip(w[i - 4], t)])
    return [sum(w[4 * r:4 * r + 4], []) for r in range(11)]


def aes128_encrypt(key, block):
    """AES-128 encryption of one 16-byte block (bytes in, bytes out), FIPS-197 byte order."""
    key, s = bytes(key), list(block)
    assert len(key) == 16 and len(s) == 16
    rk = _expand(key)
    s = [a ^ b for a, b in zip(s, rk[0])]
    for r in range(1, 11):
        s = [SBOX[b] for b in s]
        s = [s[(i + 4 * (i % 4)) % 16] for i in range(16)]           # ShiftRows (column-major state)
        if r != 10:
            t = []
            for c in range(4):
                a = s[4 * c:4 * c + 4]
                t += [_xtime(a[0]) ^ _xtime(a[1]) ^ a[1] ^ a[2] ^ a[3], a[0] ^ _xtime(a[1]) ^ _xtime(a[2]) ^ a[2] ^ a[3],
                      a[0] ^ a[1] ^ _xtime(a[2]) ^ _xtime(a[3]) ^ a[3], _xtime(a[0]) ^ a[0] ^ a[1] ^ a[2] ^ _xtime(a[3])]
            s = t
        s = [a ^ b for a, b in zip(s, rk[r])]
    return bytes(s)


def _xt(x):
    """xtime on an 8-bit Value."""
    return Cat(C(0, 1), x[0:7]) ^ Mux(x[7], C(0x1B, 8), C(0, 8))


def _mixcol(a):
    """MixColumns on one column (4 x 8-bit Values) -> list of 4 Values."""
    a0, a1, a2, a3 = a
    return [_xt(a0) ^ _xt(a1) ^ a1 ^ a2 ^ a3, a0 ^ _xt(a1) ^ _xt(a2) ^ a2 ^ a3,
            a0 ^ a1 ^ _xt(a2) ^ _xt(a3) ^ a3, _xt(a0) ^ a0 ^ a1 ^ a2 ^ _xt(a3)]


def _bytes(v, n=16):
    return [v[8 * i:8 * i + 8] for i in range(n)]


class _SboxLut(Elaboratable):
    """One AES S-box as an asynchronous ROM (synthesis maps it to LUTs)."""
    def __init__(self):
        self.i = Signal(8); self.o = Signal(8)

    def elaborate(self, platform):
        m = Module()
        m.submodules.rom = rom = memory.Memory(shape=8, depth=256, init=SBOX)
        rp = rom.read_port(domain="comb")
        m.d.comb += [rp.addr.eq(self.i), self.o.eq(rp.data)]
        return m


def _sbox(m, x, name):
    s = _SboxLut()
    m.submodules[name] = s
    m.d.comb += s.i.eq(x)
    return s.o


class AesCoreBase(Elaboratable):
    """Encrypt-only AES-128. Interface (all `sync`): key, din (128 bits, byte b in bits [8b+7:8b], FIPS order),
    start (one clock; key and din are sampled then, may change afterwards), ready (idle), done (one clock, dout
    valid then and held until the next start)."""
    LATENCY = None          # clocks from start to done (start in clock 0, done in clock LATENCY)

    def __init__(self):
        self.key = Signal(128); self.din = Signal(128); self.start = Signal()
        self.ready = Signal(); self.done = Signal(); self.dout = Signal(128)


class AesCoreLut128(AesCoreBase):
    """One round per clock: 16 data S-boxes + 4 key-schedule S-boxes in LUTs."""
    LATENCY = 11

    def elaborate(self, platform):
        m = Module()
        st = Signal(128); rk = Signal(128); rcon = Signal(8); rnd = Signal(4)   # rnd 0 = idle
        sb = [_sbox(m, b, f"sb{i}") for i, b in enumerate(_bytes(st))]
        sr = [sb[4 * ((i // 4 + i % 4) % 4) + i % 4] for i in range(16)]        # ShiftRows
        mc = sum((_mixcol(sr[4 * c:4 * c + 4]) for c in range(4)), [])
        w = [rk[32 * i:32 * i + 32] for i in range(4)]
        w3 = _bytes(w[3], 4)
        t = Cat(*[_sbox(m, w3[(j + 1) % 4], f"ks{j}") for j in range(4)]) ^ Cat(rcon, C(0, 24))
        n0 = w[0] ^ t; n1 = w[1] ^ n0; n2 = w[2] ^ n1; n3 = w[3] ^ n2
        nrk = Cat(n0, n1, n2, n3)
        last = rnd == 10
        m.d.comb += [self.ready.eq(rnd == 0), self.dout.eq(st)]      # the state register holds the result
        m.d.sync += self.done.eq(0)
        with m.If(self.start & (rnd == 0)):
            m.d.sync += [st.eq(self.din ^ self.key), rk.eq(self.key), rcon.eq(1), rnd.eq(1)]
        with m.Elif(rnd != 0):
            m.d.sync += [rk.eq(nrk), rcon.eq(_xt(rcon)), rnd.eq(Mux(last, 0, rnd + 1)),
                         st.eq(Mux(last, Cat(*sr), Cat(*mc)) ^ nrk), self.done.eq(last)]
        return m


class AesCoreLut32(AesCoreBase):
    """Column-serial: 4 S-boxes in LUTs, used for the key word (clock 0 of a round) and then one state column per
    clock (clocks 1-4). 5 clocks per round, 10 rounds."""
    LATENCY = 51

    def elaborate(self, platform):
        m = Module()
        st = Signal(128); ns = Signal(96); rk = Signal(128); rcon = Signal(8); t = Signal(32)
        rnd = Signal(4); ph = Signal(3)        # rnd 0 idle; ph 0 = key word, 1..4 = column ph-1
        stb = _bytes(st)
        col = ph - 1
        # S-box inputs: key clock -> RotWord(w3); column c -> the ShiftRows bytes of output column c
        sin = []
        for r in range(4):
            sel = Signal(8, name=f"sin{r}")
            with m.Switch(ph):
                with m.Case(0):
                    m.d.comb += sel.eq(rk[96 + 8 * ((r + 1) % 4):96 + 8 * ((r + 1) % 4) + 8])
                for c in range(4):
                    with m.Case(c + 1):
                        m.d.comb += sel.eq(stb[4 * ((c + r) % 4) + r])
            sin.append(sel)
        so = [_sbox(m, sin[r], f"sb{r}") for r in range(4)]
        sow = Cat(*so)
        mc = Cat(*_mixcol(so))
        last = rnd == 10
        w = [rk[32 * i:32 * i + 32] for i in range(4)]
        # key word for column c of this round: w_c' = w_c ^ (c == 0 ? t : w_{c-1}')
        prev = Signal(32)
        with m.Switch(col):
            for c in range(4):
                with m.Case(c):
                    m.d.comb += prev.eq(t if c == 0 else rk[32 * (c - 1):32 * c])   # rk word c-1 already updated
        kw = Signal(32)
        cur = Signal(32)
        with m.Switch(col):
            for c in range(4):
                with m.Case(c):
                    m.d.comb += cur.eq(w[c])
        m.d.comb += kw.eq(cur ^ prev)
        newcol = Mux(last, sow, mc) ^ kw
        m.d.comb += [self.ready.eq(rnd == 0), self.dout.eq(st)]      # the state register holds the result
        m.d.sync += self.done.eq(0)
        with m.If(self.start & (rnd == 0)):
            m.d.sync += [st.eq(self.din ^ self.key), rk.eq(self.key), rcon.eq(1), rnd.eq(1), ph.eq(0)]
        with m.Elif(rnd != 0):
            with m.If(ph == 0):
                m.d.sync += [t.eq(sow ^ Cat(rcon, C(0, 24))), ph.eq(1)]
            with m.Else():
                with m.Switch(col):                    # rk word c becomes this round's word (read by column c+1)
                    for c in range(4):
                        with m.Case(c):
                            m.d.sync += rk[32 * c:32 * c + 32].eq(kw)
                            if c < 3:
                                m.d.sync += ns[32 * c:32 * c + 32].eq(newcol)
                with m.If(ph == 4):
                    m.d.sync += [ph.eq(0), rcon.eq(_xt(rcon)), rnd.eq(Mux(last, 0, rnd + 1)),
                                 st.eq(Cat(ns, newcol)), self.done.eq(last)]
                with m.Else():
                    m.d.sync += ph.eq(ph + 1)
        return m


def _te0():
    """T-table 0 as 32-bit words, row r of the column in bits [8r+7:8r]: (2s, s, s, 3s)."""
    out = []
    for x in range(256):
        s = SBOX[x]
        s2 = ((s << 1) ^ 0x1B) & 0xFF if s & 0x80 else s << 1
        out.append(s2 | s << 8 | s << 16 | (s2 ^ s) << 24)
    return out


def _rot(v, r):
    """Te_r[x] = Te0[x] rotated up by r rows."""
    return ((v << (8 * r)) | (v >> (32 - 8 * r))) & 0xFFFFFFFF if r else v


class AesCoreTbox128(AesCoreBase):
    """One round per clock with T-tables in block RAM: Te_r (r = 0..3) each in two 256x32 memories with two
    synchronous read ports = 16 lookups per clock; the last round takes the S-box octet out of the same lookups.
    The key schedule's 4 S-boxes are LUTs (computed a round ahead)."""
    LATENCY = 11

    def elaborate(self, platform):
        m = Module()
        rk = Signal(128); rcon = Signal(8); rnd = Signal(4)
        tdata = [[None] * 4 for _ in range(4)]          # tdata[r][c]: Te_r lookup for output column c
        addr = [[Signal(8, name=f"ta{r}{c}") for c in range(4)] for r in range(4)]
        te0 = _te0()
        for r in range(4):
            for half in range(2):
                mem = memory.Memory(shape=32, depth=256, init=[_rot(v, r) for v in te0])
                m.submodules[f"te{r}_{half}"] = mem
                for k in range(2):
                    c = 2 * half + k
                    rp = mem.read_port(domain="sync")
                    m.d.comb += rp.addr.eq(addr[r][c])
                    tdata[r][c] = rp.data
        # key schedule input: the key itself in the start clock (rk becomes rk_1), else rk (rk_r -> rk_{r+1})
        idle = rnd == 0
        kin = Mux(idle, self.key, rk)
        kcon = Mux(idle, C(1, 8), rcon)
        w = [kin[32 * i:32 * i + 32] for i in range(4)]
        w3 = _bytes(w[3], 4)
        t = Cat(*[_sbox(m, w3[(j + 1) % 4], f"ks{j}") for j in range(4)]) ^ Cat(kcon, C(0, 24))
        n0 = w[0] ^ t; n1 = w[1] ^ n0; n2 = w[2] ^ n1; n3 = w[3] ^ n2
        nrk = Cat(n0, n1, n2, n3)
        # rk = rk_rnd while round rnd's lookups come out of the block RAM
        mixed = Cat(*[tdata[0][c] ^ tdata[1][c] ^ tdata[2][c] ^ tdata[3][c] for c in range(4)]) ^ rk
        # last round: S(x) for row r sits in Te_r's row (r + 1) % 4
        subb = Cat(*[Cat(*[tdata[r][c][8 * ((r + 1) % 4):8 * ((r + 1) % 4) + 8] for r in range(4)]) for c in range(4)])
        state = Signal(128)                             # the state whose lookups are issued this clock
        m.d.comb += state.eq(Mux(idle, self.din ^ self.key, mixed))
        sb = _bytes(state)
        for r in range(4):
            for c in range(4):
                m.d.comb += addr[r][c].eq(sb[4 * ((c + r) % 4) + r])
        m.d.comb += self.ready.eq(idle)
        m.d.sync += self.done.eq(0)
        with m.If(self.start & idle):
            m.d.sync += [rnd.eq(1), rk.eq(nrk), rcon.eq(2)]
        with m.Elif(~idle):
            m.d.sync += [rk.eq(nrk), rcon.eq(_xt(rcon)), rnd.eq(Mux(rnd == 10, 0, rnd + 1))]
            with m.If(rnd == 10):
                m.d.sync += [self.dout.eq(subb ^ rk), self.done.eq(1)]
        return m


CORES = {"lut32": AesCoreLut32, "lut128": AesCoreLut128, "tbox128": AesCoreTbox128}
