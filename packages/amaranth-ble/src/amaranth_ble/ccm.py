"""AesCcm: Bluetooth LE link-layer AES-CCM in gateware, a memory-mapped peripheral for a soft CPU.

The same job as Nordic's nRF52 CCM peripheral: the CPU puts a link-layer data PDU (header, length, payload) in a
buffer inside the block, writes the session key, packet counter, direction and IV, and starts it; the block
encrypts the payload in place and appends the 4-octet MIC (or decrypts and checks the MIC), and optionally updates
the length octet. A 251-octet PDU takes 1,855 clocks with the default core (455 with either one-round-per-clock
core), 15.5 us at 120 MHz, so both directions fit in the 150 us inter-frame space with room for copying. The 16 ECB registers alone also work as a plain AES-128 encryption block (SMP's
e, ah, c1, s1 and key derivations, HCI_LE_Encrypt).

AES core: `core=` picks one of three encrypt-only AES-128 cores, all with the key schedule computed on the fly
(no key memory; the key register is the only key state):
  "lut32"   column-serial, 4 S-boxes in LUTs shared by data and key schedule: 5 clocks per round (the default)
  "lut128"  1 round per clock, 16 + 4 S-boxes in LUTs
  "tbox128" 1 round per clock, T-tables in block RAM (8 x 256x32 dual-port) + 4 key S-boxes in LUTs

CCM profile (Bluetooth Core spec Vol 6 Part E sections 1-2 (nonce 2.1, blocks 2.2-2.3) / RFC 3610): M = 4 (MIC),
L = 2, nonce = packetCounter (39 bits, 5 octets LSO first) with directionBit in bit 7 of octet 4, then IV (8 octets);
B0 flags 0x49, A_i flags 0x01; AAD = one octet, the PDU header masked (HMASK, 0xE3 = NESN/SN/MD cleared for ACL).

Register map (word index = byte offset / 4 within the block's 4 KB window; 32-bit word accesses):
  0x00-0x0C KEY0..3    W   AES key bytes 4i..4i+3 (byte 4i in [7:0]); also the CCM key (SK). Reads 0.
  0x10-0x1C BLOCK0..3  RW  ECB input block
  0x20      CTRL       W   [1] NEXT: ECB-encrypt BLOCK under KEY. [0] INIT is accepted and does nothing (the key
                           schedule runs per block); kept for drivers written for an expand-then-encrypt core.
  0x24      STATUS     R   [0] READY (nothing running), [1] VALID (RESULT = E(KEY, BLOCK) of the last NEXT)
  0x28      ID         R   0x41455331 "AES1": the ECB register set is present
  0x2C      CAPS       R   0x43434D31 "CCM1": the CCM engine below is present
  0x30-0x3C RESULT0..3 R   ECB result (0 while not VALID)
  0x40      CNT0       RW  packetCounter[31:0]
  0x44      CNT1       RW  [6:0] packetCounter[38:32], [7] directionBit
  0x48      IV0        RW  IV octets 0..3 (octet 0 in [7:0]: an 8-octet IV array as two little-endian words)
  0x4C      IV1        RW  IV octets 4..7
  0x50      CCM_CTRL   W   [0] START, [1] DECRYPT (0 = encrypt), [2] LENUPD (write the length octet back: +4 on
                           encrypt, -4 on decrypt). Ignored while busy.
  0x54      CCM_STATUS R   [0] BUSY, [1] DONE, [2] MIC_OK (decrypt), [3] MIC_FAIL (decrypt), [4] LEN_ERR;
                           [31:16] clocks the last operation took (START write to DONE). DONE..LEN_ERR clear at START.
  0x58      HMASK      RW  [7:0] AAD mask applied to the header octet (reset 0xE3)
  0x5C      IRQ_EN     RW  [0] irq = DONE & IRQ_EN[0] (a level)
  0x400-0x5FC BUF      RW  PDU buffer, 128 words = 512 bytes, byte 4i+j in word i bits [8j+7:8j]:
                           byte 0 header, byte 1 length, payload from byte 2, MIC after the payload (the on-air PDU
                           layout, so a receive capture or a transmit buffer copies across word by word). CPU writes
                           while BUSY are dropped; reads while BUSY return whichever word the engine is addressing
                           (undefined).

Byte order: word i of KEY / BLOCK / RESULT carries bytes 4i..4i+3 of the FIPS-197 byte string with byte 4i in bits
[7:0], which is what four 32-bit loads or stores of a 16-byte buffer give on a little-endian CPU.

CCM operation (START): reads header and length from BUF word 0. Encrypt: payload length = length (0..251), the
payload is encrypted in place and the 4-octet MIC written after it (length 0: nothing is done, no MIC, as the
spec's unencrypted empty PDU; length > 251: LEN_ERR). Decrypt: payload length = length - 4 (length 0: nothing done,
DONE with neither MIC flag; 1..3: LEN_ERR), the payload is decrypted in place and the received MIC compared ->
MIC_OK or MIC_FAIL (the plaintext is left in BUF either way, as nRF's CCM does). The ECB path shares the AES core:
NEXT while a CCM operation runs waits for it (and vice versa: START waits for a running NEXT).

Bus: `sync` domain (wrap in a DomainRenamer for the CPU's clock); addr = word index within the 4 KB window (10
bits), wdata, we, re (one clock per access); rdata is valid in the clock AFTER the access (registers and BUF alike:
BUF is block RAM). Word accesses only (no byte enables). No wait states. Registers decode addr[4:0] (they alias
every 32 words below 0x100); addr[8] selects BUF. `ccm_ref` / `ble_nonce` / `aes128_encrypt` are pure-Python
references (FIPS-197, RFC 3610) for tests and firmware models.
"""
from amaranth import *
from amaranth.lib import memory

AES_ID = 0x41455331                 # "AES1": the ECB register set
CCM_ID = 0x43434D31                 # "CCM1": the CCM engine

# word indices
KEY0, BLOCK0, CTRL, STATUS, ID, CAPS, RESULT0 = 0, 4, 8, 9, 10, 11, 12
CNT0, CNT1, IV0, IV1, CCM_CTRL, CCM_STATUS, HMASK, IRQ_EN = 16, 17, 18, 19, 20, 21, 22, 23
BUF0, BUF_WORDS = 0x100, 128
CTRL_INIT, CTRL_NEXT = 1, 2
ST_READY, ST_VALID = 1, 2
CC_START, CC_DECRYPT, CC_LENUPD = 1, 2, 4
CS_BUSY, CS_DONE, CS_MIC_OK, CS_MIC_FAIL, CS_LEN_ERR = 1, 2, 4, 8, 16
HMASK_RESET = 0xE3
MAX_ENC_LEN = 251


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


class AesCcm(Elaboratable):
    """The peripheral: ECB registers (Aes128-compatible) + the BLE CCM engine + the PDU buffer."""
    def __init__(self, core="lut32"):
        assert core in CORES, core
        self.core_name = core
        self.addr = Signal(10); self.wdata = Signal(32); self.we = Signal(); self.re = Signal()
        self.rdata = Signal(32)
        self.irq = Signal()
        self.busy = Signal()            # CCM engine running (probe)

    def ports(self):
        return [self.addr, self.wdata, self.we, self.re, self.rdata, self.irq, self.busy]

    def elaborate(self, platform):
        m = Module()
        core = CORES[self.core_name]()
        m.submodules.core = core

        we = self.we; wa = self.addr; wd = self.wdata
        # decode: addr[8] = BUF (0x100-0x17F); registers decode addr[4:0] only (they alias below 0x100: the bus decoder's
        # page select already gates we / re, and a shallow decode keeps the read mux to a few LUT levels)
        def rw(i):
            return we & ~wa[8] & (wa[0:5] == i)
        key = Signal(128); blk = Signal(128); valid = Signal()
        cnt = Signal(40); iv = Signal(64); hmask = Signal(8, init=HMASK_RESET); irq_en = Signal()
        for i in range(4):
            with m.If(rw(KEY0 + i)): m.d.sync += key[32 * i:32 * i + 32].eq(wd)
            with m.If(rw(BLOCK0 + i)): m.d.sync += blk[32 * i:32 * i + 32].eq(wd)
        with m.If(rw(CNT0)): m.d.sync += cnt[0:32].eq(wd)
        with m.If(rw(CNT1)): m.d.sync += cnt[32:40].eq(wd[0:8])
        with m.If(rw(IV0)): m.d.sync += iv[0:32].eq(wd)
        with m.If(rw(IV1)): m.d.sync += iv[32:64].eq(wd)
        with m.If(rw(HMASK)): m.d.sync += hmask.eq(wd[0:8])
        with m.If(rw(IRQ_EN)): m.d.sync += irq_en.eq(wd[0])

        # ---- PDU buffer: one write port, one synchronous read port (simple dual-port block RAM) --------------------
        m.submodules.buf = buf = memory.Memory(shape=32, depth=BUF_WORDS, init=[])
        bw = buf.write_port(granularity=8)
        br = buf.read_port(domain="sync")
        e_waddr = Signal(7); e_wdata = Signal(32); e_wen = Signal(4)
        e_raddr = Signal(7)
        busy = Signal()
        cpu_buf = wa[8]
        m.d.comb += [
            bw.addr.eq(Mux(busy, e_waddr, wa[0:7])),
            bw.data.eq(Mux(busy, e_wdata, wd)),
            bw.en.eq(Mux(busy, e_wen, Mux(we & cpu_buf, 0xF, 0))),
            br.addr.eq(Mux(busy, e_raddr, wa[0:7])),
        ]

        # ---- the AES core is shared by the ECB path and the engine ------------------------------------------------
        ecb_pend = Signal(); ecb_run = Signal()
        e_start = Signal(); e_din = Signal(128)
        m.d.comb += core.key.eq(key)
        with m.If(rw(CTRL) & wd[1]):
            m.d.sync += [ecb_pend.eq(1), valid.eq(0)]
        ecb_go = ecb_pend & core.ready & ~busy & ~ecb_run
        m.d.comb += [core.start.eq(ecb_go | e_start), core.din.eq(Mux(busy, e_din, blk))]
        with m.If(ecb_go):
            m.d.sync += [ecb_pend.eq(0), ecb_run.eq(1)]
        with m.If(ecb_run & core.done):
            m.d.sync += [ecb_run.eq(0), valid.eq(1)]   # RESULT = core.dout until the core runs again

        # ---- CCM engine -------------------------------------------------------------------------------------------
        decrypt = Signal(); lenupd = Signal()
        done = Signal(); mic_ok = Signal(); mic_fail = Signal(); len_err = Signal(); clocks = Signal(16)
        hdr = Signal(8); plen = Signal(8); nblk = Signal(5); blk_i = Signal(5); lenb = Signal(8)
        x = Signal(128)                     # CBC-MAC chaining value
        inb = Signal(128)                   # block read from BUF
        win = Signal(160)                   # 5-word read window
        rd_n = Signal(3); rv_n = Signal(3); rd_go = Signal(); rd_valid = Signal()
        wr_n = Signal(3); wr_go = Signal(); wsel = Signal(2)     # what is written: 0 block, 1 MIC, 2 length octet
        wbase = Signal(7); rbase = Signal(7); rlane = Signal(2); wlane = Signal(2)
        aes_wait = Signal()
        start_req = Signal()
        # nonce octets: cnt[7:0], cnt[15:8], cnt[23:16], cnt[31:24], cnt[38:32] | dir << 7 (= CNT1[7:0]), IV[0..7]
        nonce = Cat(cnt, iv)                # 13 octets = 104 bits, octet k in bits [8k+7:8k]

        def be16(v):                        # a 16-bit value as two octets, big-endian (CCM length / counter field)
            return Cat(v[8:16], v[0:8])

        b0 = Cat(C(0x49, 8), nonce, be16(Cat(plen, C(0, 8))))
        def a_i(i):
            return Cat(C(0x01, 8), nonce, be16(Cat(i, C(0, 16 - len(i)))))
        aad = hdr & hmask
        b1 = Cat(C(0x00, 8), C(0x01, 8), aad, C(0, 104))

        # remaining bytes in this block, byte mask
        remain = Signal(9)
        m.d.comb += remain.eq(plen - Cat(C(0, 4), blk_i - 1))
        kmask = Signal(16)                  # registered in CTR (blk_i is stable for the whole block)
        kmask_next = Cat(*[remain > j for j in range(16)])
        kmask_bits = Cat(*[kmask[j].replicate(8) for j in range(16)])

        # 5-word window read from word rbase. A payload block starts at byte 2 + 16 k, always lane 2 of its first
        # word, so it is a fixed slice of the window; only the 4 MIC octets (decrypt) sit at a variable lane.
        m.d.comb += e_raddr.eq(rbase + rd_n)
        m.d.sync += rd_valid.eq(rd_go & (rd_n < 5))
        with m.If(rd_go & (rd_n < 5)):
            m.d.sync += rd_n.eq(rd_n + 1)
        with m.If(rd_valid):
            m.d.sync += [win.eq(Cat(win[32:160], br.data)), rv_n.eq(rv_n + 1)]
        read_done = rv_n == 5
        m.d.comb += inb.eq(win[16:144])
        mic_in = Signal(32)
        with m.Switch(rlane):
            for ln in range(4):
                with m.Case(ln):
                    m.d.comb += mic_in.eq(win[8 * ln:8 * ln + 32])

        def start_read(byte_addr):
            m.d.sync += [rbase.eq(byte_addr[2:9]), rlane.eq(byte_addr[0:2]), rd_n.eq(0), rv_n.eq(0), rd_go.eq(1)]

        def start_write(byte_addr, sel):
            m.d.sync += [wbase.eq(byte_addr[2:9]), wlane.eq(byte_addr[0:2]), wsel.eq(sel), wr_n.eq(0), wr_go.eq(1)]

        def aes(din):
            m.d.comb += [e_start.eq(1), e_din.eq(din)]

        s_ks = Signal(128)                  # keystream block S_i
        blk_byte = Signal(9)                # byte address of block blk_i: 2 + 16 (blk_i - 1)
        m.d.comb += blk_byte.eq(2 + Cat(C(0, 4), blk_i - 1))
        mic_byte = Signal(9)
        m.d.comb += mic_byte.eq(2 + plen)

        with m.If(rw(CCM_CTRL) & wd[0] & ~busy):
            m.d.sync += [start_req.eq(1), decrypt.eq(wd[1]), lenupd.eq(wd[2])]
        m.d.comb += [self.busy.eq(busy), self.irq.eq(done & irq_en)]
        with m.If(busy):
            m.d.sync += clocks.eq(clocks + 1)

        outb = inb ^ s_ks
        ptxt = Mux(decrypt, outb, inb) & kmask_bits
        tag = (x ^ s_ks)[0:32]
        newlen = Mux(decrypt, lenb - 4, lenb + 4)[0:8]

        # 5-word window write at word wbase; the sources are stable while it runs (inb, s_ks, x, kmask)
        wvec = Signal(160); wmask = Signal(20)
        with m.Switch(wsel):
            with m.Case(0):                         # payload block at lane 2, bytes past the payload masked
                m.d.comb += [wvec.eq(Cat(C(0, 16), outb, C(0, 16))), wmask.eq(Cat(C(0, 2), kmask, C(0, 2)))]
            with m.Case(1):                         # MIC (encrypt) at a variable lane
                with m.Switch(wlane):
                    for ln in range(4):
                        with m.Case(ln):
                            m.d.comb += [wvec.eq(Cat(C(0, 8 * ln), tag)), wmask.eq(C(0xF, 4) << ln)]
            with m.Default():                       # length octet: word 0, byte 1
                m.d.comb += [wvec.eq(Cat(C(0, 8), newlen)), wmask.eq(0b10)]
        m.d.comb += [e_waddr.eq(wbase + wr_n), e_wdata.eq(wvec.word_select(wr_n, 32)),
                     e_wen.eq(Mux(wr_go & (wr_n < 5), wmask.word_select(wr_n, 4), 0))]
        with m.If(wr_go & (wr_n < 5)):
            m.d.sync += wr_n.eq(wr_n + 1)
        write_done = wr_n == 5

        with m.FSM():
            with m.State("IDLE"):
                with m.If(start_req & core.ready & ~ecb_pend & ~ecb_run):
                    m.d.sync += [start_req.eq(0), busy.eq(1), clocks.eq(1), done.eq(0), mic_ok.eq(0), valid.eq(0),
                                 mic_fail.eq(0), len_err.eq(0), rd_go.eq(0), wr_go.eq(0), rbase.eq(0), rd_n.eq(0)]
                    m.next = "HDR_RD"
            with m.State("HDR_RD"):                # read BUF word 0 (header, length)
                m.next = "HDR"
            with m.State("HDR"):
                lb = br.data[8:16]
                m.d.sync += [hdr.eq(br.data[0:8]), lenb.eq(lb)]
                pl = Mux(decrypt, lb - 4, lb)[0:8]
                m.d.sync += [plen.eq(pl), nblk.eq((pl + 15)[4:9]), blk_i.eq(1)]
                with m.If(lb == 0):
                    m.next = "FINISH"
                with m.Elif(Mux(decrypt, lb < 4, lb > MAX_ENC_LEN)):
                    m.d.sync += len_err.eq(1)
                    m.next = "FINISH"
                with m.Else():
                    m.next = "B0"
            with m.State("B0"):
                aes(b0)
                m.next = "B0_W"
            with m.State("B0_W"):
                with m.If(core.done):
                    m.d.sync += x.eq(core.dout)
                    m.next = "B1"
            with m.State("B1"):
                aes(x ^ b1)
                m.next = "B1_W"
            with m.State("B1_W"):
                with m.If(core.done):
                    m.d.sync += x.eq(core.dout)
                    m.next = "B1_NEXT"
            with m.State("B1_NEXT"):
                with m.If(nblk == 0):
                    m.next = "A0"
                with m.Else():
                    m.next = "CTR"
            with m.State("CTR"):                    # S_i = E(A_i) while block i is read
                aes(a_i(blk_i))
                start_read(blk_byte)
                m.d.sync += kmask.eq(kmask_next)
                m.d.sync += wr_go.eq(0)
                m.next = "CTR_W"
            with m.State("CTR_W"):
                with m.If(core.done):
                    m.d.sync += s_ks.eq(core.dout)
                with m.If((core.done | aes_wait) & read_done):
                    m.d.sync += aes_wait.eq(0)
                    m.next = "MAC"
                with m.Elif(core.done):
                    m.d.sync += aes_wait.eq(1)
            with m.State("MAC"):                    # X = E(X ^ P_i) while out_i is written
                aes(x ^ ptxt)
                start_write(blk_byte, 0)
                m.d.sync += rd_go.eq(0)
                m.next = "MAC_W"
            with m.State("MAC_W"):
                with m.If(core.done):
                    m.d.sync += x.eq(core.dout)
                with m.If((core.done | aes_wait) & write_done):
                    m.d.sync += [aes_wait.eq(0), blk_i.eq(blk_i + 1)]
                    m.next = "NEXT_BLK"
                with m.Elif(core.done):
                    m.d.sync += aes_wait.eq(1)
            with m.State("NEXT_BLK"):
                with m.If(blk_i > nblk):
                    m.next = "A0"
                with m.Else():
                    m.next = "CTR"
            with m.State("A0"):                     # S_0 = E(A_0); decrypt: read the received MIC meanwhile
                aes(a_i(C(0, 5)))
                start_read(mic_byte)
                m.d.sync += wr_go.eq(0)
                m.next = "A0_W"
            with m.State("A0_W"):
                with m.If(core.done):
                    m.d.sync += s_ks.eq(core.dout)
                with m.If((core.done | aes_wait) & read_done):
                    m.d.sync += aes_wait.eq(0)
                    m.next = "MIC"
                with m.Elif(core.done):
                    m.d.sync += aes_wait.eq(1)
            with m.State("MIC"):
                m.d.sync += rd_go.eq(0)
                with m.If(decrypt):
                    m.d.sync += [mic_ok.eq(mic_in == tag), mic_fail.eq(mic_in != tag)]
                    m.next = "LEN"
                with m.Else():
                    start_write(mic_byte, 1)
                    m.next = "MIC_W"
            with m.State("MIC_W"):
                with m.If(write_done):
                    m.next = "LEN"
            with m.State("LEN"):                    # length octet back: +4 / -4
                with m.If(lenupd):
                    start_write(C(0, 9), 2)
                    m.next = "LEN_W"
                with m.Else():
                    m.next = "FINISH"
            with m.State("LEN_W"):
                with m.If(write_done):
                    m.next = "FINISH"
            with m.State("FINISH"):
                m.d.sync += [busy.eq(0), done.eq(1), wr_go.eq(0), rd_go.eq(0)]
                m.next = "IDLE"

        # ---- read side: registered, valid the clock after the access ----------------------------------------------
        sel_buf = Signal()
        regval = Signal(32)
        with m.Switch(wa[0:5]):
            for i in range(4):
                with m.Case(BLOCK0 + i): m.d.comb += regval.eq(blk[32 * i:32 * i + 32])
                with m.Case(RESULT0 + i): m.d.comb += regval.eq(Mux(valid, core.dout[32 * i:32 * i + 32], 0))
            with m.Case(STATUS):
                m.d.comb += regval.eq(Cat(~ecb_pend & ~ecb_run & ~busy & ~start_req, valid & ~ecb_pend & ~ecb_run))
            with m.Case(ID): m.d.comb += regval.eq(AES_ID)
            with m.Case(CAPS): m.d.comb += regval.eq(CCM_ID)
            with m.Case(CNT0): m.d.comb += regval.eq(cnt[0:32])
            with m.Case(CNT1): m.d.comb += regval.eq(cnt[32:40])
            with m.Case(IV0): m.d.comb += regval.eq(iv[0:32])
            with m.Case(IV1): m.d.comb += regval.eq(iv[32:64])
            with m.Case(CCM_STATUS):
                m.d.comb += regval.eq(Cat(busy | start_req, done, mic_ok, mic_fail, len_err, C(0, 11), clocks))
            with m.Case(HMASK): m.d.comb += regval.eq(hmask)
            with m.Case(IRQ_EN): m.d.comb += regval.eq(irq_en)
        reg_q = Signal(32)
        with m.If(self.re):
            m.d.sync += [sel_buf.eq(cpu_buf), reg_q.eq(regval)]
        m.d.comb += self.rdata.eq(Mux(sel_buf, br.data, reg_q))
        return m


# ---- pure-Python CCM reference (tests, firmware models) -------------------------------------------------------------
def ble_nonce(counter, direction, iv):
    """13-octet CCM nonce: packetCounter (39 bits, LSO first) with directionBit in bit 7 of octet 4, then IV."""
    assert 0 <= counter < 1 << 39 and direction in (0, 1) and len(iv) == 8
    return (counter | direction << 39).to_bytes(5, "little") + bytes(iv)


def ccm_ref(key, nonce, aad, payload, mic=None):
    """RFC 3610 CCM with M = 4, L = 2, a 1-octet AAD (BLE). Encrypt (mic None) -> (ciphertext, mic);
    decrypt (mic given) -> (plaintext, mic_ok)."""
    key, payload, n = bytes(key), bytes(payload), len(payload)
    E = lambda b: aes128_encrypt(key, b)
    xor = lambda a, b: bytes(p ^ q for p, q in zip(a, b))
    ks = [E(bytes([1]) + nonce + i.to_bytes(2, "big")) for i in range((n + 15) // 16 + 1)]
    stream = b"".join(ks[1:])[:n]
    plain = payload if mic is None else xor(payload, stream)
    x = E(bytes([0x49]) + nonce + n.to_bytes(2, "big"))
    x = E(xor(x, bytes([0, 1, aad]) + bytes(13)))
    for k in range(0, n, 16):
        x = E(xor(x, plain[k:k + 16].ljust(16, b"\0")))
    tag = xor(x[:4], ks[0][:4])
    if mic is None:
        return xor(plain, stream), tag
    return plain, tag == bytes(mic)


# ---- Bluetooth Core spec v5.4 Vol 6 Part C section 1 "Encryption sample data", as FIPS-197 byte strings ------------
# The spec prints LTK and SK MSO-first in the HCI parameters and "LSO to MSO" in the derivation. The AES input of
# e(LTK, SKD) is the spec's MSO-to-LSO 128-bit value as the FIPS-197 byte string; these are those strings, and the
# tests assert the published results with them.
SAMPLE_LTK = bytes.fromhex("4C68384139F574D836BCF34E9DFB01BF")
SAMPLE_SKD = bytes.fromhex("0213243546576879ACBDCEDFE0F10213")
SAMPLE_SK = bytes.fromhex("99AD1B5226A37E3E058E3B8E27C2C666")       # e(SAMPLE_LTK, SAMPLE_SKD), the CCM key
SAMPLE_IV = bytes.fromhex("24ABDCBABEBAAFDE")                        # "IV (LSO to MSO)"
# (name, packetCounter, directionBit, clear PDU hex, encrypted PDU hex): header, length, payload [, MIC]
SAMPLE_PDUS = [
    ("LL_START_ENC_RSP1", 0, 1, "0f0106", "0f059fcda7f448"),
    ("LL_START_ENC_RSP2", 0, 0, "070106", "0705a34c13a415"),
    ("LL_DATA1", 1, 1,
     "0e1b" "1700636465666768696a6b6c6d6e6f7071313233343536373839" "30",
     "0e1f" "7a70d66415226df26b17839a060405596bd6564f796b5b9ce6ff32" "f75a6d33"),
    ("LL_DATA2", 1, 0,
     "061b" "1700373635343332313041424344454647" "48494a4b4c4d4e4f5051",
     "061f" "f38881e7bd94c9c369b9a66846dd4786aa8c39ce540d0dae3adcdf" "89b96088"),
]
