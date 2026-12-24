"""AesCcm (amaranth_ble.ccm) in Amaranth's simulator, through its register interface as a CPU sees it:
the Core spec's LE encryption sample data (Vol 6 Part C section 1, all four packets, both directions, plus the
HCI_LE_Encrypt SK derivation), the SMP `ah` sample (Vol 3 Part H Appendix D.7) through the ECB path, random PDUs
against the Python reference (itself checked against `cryptography`'s AESCCM, in-process or through a system
python3 that has it), length edges, MIC rejection, LEN_ERR, the clock counts, and the emitted Verilog in Icarus.
Run: python -m pytest tests/test_ccm.py   (AESCCM_CORES=lut32,lut128,tbox128 to choose cores; default all three)"""
import json, os, random, shutil, subprocess

import pytest
from amaranth.sim import Simulator

from amaranth_ble.ccm import (AesCcm, CORES, ccm_ref, ble_nonce, KEY0, BLOCK0, CTRL, STATUS, ID, CAPS, RESULT0,
                               CNT0, CNT1, IV0, IV1, CCM_CTRL, CCM_STATUS, HMASK, IRQ_EN, BUF0, CTRL_NEXT, ST_VALID,
                               CC_START, CC_DECRYPT, CC_LENUPD, CS_BUSY, CS_DONE, CS_MIC_OK, CS_MIC_FAIL, CS_LEN_ERR,
                               AES_ID, CCM_ID, aes128_encrypt, SAMPLE_LTK, SAMPLE_SKD, SAMPLE_SK, SAMPLE_IV,
                               SAMPLE_PDUS)

CORE_LIST = [c for c in os.environ.get("AESCCM_CORES", ",".join(CORES)).split(",") if c]

# ---- Core spec v5.4 Vol 6 Part C section 1 "Encryption sample data" (values as printed there) ----------------------
SKD = bytes.fromhex("13 02 F1 E0 DF CE BD AC 79 68 57 46 35 24 13 02".replace(" ", ""))   # LSO to MSO
SK_LSO = bytes.fromhex("66C6C2278E3B8E053E7EA326521BAD99")             # "SK (LSO to MSO)"
IV = SAMPLE_IV
SPEC_PDUS = SAMPLE_PDUS                  # (name, packetCounter, directionBit, clear PDU, encrypted PDU)
# SMP ah (Vol 3 Part H D.7): IRK 0xec0234a357c8ad05341010a60a397d9b, prand 0x708194 -> 0x0dfbaa
AH_IRK = bytes.fromhex("ec0234a357c8ad05341010a60a397d9b")
AH_PRAND, AH_HASH = 0x708194, 0x0dfbaa


def words(b):
    b = bytes(b) + b"\0" * (-len(b) % 4)
    return [int.from_bytes(b[k:k + 4], "little") for k in range(0, len(b), 4)]


def unwords(w):
    return b"".join(x.to_bytes(4, "little") for x in w)


class Bus:
    """The soft core's view: word writes, word reads (data the clock after), STATUS polls."""
    def __init__(self, ctx, dut):
        self.ctx, self.dut = ctx, dut

    async def wr(self, a, d):
        c = self.ctx
        c.set(self.dut.addr, a); c.set(self.dut.wdata, d & 0xFFFFFFFF); c.set(self.dut.we, 1)
        await c.tick()
        c.set(self.dut.we, 0)

    async def rd(self, a):
        c = self.ctx
        c.set(self.dut.addr, a); c.set(self.dut.re, 1)
        await c.tick()
        c.set(self.dut.re, 0)
        return c.get(self.dut.rdata)

    async def key(self, k):
        for i, w in enumerate(words(k)):
            await self.wr(KEY0 + i, w)

    async def ecb(self, k, blk):
        await self.key(k)
        for i, w in enumerate(words(blk)):
            await self.wr(BLOCK0 + i, w)
        await self.wr(CTRL, CTRL_NEXT)
        while not (await self.rd(STATUS)) & ST_VALID:
            pass
        return unwords([await self.rd(RESULT0 + i) for i in range(4)])

    async def put(self, data, at=0):
        for i, w in enumerate(words(data)):
            await self.wr(BUF0 + at + i, w)

    async def get(self, n, at=0):
        return unwords([await self.rd(BUF0 + at + i) for i in range((n + 3) // 4)])[:n]

    async def ccm(self, pdu, counter, direction, iv, decrypt, lenupd=True, fill=None):
        """Load a PDU (header, length, payload[, MIC]) into BUF, run CCM, return (status, BUF bytes, clocks from the
        CCM_CTRL write to DONE visible in a CCM_STATUS read, the clock counter field)."""
        if fill is not None:
            await self.put(fill)
        await self.put(pdu)
        await self.wr(CNT0, counter & 0xFFFFFFFF)
        await self.wr(CNT1, (counter >> 32) & 0x7F | direction << 7)
        await self.wr(IV0, words(iv)[0]); await self.wr(IV1, words(iv)[1])
        await self.wr(CCM_CTRL, CC_START | (CC_DECRYPT if decrypt else 0) | (CC_LENUPD if lenupd else 0))
        clocks = 1
        while True:
            st = await self.rd(CCM_STATUS)
            clocks += 1
            if not st & CS_BUSY:
                break
        assert st & CS_DONE
        return st, await self.get(len(pdu) + 8), clocks, st >> 16


def run(core, body):
    dut = AesCcm(core=core)
    out = {}

    async def tb(ctx):
        out["r"] = await body(Bus(ctx, dut))

    sim = Simulator(dut)
    sim.add_clock(1 / 120e6)
    sim.add_testbench(tb)
    sim.run()
    return out["r"]


def _crypto_check(vectors):
    """[(key, nonce, aad, payload)] -> [ciphertext + tag hex] from cryptography's AESCCM (tag 4), or None."""
    code = ("import json,sys\nfrom cryptography.hazmat.primitives.ciphers.aead import AESCCM\n"
            "v=json.load(sys.stdin)\nprint(json.dumps([AESCCM(bytes.fromhex(k),tag_length=4).encrypt("
            "bytes.fromhex(n),bytes.fromhex(p),bytes.fromhex(a)).hex() for k,n,a,p in v]))\n")
    data = json.dumps([[k.hex(), n.hex(), bytes([a]).hex(), p.hex()] for k, n, a, p in vectors])
    try:
        import cryptography  # noqa: F401
        exe = None
    except ImportError:
        exe = shutil.which("python3")
    try:
        import sys
        r = subprocess.run([exe or sys.executable, "-I", "-c", code], input=data, capture_output=True, text=True,
                           timeout=60)
    except (OSError, subprocess.TimeoutExpired):
        return None
    if r.returncode:
        return None
    return json.loads(r.stdout)


def test_reference_against_spec_and_cryptography():
    assert aes128_encrypt(LTK_AES(), SKD_AES()) == SK_AES() and SK_AES()[::-1] == SK_LSO
    assert int.from_bytes(aes128_encrypt(AH_IRK, bytes(13) + AH_PRAND.to_bytes(3, "big"))[-3:], "big") == AH_HASH
    assert SKD_AES() == SKD[::-1]
    for name, ctr, d, clear, enc in SPEC_PDUS:
        c, e = bytes.fromhex(clear), bytes.fromhex(enc)
        ct, tag = ccm_ref(SK_AES(), ble_nonce(ctr, d, IV), c[0] & 0xE3, c[2:])
        assert e[2:] == ct + tag, name
        pt, ok = ccm_ref(SK_AES(), ble_nonce(ctr, d, IV), e[0] & 0xE3, e[2:-4], e[-4:])
        assert ok and pt == c[2:], name
    rng = random.Random(1)
    vec = [(rng.randbytes(16), rng.randbytes(13), rng.randrange(256), rng.randbytes(rng.choice([0, 1, 15, 16, 17, 27,
            rng.randrange(252)]))) for _ in range(300)]
    got = _crypto_check(vec)
    if got is None:
        pytest.skip("no python with cryptography (reference checked against the spec sample data only)")
    for (k, n, a, p), g in zip(vec, got):
        ct, tag = ccm_ref(k, n, a, p)
        assert (ct + tag).hex() == g


# FIPS-197 byte strings of the sample data (amaranth_ble.ccm explains the byte order)
def LTK_AES():
    return SAMPLE_LTK


def SKD_AES():
    return SAMPLE_SKD


def SK_AES():
    return SAMPLE_SK                    # = "SK (LSO to MSO)" reversed; the CCM section's SK


@pytest.mark.parametrize("core", CORE_LIST)
def test_spec_sample_data(core):
    async def body(b):
        assert await b.rd(ID) == AES_ID and await b.rd(CAPS) == CCM_ID
        assert await b.rd(HMASK) == 0xE3
        sk = await b.ecb(LTK_AES(), SKD_AES())              # HCI_LE_Encrypt sample: SK = e(LTK, SKD)
        assert sk == SK_AES() and sk[::-1] == SK_LSO
        ah = await b.ecb(AH_IRK, bytes(13) + AH_PRAND.to_bytes(3, "big"))
        assert int.from_bytes(ah[-3:], "big") == AH_HASH
        await b.key(SK_AES())
        out = []
        for name, ctr, d, clear, enc in SPEC_PDUS:
            c, e = bytes.fromhex(clear), bytes.fromhex(enc)
            st, buf, clk, _ = await b.ccm(c, ctr, d, IV, decrypt=False, fill=bytes(264))
            assert st & (CS_MIC_OK | CS_MIC_FAIL | CS_LEN_ERR) == 0
            assert buf[:len(e)] == e, (name, buf[:len(e)].hex())
            assert buf[len(e):] == bytes(len(buf) - len(e))        # nothing written past the MIC
            st, buf, clk, _ = await b.ccm(e, ctr, d, IV, decrypt=True)
            assert st & CS_MIC_OK and not st & CS_MIC_FAIL, name
            assert buf[:len(c)] == c and buf[len(c):len(e)] == e[len(c):], name   # MIC octets left in place
            out.append(name)
        return out
    assert len(run(core, body)) == 4


@pytest.mark.parametrize("core", CORE_LIST)
def test_random_and_edges(core):
    rng = random.Random(hash(core) & 0xFFFF)
    lens = [0, 1, 2, 3, 4, 13, 15, 16, 17, 27, 31, 32, 33, 100, 250, 251]
    n_rand = 6 if core == "lut32" else 10
    cases = [(n, rng.randbytes(16), rng.randrange(1 << 39), rng.randrange(2), rng.randbytes(8), rng.randrange(256))
             for n in lens + [rng.randrange(252) for _ in range(n_rand)]]

    async def body(b):
        cur_key = None
        for n, k, ctr, d, iv, hdr in cases:
            if k != cur_key:
                await b.key(k)
                cur_key = k
            hmask = rng.choice([0xE3, 0xFF, 0x03])
            await b.wr(HMASK, hmask)
            pl = rng.randbytes(n)
            guard = rng.randbytes(264)
            pdu = bytes([hdr, n]) + pl
            st, buf, _, _ = await b.ccm(pdu, ctr, d, iv, decrypt=False, fill=guard)
            if n == 0:
                assert st & 0x1F == CS_DONE and buf[:2] == pdu[:2]       # empty PDU: untouched, no MIC
                continue
            ct, tag = ccm_ref(k, ble_nonce(ctr, d, iv), hdr & hmask, pl)
            assert buf[0] == hdr and buf[1] == n + 4
            assert buf[2:2 + n + 4] == ct + tag, n
            tail = 2 + n + 4
            assert buf[tail:] == guard[tail:len(buf)]                    # guard bytes untouched
            enc = buf[:tail]
            st, buf, _, _ = await b.ccm(enc, ctr, d, iv, decrypt=True)
            assert st & CS_MIC_OK and buf[:2 + n] == pdu[:1] + bytes([n]) + pl
            # tamper: one bit anywhere in payload/MIC or in an AAD-covered header bit -> MIC_FAIL
            bad = bytearray(enc)
            pos = rng.randrange(2, tail)
            bad[pos] ^= 1 << rng.randrange(8)
            st, _, _, _ = await b.ccm(bytes(bad), ctr, d, iv, decrypt=True)
            assert st & CS_MIC_FAIL and not st & CS_MIC_OK
            # a masked header bit (SN, NESN, MD under 0xE3) does not change the MIC
            if hmask == 0xE3:
                bad = bytearray(enc); bad[0] ^= 0x1C
                st, _, _, _ = await b.ccm(bytes(bad), ctr, d, iv, decrypt=True)
                assert st & CS_MIC_OK
            # wrong counter or direction -> MIC_FAIL
            st, _, _, _ = await b.ccm(enc, ctr ^ 1, d, iv, decrypt=True)
            assert st & CS_MIC_FAIL
        # length errors: decrypt length 1..3, encrypt length 252..255; decrypt length 0 = nothing to do
        for ln, dec in ((1, True), (3, True), (252, False), (255, False)):
            st, buf, _, _ = await b.ccm(bytes([0x02, ln]), 0, 0, bytes(8), decrypt=dec)
            assert st & CS_LEN_ERR and buf[1] == ln
        st, _, _, _ = await b.ccm(bytes([0x02, 0]), 0, 0, bytes(8), decrypt=True)
        assert st & 0x1F == CS_DONE
        # LENUPD off: the length octet stays
        await b.key(bytes(16))
        st, buf, _, _ = await b.ccm(bytes([0x02, 5]) + b"hello", 7, 1, bytes(8), decrypt=False, lenupd=False)
        assert buf[1] == 5
        return True
    assert run(core, body)


@pytest.mark.parametrize("core", CORE_LIST)
def test_interlocks_and_irq(core):
    """ECB NEXT during a CCM run waits for it; IRQ follows DONE & IRQ_EN; BUF writes while busy are dropped."""
    async def body(b):
        k = bytes(range(16))
        await b.key(k)
        await b.wr(IRQ_EN, 1)
        await b.put(bytes([0x02, 100]) + bytes(100))
        await b.wr(CCM_CTRL, CC_START | CC_LENUPD)
        for i, w in enumerate(words(b"\x11" * 16)):
            await b.wr(BLOCK0 + i, w)
        await b.wr(CTRL, CTRL_NEXT)                       # queued behind the CCM run
        await b.wr(BUF0 + 10, 0xDEADBEEF)                 # dropped (busy)
        assert b.ctx.get(b.dut.irq) == 0
        while (await b.rd(CCM_STATUS)) & CS_BUSY:
            pass
        while not (await b.rd(STATUS)) & ST_VALID:
            pass
        r = unwords([await b.rd(RESULT0 + i) for i in range(4)])
        assert r == aes128_encrypt(k, b"\x11" * 16)
        assert b.ctx.get(b.dut.irq) == 1
        buf = await b.get(106)
        ct, tag = ccm_ref(k, ble_nonce(0, 0, bytes(8)), 0x02, bytes(100))
        assert buf == bytes([0x02, 104]) + ct + tag
        await b.wr(CCM_CTRL, CC_START)                    # a new START clears DONE -> irq drops
        assert (await b.rd(CCM_STATUS)) & CS_BUSY
        return True
    assert run(core, body)


def cycle_table(cores=tuple(CORES)):
    """Clocks from the CCM_CTRL write to DONE (the engine's own counter) per core and payload length."""
    out = {}
    for core in cores:
        async def body(b):
            await b.key(bytes(16))
            r = {}
            for n in (1, 27, 251):
                _, _, _, enc = await b.ccm(bytes([2, n]) + bytes(n), 0, 0, bytes(8), decrypt=False)
                _, _, _, dec = await b.ccm(bytes([2, n + 4]) + bytes(n + 4), 0, 0, bytes(8), decrypt=True)
                r[n] = (enc, dec)
            sk = await b.ecb(bytes(16), bytes(16))
            return r
        out[core] = run(core, body)
    return out


@pytest.mark.parametrize("core", CORE_LIST)
def test_cycles(core):
    lat = CORES[core].LATENCY
    r = cycle_table((core,))[core]
    for n, (enc, dec) in r.items():
        blocks = (n + 15) // 16
        ops = 2 * blocks + 3
        # each AES operation costs its latency plus at most 4 clocks of hand-over; plus fixed header/MIC/length steps
        assert ops * lat <= enc <= ops * (lat + 4) + 30, (n, enc)
        assert ops * lat <= dec <= ops * (lat + 4) + 30, (n, dec)
        assert enc < 150 * 120 // 4                       # each direction well inside a quarter of T_IFS at 120 MHz


if __name__ == "__main__":
    for core, r in cycle_table().items():
        for n, (enc, dec) in r.items():
            print(f"{core:8s} payload {n:3d}: encrypt {enc:5d} clocks {enc / 120:6.2f} us, "
                  f"decrypt {dec:5d} clocks {dec / 120:6.2f} us")


TB_V = r"""
`timescale 1ns/1ps
module tb;
  reg clk = 0, rst = 1; always #4 clk = ~clk;
  reg [9:0] addr = 0; reg [31:0] wdata = 0; reg we = 0, re = 0;
  wire [31:0] rdata; wire irq, busy;
  aesccm dut(.clk(clk), .rst(rst), .addr(addr), .wdata(wdata), .we(we), .re(re), .rdata(rdata), .irq(irq), .busy(busy));
  integer fd, n, op, a, d;
  initial begin
    fd = $fopen("ops.txt", "r");
    repeat (3) @(posedge clk); #1 rst = 0; @(posedge clk); #1;
    while (!$feof(fd)) begin
      n = $fscanf(fd, "%h %h %h\n", op, a, d);
      if (n == 3) begin
        if (op == 1) begin addr = a; wdata = d; we = 1; @(posedge clk); #1 we = 0; end
        else if (op == 2) begin                       // read
          addr = a; re = 1; @(posedge clk); #1 re = 0; $display("R %08x", rdata);
        end else if (op == 3) begin                   // wait until CCM_STATUS shows not busy
          addr = a; re = 1; @(posedge clk); #1;
          while (rdata & 1) begin @(posedge clk); #1; end
          re = 0;
        end
      end
    end
    $finish;
  end
endmodule
"""


@pytest.mark.parametrize("core", CORE_LIST)
def test_verilog_netlist_spec_vectors(core, tmp_path):
    """The netlist Amaranth emits (what Vivado gets) in Icarus: SK derivation and LL_DATA1 / LL_DATA2 both ways."""
    iverilog, vvp = shutil.which("iverilog"), shutil.which("vvp")
    if not (iverilog and vvp):
        pytest.skip("iverilog/vvp not found")
    from amaranth.back import verilog
    dut = AesCcm(core=core)
    (tmp_path / "dut.v").write_text(verilog.convert(dut, name="aesccm", ports=dut.ports()))
    (tmp_path / "tb.v").write_text(TB_V)
    ops, expect = [], []
    wr = lambda a, d: ops.append(f"1 {a:x} {d:x}")
    rd = lambda a: ops.append(f"2 {a:x} 0")
    for i, w in enumerate(words(LTK_AES())): wr(KEY0 + i, w)
    for i, w in enumerate(words(SKD_AES())): wr(BLOCK0 + i, w)
    wr(CTRL, CTRL_NEXT)
    for _ in range(60): rd(STATUS)                     # > the slowest core's latency
    for i in range(4): rd(RESULT0 + i)
    expect.append(SK_AES())
    for i, w in enumerate(words(SK_AES())): wr(KEY0 + i, w)
    for name, ctr, d, clear, enc in SPEC_PDUS[2:]:
        for src, dec, want in ((clear, False, enc), (enc, True, clear)):
            pdu = bytes.fromhex(src)
            for i, w in enumerate(words(pdu)): wr(BUF0 + i, w)
            wr(CNT0, ctr); wr(CNT1, d << 7); wr(IV0, words(IV)[0]); wr(IV1, words(IV)[1])
            wr(CCM_CTRL, CC_START | CC_LENUPD | (CC_DECRYPT if dec else 0))
            ops.append(f"3 {CCM_STATUS:x} 0")
            rd(CCM_STATUS)
            for i in range(len(words(bytes.fromhex(want)))): rd(BUF0 + i)
            expect.append((dec, bytes.fromhex(want)))
    (tmp_path / "ops.txt").write_text("\n".join(ops) + "\n")
    subprocess.run([iverilog, "-g2012", "-o", "sim", "tb.v", "dut.v"], cwd=tmp_path, check=True)
    out = subprocess.run([vvp, "-n", "sim"], cwd=tmp_path, capture_output=True, text=True, check=True).stdout
    r = [int(l.split()[1], 16) for l in out.splitlines() if l.startswith("R ")]
    st = r[:60]
    assert st[-1] & ST_VALID
    assert unwords(r[60:64]) == expect[0]
    k = 64
    for dec, want in expect[1:]:
        status = r[k]; k += 1
        nw = len(words(want))
        got = unwords(r[k:k + nw])[:len(want)]; k += nw
        assert status & CS_DONE and (status & CS_MIC_OK if dec else True)
        assert got == want, (dec, got.hex(), want.hex())


def test_aes128_reference_fips197():
    """FIPS-197 Appendix C.1 (AES-128) and the S-box corners."""
    from amaranth_ble.ccm import SBOX
    assert aes128_encrypt(bytes(range(16)), bytes.fromhex("00112233445566778899aabbccddeeff")) == \
        bytes.fromhex("69c4e0d86a7b0430d8cdb78070b4c55a")
    assert (SBOX[0x00], SBOX[0x01], SBOX[0x53], SBOX[0xFF]) == (0x63, 0x7C, 0xED, 0x16)
