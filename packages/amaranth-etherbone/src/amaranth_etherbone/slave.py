"""EtherboneSlave: a transport-independent Etherbone v1 record engine in Amaranth (32-bit addresses and data).

The engine executes one Etherbone message that something else has already received and stored, and writes the reply
into something that sends it. It knows nothing about UDP, IP or Ethernet, and nothing about the address map: every
operation goes out on a small user bus, and the user's decoder answers it (the SDB ROM is one of the user's windows;
the engine only answers the SDB pointer in the config space).

Request buffer. The message sits in a word-addressed buffer (a Memory read port with one clock of latency, or
anything that behaves the same), 32-bit words with the message bytes in wire order, byte 0 in bits 7:0 (the layout a
little-endian stream of the received bytes gives). The message starts at word `base`: base is the header word, base+1
the probe identifier or the padding, base+1 the first record of an unpadded message. The engine drives `rq_addr` and
reads `rq_data` the clock after.

Start. Pulse `start` with `length` (message bytes) and `header` (the word at `base`, i.e. the first four message
bytes as stored, which the receiver has usually captured on the way in) for one clock. The header is judged in that
clock: `start_bad` (bad magic, a runt, a probe shorter than 8 bytes, version != 1, widths that do not offer 32-bit
addresses and data), `start_probe` or `start_ok` (combinational, valid with `start`). On a probe or a request the
engine leaves idle (`busy`); `start` is ignored while busy.

  - Probe (PF): answered with PR | NR and the identifier echoed; trailing bytes are ignored (LiteX sends 12).
  - Request: every record is first checked without executing (a record that runs past `length` drops the whole
    message: `st_bad_format`), then executed: records in order, writes before reads, one bus operation at a time.
    Writes: BaseWriteAddr, incremented by 4 per value unless WFF; WCA writes go to the config space (ignored).
    Reads: each read record becomes a write record in the reply (WCA = BCA, WFF = RFF, CYC copied, BaseWriteAddr =
    BaseRetAddr); RCA reads come from the config space. Empty records (the 4 pad bytes LiteX and wishbone-tool send
    after the header) are skipped.
  - Config space: register 0 is a 64-bit shift register of bus error bits (each non-config operation shifts its
    error in, bit 0 = the last; read at 0x00 / 0x04), 0x08 / 0x0C the SDB address (`sdb_address`, upper word 0),
    0x28 / 0x2C "MSI granted" = 2 (no MSI); every other config read is 0, config writes are ignored.

Reply. Words go to the sender in order through `o_data` / `o_we` (same byte layout as the request). `o_busy` is
looked at only before the first word (a store-and-forward sender still sending the previous reply); from the first
word until `o_send` / `o_clear` the sender takes one word per `o_we`. The words: the header 4e6f 14 44 (16 44 for a probe reply), 4 zero bytes (the identifier in a probe reply; LiteX and
wishbone-tool skip 8 header bytes, libetherbone reads the 4 zeros as an empty record), then the reply records. Then
`o_send` pulses to send it, or `o_clear` when the request had no reads (no reply). A reply is at most the request
plus 4 bytes, so a sender holding `depth - base + 1` words never overflows.

Bus. One operation at a time: `bus_addr` (byte address), `bus_dat_w`, `bus_we`, `bus_sel` (the record's byte
enable, 8 bits as on the wire; 0x0F is a whole 32-bit word) are valid from `bus_setup` (one clock, the user may
register a decode of the address there) until the operation ends. `bus_stb` is high from the clock after
`bus_setup` until the user pulses `bus_ack` (done; a read takes `bus_dat_r` in that clock) or `bus_err` (failed; a
read returns `bus_dat_r` too, give 0). The user may answer in the first `bus_stb` clock or stall as long as it likes.

Status strobes (one clock each, for counters): `st_record` (a record header executed), `st_write`, `st_read` (a bus
or config operation finished), `st_error` (a bus operation erred), `st_cfg` (a config-space operation started),
`st_bad_format` (a record ran past the message).

Timing: the record walk spends two clocks per message word (the buffer's read latency), plus setup + strobe + one
clock per operation; nothing is pipelined, so the engine is small (a few hundred LUTs) rather than fast.

Etherbone wire format from the etherbone-core specification (spec/spec.tex), with its api/format sources read for the
details the text leaves open (record order, reply flags, probe reply); no code from etherbone-core or LiteX.
"""
from amaranth import *

from .codec import MAGIC, VERSION, H_PR, H_NR, W32

__all__ = ["EtherboneSlave", "CFG_ERROR_STATUS", "CFG_SDB_ADDR", "CFG_MSI_GRANTED", "CFG_MSI_GRANTED_VALUE"]

CFG_ERROR_STATUS = 0x00            # 64-bit error shift register (high word at 0x00, low word at 0x04)
CFG_SDB_ADDR = 0x08                # 64-bit SDB address (high word at 0x08, low word at 0x0C)
CFG_MSI_GRANTED = 0x28
CFG_MSI_GRANTED_VALUE = 2          # "does not support MSI"


def _bswap(v):
    """A 32-bit big-endian value <-> the buffer word holding its bytes in wire order (byte i at bits 8i)."""
    return Cat(v[24:32], v[16:24], v[8:16], v[0:8])


class EtherboneSlave(Elaboratable):
    """The record engine (see the module docstring). depth: words in the request buffer (sizes `rq_addr`); base: the
    word index where a message starts; sdb_address: what config reads at 0x08 / 0x0C return."""

    def __init__(self, depth, base=0, sdb_address=0):
        assert 0 <= base < depth
        self.depth, self.base, self.sdb_address = depth, base, sdb_address
        # request buffer
        self.rq_addr = Signal(range(depth + 1))
        self.rq_data = Signal(32)
        # start
        self.start = Signal(); self.length = Signal(16); self.header = Signal(32)
        self.start_ok = Signal(); self.start_probe = Signal(); self.start_bad = Signal()
        self.busy = Signal()
        # reply
        self.o_data = Signal(32); self.o_we = Signal(); self.o_send = Signal(); self.o_clear = Signal()
        self.o_busy = Signal()
        # bus
        self.bus_addr = Signal(32); self.bus_dat_w = Signal(32); self.bus_we = Signal(); self.bus_sel = Signal(8)
        self.bus_setup = Signal(); self.bus_stb = Signal()
        self.bus_ack = Signal(); self.bus_err = Signal(); self.bus_dat_r = Signal(32)
        # status strobes
        self.st_record = Signal(); self.st_write = Signal(); self.st_read = Signal(); self.st_error = Signal()
        self.st_cfg = Signal(); self.st_bad_format = Signal()

    def elaborate(self, platform):
        m = Module()
        base = self.base
        j = Signal(range(self.depth + 1)); end = Signal(range(self.depth + 1)); ph = Signal()
        m.d.comb += self.rq_addr.eq(j)
        word = _bswap(self.rq_data)                     # the buffer word at j (one clock after j moved), big-endian

        # header verdict (valid with start)
        ebh = _bswap(self.header)
        magic_ok = ebh[16:32] == MAGIC
        pf = ebh[8]; ver = ebh[12:16]
        w_ok = ebh[6] & ebh[2]                          # AddrSz and PortSz both offer 32 bits
        with m.If((self.length < 4) | ~magic_ok):
            m.d.comb += self.start_bad.eq(1)
        with m.Elif(pf & (self.length < 8)):
            m.d.comb += self.start_bad.eq(1)
        with m.Elif(pf):
            m.d.comb += self.start_probe.eq(1)
        with m.Elif((ver != VERSION) | ~w_ok):
            m.d.comb += self.start_bad.eq(1)
        with m.Else():
            m.d.comb += self.start_ok.eq(1)

        # record state
        r_flags = Signal(8); r_wc = Signal(8); r_rc = Signal(8); any_reads = Signal()
        op_addr = self.bus_addr; op_dat = self.bus_dat_w; op_we = self.bus_we; r_be = self.bus_sel
        op_cfg = Signal(); op_rdata = Signal(32); op_err = Signal()
        err_sr = Signal(64)
        rwr = Signal(); rdat = Signal(32); pid = Signal()
        m.d.comb += [self.o_we.eq(rwr | pid), self.o_data.eq(Mux(pid, self.rq_data, _bswap(rdat)))]
        hdr_reply = (MAGIC << 16) | ((VERSION << 12) | (H_NR << 8)) | W32
        hdr_probe = (MAGIC << 16) | ((VERSION << 12) | ((H_NR | H_PR) << 8)) | W32

        def done(rdata=0, err=0):
            m.d.sync += [op_rdata.eq(rdata), op_err.eq(err)]
            m.next = "OPDONE"

        with m.FSM(name="eb"):
            with m.State("IDLE"):
                with m.If(self.start):
                    m.d.sync += [j.eq(base + 1), ph.eq(0), any_reads.eq(0), end.eq(base + (self.length >> 2))]
                    with m.If(self.start_probe):
                        m.next = "PROBE"
                    with m.Elif(self.start_ok):
                        m.next = "CHECK"
            with m.State("PROBE"):
                m.d.comb += self.busy.eq(1)
                with m.If(~self.o_busy):
                    m.d.sync += ph.eq(ph + 1)
                    with m.If(ph == 0):
                        m.d.comb += [rwr.eq(1), rdat.eq(hdr_probe)]
                    with m.Else():
                        m.d.comb += pid.eq(1)                   # the identifier, as it came
                        m.next = "SEND"
            # ---------------------------------------------------------------- format check of every record
            with m.State("CHECK"):
                m.d.comb += self.busy.eq(1)
                with m.If(j >= end):
                    m.d.sync += [j.eq(base + 1), ph.eq(0)]
                    m.next = "WAITTX"
                with m.Else():
                    m.d.sync += ph.eq(~ph)
                    with m.If(ph):
                        wc, rc = word[8:16], word[0:8]
                        nxt = j + 1 + wc + rc + (wc != 0) + (rc != 0)
                        with m.If(nxt > end):
                            m.d.comb += self.st_bad_format.eq(1)
                            m.next = "IDLE"
                        with m.Else():
                            m.d.sync += j.eq(nxt)
            with m.State("WAITTX"):                             # the sender must be free
                m.d.comb += self.busy.eq(1)
                with m.If(~self.o_busy):
                    m.d.sync += ph.eq(ph + 1)
                    m.d.comb += [rwr.eq(1), rdat.eq(Mux(ph, 0, hdr_reply))]
                    with m.If(ph):
                        m.d.sync += ph.eq(0)
                        m.next = "RHDR"
            # ---------------------------------------------------------------- execute
            with m.State("RHDR"):
                m.d.comb += self.busy.eq(1)
                with m.If(j >= end):
                    m.next = "FINISH"
                with m.Else():
                    m.d.sync += ph.eq(~ph)
                    with m.If(ph):
                        m.d.comb += self.st_record.eq(1)
                        m.d.sync += [r_flags.eq(word[24:32]), r_be.eq(word[16:24]), r_wc.eq(word[8:16]),
                                     r_rc.eq(word[0:8]), j.eq(j + 1), ph.eq(0)]
                        with m.If(word[8:16] != 0):
                            m.next = "WBASE"
                        with m.Elif(word[0:8] != 0):
                            m.next = "RREC"
                        with m.Else():
                            m.next = "RHDR"             # an empty record (the 4 pad bytes): nothing
            with m.State("WBASE"):
                m.d.comb += self.busy.eq(1)
                m.d.sync += ph.eq(~ph)
                with m.If(ph):
                    m.d.sync += [op_addr.eq(word), j.eq(j + 1), ph.eq(0)]
                    m.next = "WVAL"
            with m.State("WVAL"):
                m.d.comb += self.busy.eq(1)
                m.d.sync += ph.eq(~ph)
                with m.If(ph):
                    m.d.sync += [op_dat.eq(word), op_we.eq(1), op_cfg.eq(r_flags[2]), ph.eq(0)]      # WCA
                    m.next = "OPDEC"
            with m.State("WNEXT"):
                m.d.comb += self.busy.eq(1)
                m.d.sync += [j.eq(j + 1), r_wc.eq(r_wc - 1), op_addr.eq(Mux(r_flags[1], op_addr, op_addr + 4))]
                with m.If(r_wc == 1):
                    with m.If(r_rc != 0):
                        m.next = "RREC"
                    with m.Else():
                        m.next = "RHDR"
                with m.Else():
                    m.next = "WVAL"
            with m.State("RREC"):                            # reply record header (WCA = BCA, WFF = RFF, CYC)
                m.d.comb += self.busy.eq(1)
                m.d.comb += [rwr.eq(1), rdat.eq(Cat(C(0, 8), r_rc, r_be,
                                                    Cat(C(0, 1), r_flags[5], r_flags[7], r_flags[3], C(0, 4))))]
                m.d.sync += [any_reads.eq(1), ph.eq(0)]
                m.next = "RBASE"
            with m.State("RBASE"):                           # BaseRetAddr becomes the reply's BaseWriteAddr
                m.d.comb += self.busy.eq(1)
                m.d.sync += ph.eq(~ph)
                with m.If(ph):
                    m.d.comb += [rwr.eq(1), rdat.eq(word)]
                    m.d.sync += [j.eq(j + 1), ph.eq(0)]
                    m.next = "RADDR"
            with m.State("RADDR"):
                m.d.comb += self.busy.eq(1)
                m.d.sync += ph.eq(~ph)
                with m.If(ph):
                    m.d.sync += [op_addr.eq(word), op_we.eq(0), op_cfg.eq(r_flags[6]), ph.eq(0)]     # RCA
                    m.next = "OPDEC"
            with m.State("RNEXT"):
                m.d.comb += self.busy.eq(1)
                m.d.comb += [rwr.eq(1), rdat.eq(op_rdata)]
                m.d.sync += [j.eq(j + 1), r_rc.eq(r_rc - 1)]
                with m.If(r_rc == 1):
                    m.next = "RHDR"
                with m.Else():
                    m.next = "RADDR"
            with m.State("FINISH"):
                m.d.comb += self.busy.eq(1)
                with m.If(any_reads):
                    m.next = "SEND"
                with m.Else():
                    m.d.comb += self.o_clear.eq(1)
                    m.next = "IDLE"
            with m.State("SEND"):
                m.d.comb += [self.busy.eq(1), self.o_send.eq(1)]
                m.d.sync += ph.eq(0)
                m.next = "IDLE"
            # ---------------------------------------------------------------- one operation
            with m.State("OPDEC"):
                m.d.comb += [self.busy.eq(1), self.bus_setup.eq(~op_cfg)]
                m.next = "OPGO"
            with m.State("OPGO"):
                m.d.comb += self.busy.eq(1)
                with m.If(op_cfg):
                    m.d.comb += self.st_cfg.eq(1)
                    with m.If(op_we):
                        done()
                    with m.Else():
                        with m.Switch(op_addr[2:16]):
                            with m.Case(CFG_ERROR_STATUS >> 2): done(err_sr[32:64])
                            with m.Case((CFG_ERROR_STATUS >> 2) + 1): done(err_sr[0:32])
                            with m.Case((CFG_SDB_ADDR >> 2) + 1): done(C(self.sdb_address & 0xFFFFFFFF, 32))
                            with m.Case(CFG_SDB_ADDR >> 2): done(C(self.sdb_address >> 32, 32))
                            with m.Case((CFG_MSI_GRANTED >> 2) + 1): done(C(CFG_MSI_GRANTED_VALUE, 32))
                            with m.Default(): done()
                with m.Else():
                    m.d.comb += self.bus_stb.eq(1)
                    with m.If(self.bus_ack | self.bus_err):
                        done(self.bus_dat_r, self.bus_err)
            with m.State("OPDONE"):
                m.d.comb += [self.busy.eq(1), self.st_write.eq(op_we), self.st_read.eq(~op_we)]
                with m.If(~op_cfg):
                    m.d.sync += err_sr.eq(Cat(op_err, err_sr[0:63]))
                    m.d.comb += self.st_error.eq(op_err)
                with m.If(op_we):
                    m.next = "WNEXT"
                with m.Else():
                    m.next = "RNEXT"
        return m
