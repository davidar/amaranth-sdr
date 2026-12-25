"""Etherbone (EB v1) encoder / decoder and a reference slave, written from the specification (etherbone-core
spec/spec.tex "Protocol and Implementation", with api/format/format.h and slave.c for the details the text leaves
open; read, not copied: see the package README). Pure Python: no amaranth, no numpy, no sockets. Addresses and data
are 32 bits.

Wire format (big-endian everywhere):

    header   u16 magic 0x4E6F | u8 [7:4] version 1, [2] NR, [1] PR, [0] PF | u8 [7:4] AddrSz, [3:0] PortSz
             + 4 bytes: the probe identifier in a probe / probe reply; otherwise padding (see PAD below)
    record   u8 flags (BCA 0x80, RCA 0x40, RFF 0x20, CYC 0x08, WCA 0x04, WFF 0x02) | u8 byte enable | u8 wcount
             | u8 rcount, then if wcount: BaseWriteAddr + wcount values, then if rcount: BaseRetAddr + rcount
             read addresses (writes before reads, the order of spec.tex, libetherbone and LiteX)

PAD. With 32-bit widths the spec's packet alignment is 32 bits, so libetherbone puts the first record right after the
4-byte header; LiteX (etherbone.py: header length 8) and wishbone-tool put 4 zero bytes there first. Those 4 zero
bytes read as an empty record (flags 0, no operations), which every slave skips, so a slave that follows the spec
handles both. Replies built here carry the 4 zero bytes (encode(..., pad=True), the default), so LiteX and
wishbone-tool (which skip 8 header bytes) and libetherbone (which sees an empty record) all parse them.

Replies: a read record is answered by a write record to the requester: BaseWriteAddr = the request's BaseRetAddr,
the values in order, WCA = the request's BCA, WFF = its RFF, CYC copied (as libetherbone's slave does); NR = 1.

LiteX quirk (measured against LiteX's own client): litex/tools/remote/etherbone.py encodes the record flags
bit-reversed (bca 0x01, rca 0x02, rff 0x04, cyc 0x10, wca 0x20, wff 0x40). LiteX clients always send flags 0, so they
work with a spec slave; litex_record() builds what they send (flags argument in LiteX's own bit positions) as a test
vector.

API (all byte strings are UDP payloads):
    Record(writes=None, base_write=0, reads=None, base_ret=0, be=0xF, flags=0)   flags: the spec's bits (F_*)
    encode(records, nr=False, pad=True) -> bytes          a request or reply message
    decode(buf) -> Message(probe, probe_reply, nr, addr_sz, port_sz, probe_id, records)   raises EbError
    probe(probe_id, litex=False) -> bytes                 8 bytes (litex=True: LiteX's 12-byte form)
    probe_reply(probe_id, widths=0x44) -> bytes           what a 32-bit slave answers
    reply_for(request_records, values) -> [Record]        the reply records a slave sends for given read values
    litex_write(addr, datas) / litex_read(addrs, cookie)  what litex CommUDP sends (one record, 8-byte header)
    litex_record(flags_litex, be, writes, base_write, reads, base_ret) -> bytes   LiteX's encoding, raw flags
    wbtool_write(addr, value) / wbtool_read(addr)         wishbone-tool's fixed 20-byte packets
    libeb_read(addrs, ret_addr) / libeb_write(addr, values)  libetherbone's records (BCA|RFF|CYC on reads)
    cfg_read(addrs, cookie) -> bytes                      RCA reads of the config space (e.g. [8, 12] = SDB pointer)
    Slave(read, write, sdb_addr)                          a reference slave over two callbacks
"""
import struct

MAGIC = 0x4E6F
VERSION = 1
H_PF, H_PR, H_NR = 0x01, 0x02, 0x04                     # header byte 2, low bits (format.h EB_HEADER_*)
F_BCA, F_RCA, F_RFF, F_CYC, F_WCA, F_WFF = 0x80, 0x40, 0x20, 0x08, 0x04, 0x02   # record byte 0 (format.h)
W32 = 0x44                                               # AddrSz 4 | PortSz 4: 32-bit addresses and data
LITEX = dict(bca=0x01, rca=0x02, rff=0x04, cyc=0x10, wca=0x20, wff=0x40)        # LiteX's (reversed) flag bits
PROBE_LEN = 8


class EbError(ValueError):
    pass


class Record:
    """One Etherbone record. writes: values (base_write, incremented by 4 per value unless F_WFF); reads: addresses
    (results go to base_ret on the requester). be: byte enable (0xF = whole word)."""

    def __init__(self, writes=None, base_write=0, reads=None, base_ret=0, be=0xF, flags=0):
        self.writes = [w & 0xFFFFFFFF for w in (writes or [])]
        self.reads = [a & 0xFFFFFFFF for a in (reads or [])]
        self.base_write, self.base_ret, self.be, self.flags = base_write & 0xFFFFFFFF, base_ret & 0xFFFFFFFF, be, flags
        if len(self.writes) > 255 or len(self.reads) > 255:
            raise EbError("a record holds at most 255 writes and 255 reads")

    def __eq__(self, o):
        return isinstance(o, Record) and (self.writes, self.base_write, self.reads, self.base_ret, self.be,
                                          self.flags) == (o.writes, o.base_write, o.reads, o.base_ret, o.be, o.flags)

    def __repr__(self):
        return "Record(flags=%#04x be=%#x w=%d@%#x r=%d->%#x)" % (self.flags, self.be, len(self.writes),
                                                                  self.base_write, len(self.reads), self.base_ret)

    def write_addrs(self):
        """The address of each write (WFF: all the same)."""
        step = 0 if self.flags & F_WFF else 4
        return [(self.base_write + step * k) & 0xFFFFFFFF for k in range(len(self.writes))]

    def encode(self):
        b = struct.pack(">BBBB", self.flags & 0xFF, self.be & 0xFF, len(self.writes), len(self.reads))
        if self.writes:
            b += struct.pack(">%dI" % (1 + len(self.writes)), self.base_write, *self.writes)
        if self.reads:
            b += struct.pack(">%dI" % (1 + len(self.reads)), self.base_ret, *self.reads)
        return b


class Message:
    def __init__(self, probe, probe_reply, nr, addr_sz, port_sz, probe_id, records, version=VERSION):
        self.probe, self.probe_reply, self.nr = probe, probe_reply, nr
        self.addr_sz, self.port_sz, self.probe_id, self.records, self.version = addr_sz, port_sz, probe_id, records, \
            version

    def __repr__(self):
        return "Message(probe=%s pr=%s nr=%s %d records)" % (self.probe, self.probe_reply, self.nr, len(self.records))


def header(nr=False, pr=False, pf=False, widths=W32):
    return struct.pack(">HBB", MAGIC, (VERSION << 4) | (H_NR if nr else 0) | (H_PR if pr else 0) | (H_PF if pf else 0),
                       widths)


def encode(records, nr=False, pad=True):
    """Header (+ 4 pad bytes when pad) + records."""
    return header(nr=nr) + (b"\0" * 4 if pad else b"") + b"".join(r.encode() for r in records)


def probe(probe_id, litex=False):
    """A probe (PF). litex=True: LiteX's 12-byte form (4 extra zero bytes, as measured from its client)."""
    return header(pf=True) + struct.pack(">I", probe_id & 0xFFFFFFFF) + (b"\0" * 4 if litex else b"")


def probe_reply(probe_id, widths=W32):
    """libetherbone's answer (slave.c: byte 2 = 0x10 | PR | NR, byte 3 = its widths, the identifier echoed)."""
    return header(nr=True, pr=True, widths=widths) + struct.pack(">I", probe_id & 0xFFFFFFFF)


def decode(buf):
    """Parse a message. Empty records (all four header bytes 0, e.g. LiteX's padding) are skipped. Raises EbError on
    a bad magic, a runt, or a record running past the end."""
    buf = bytes(buf)
    if len(buf) < 4:
        raise EbError("runt message of %d bytes" % len(buf))
    magic, vf, widths = struct.unpack_from(">HBB", buf, 0)
    if magic != MAGIC:
        raise EbError("magic %#06x" % magic)
    pf, pr, nr = bool(vf & H_PF), bool(vf & H_PR), bool(vf & H_NR)
    ver = vf >> 4
    pid = struct.unpack_from(">I", buf, 4)[0] if len(buf) >= 8 else None
    if pf or pr:
        if len(buf) < 8:
            raise EbError("probe shorter than 8 bytes")
        return Message(pf, pr, nr, widths >> 4, widths & 15, pid, [], ver)
    if widths != W32:
        raise EbError("widths %#04x: only 32-bit addresses and data are modelled" % widths)
    recs, p = [], 4
    while p + 4 <= len(buf):
        flags, be, wc, rc = struct.unpack_from(">BBBB", buf, p)
        p += 4
        need = 4 * (wc + rc + (wc > 0) + (rc > 0))
        if p + need > len(buf):
            raise EbError("record at byte %d runs past the message (%d of %d bytes)" % (p - 4, need, len(buf) - p))
        if wc == 0 and rc == 0 and flags == 0 and be == 0:
            continue                                     # empty record (padding)
        r = Record(be=be, flags=flags)
        if wc:
            v = struct.unpack_from(">%dI" % (wc + 1), buf, p); p += 4 * (wc + 1)
            r.base_write, r.writes = v[0], list(v[1:])
        if rc:
            v = struct.unpack_from(">%dI" % (rc + 1), buf, p); p += 4 * (rc + 1)
            r.base_ret, r.reads = v[0], list(v[1:])
        recs.append(r)
    return Message(False, False, nr, widths >> 4, widths & 15, pid, recs, ver)


def reply_for(records, values):
    """The reply records a spec slave sends for `records` when the reads returned `values` (flat, in order)."""
    out, k = [], 0
    for r in records:
        if not r.reads:
            continue
        v = values[k:k + len(r.reads)]; k += len(r.reads)
        flags = (r.flags & F_CYC) | (F_WCA if r.flags & F_BCA else 0) | (F_WFF if r.flags & F_RFF else 0)
        out.append(Record(writes=v, base_write=r.base_ret, be=r.be, flags=flags))
    return out


# ---------------------------------------------------------------------------------------- what stock clients send
def litex_record(flags_litex=0, be=0xF, writes=None, base_write=0, reads=None, base_ret=0):
    """A LiteX-encoded message (8-byte header) whose record byte 0 is `flags_litex` in LiteX's bit positions
    (LITEX dict); LiteX clients themselves always send 0."""
    writes, reads = list(writes or []), list(reads or [])
    b = header() + b"\0" * 4 + struct.pack(">BBBB", flags_litex & 0xFF, be, len(writes), len(reads))
    if writes:
        b += struct.pack(">%dI" % (1 + len(writes)), base_write, *writes)
    if reads:
        b += struct.pack(">%dI" % (1 + len(reads)), base_ret, *reads)
    return b


def litex_write(addr, datas):
    """litex CommUDP.write: one record of incrementing writes, flags 0 (comm_udp.py)."""
    return litex_record(0, 0xF, datas, addr)


def litex_read(addrs, cookie=0):
    """litex CommUDP.read: one record of reads, BaseRetAddr = its counter, flags 0."""
    return litex_record(0, 0xF, reads=addrs, base_ret=cookie)


def wbtool_write(addr, value):
    """wishbone-tool's UDP write: 4e6f 10 44, 4 padding bytes, record 00 0f 01 00, addr, value (20 bytes)."""
    return bytes.fromhex("4e6f1044") + b"\0" * 4 + bytes.fromhex("000f0100") + struct.pack(">II", addr, value)


def wbtool_read(addr):
    """wishbone-tool's UDP read: record 00 0f 00 01, BaseRetAddr 0, the address (20 bytes; expects 20 back)."""
    return bytes.fromhex("4e6f1044") + b"\0" * 4 + bytes.fromhex("000f0001") + struct.pack(">II", 0, addr)


def libeb_read(addrs, ret_addr=0x8000, cyc=True, pad=False):
    """libetherbone's read record: BCA + RFF always set (as its master sends them), CYC on the last of a cycle; no pad
    (32-bit alignment: records follow the 4-byte header)."""
    return encode([Record(reads=addrs, base_ret=ret_addr, flags=F_BCA | F_RFF | (F_CYC if cyc else 0))], pad=pad)


def libeb_write(addr, values, fifo=False, cyc=True, pad=False):
    return encode([Record(writes=values, base_write=addr, flags=(F_WFF if fifo else 0) | (F_CYC if cyc else 0))],
                  pad=pad)


def cfg_read(addrs, cookie=0):
    """RCA reads of the slave's config space (byte addresses, 32-bit: 0/4 error status, 8/12 SDB pointer)."""
    return encode([Record(reads=addrs, base_ret=cookie, flags=F_RCA)])


# ---------------------------------------------------------------------------------------- a reference slave
class Slave:
    """A spec slave over callbacks: read(addr) -> (value, err) and write(addr, value, be) -> err. cfg is the
    config space (byte address -> 64-bit register). handle(buf) -> reply bytes or None (no reads / not ours).
    Errors shift into config register 0 (bit 0 = the last bus operation); config accesses leave it alone."""

    def __init__(self, read, write, sdb_addr=0xF000_0000):
        self.read, self.write, self.sdb_addr = read, write, sdb_addr
        self.err = 0

    def cfg_value(self, addr):
        regs = {0: self.err, 8: self.sdb_addr, 40: 2}
        r = regs.get(addr & ~7, 0)
        return (r >> 32) & 0xFFFFFFFF if addr & 4 == 0 else r & 0xFFFFFFFF

    def handle(self, buf):
        try:
            msg = decode(buf)
        except EbError:
            return None
        if msg.probe:
            return probe_reply(msg.probe_id)
        values = []
        for r in msg.records:
            for a, v in zip(r.write_addrs(), r.writes):
                if r.flags & F_WCA:
                    continue
                e = self.write(a, v, r.be)
                self.err = ((self.err << 1) | bool(e)) & (2 ** 64 - 1)
            for a in r.reads:
                if r.flags & F_RCA:
                    values.append(self.cfg_value(a))
                    continue
                v, e = self.read(a)
                self.err = ((self.err << 1) | bool(e)) & (2 ** 64 - 1)
                values.append(0 if e else v)
        if not any(r.reads for r in msg.records):
            return None
        return encode(reply_for(msg.records, values), nr=True)
