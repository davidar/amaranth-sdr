import pytest

from amaranth_etherbone import codec as EB


def wr(addr, vals, flags=0, be=0xF):
    return EB.Record(writes=vals, base_write=addr, flags=flags, be=be)


def rd(addrs, ret=0, flags=0):
    return EB.Record(reads=addrs, base_ret=ret, flags=flags)


def test_wire_bytes():
    """Header, padding and record layout byte for byte."""
    assert EB.header() == bytes.fromhex("4e6f1044")
    assert EB.header(nr=True, pr=True) == bytes.fromhex("4e6f1644")
    assert EB.probe(0x12345678) == bytes.fromhex("4e6f1144 12345678")
    assert EB.probe_reply(0x12345678) == bytes.fromhex("4e6f1644 12345678")
    assert EB.encode([wr(0x100, [1, 2]), rd([0x10], ret=0x55)], pad=False) == bytes.fromhex(
        "4e6f1044" "000f0200 00000100 00000001 00000002" "000f0001 00000055 00000010")
    assert EB.encode([rd([4])]) == bytes.fromhex("4e6f1044 00000000 000f0001 00000000 00000004")


def test_round_trip_both_paddings_and_fifo_addresses():
    recs = [wr(0x100, [1, 2, 3], flags=EB.F_WFF), rd([4, 8], ret=0x55, flags=EB.F_BCA | EB.F_RFF | EB.F_CYC),
            EB.Record(writes=[9], base_write=0x20, reads=[0x30], base_ret=0x40, be=0x3)]
    for pad in (True, False):
        m = EB.decode(EB.encode(recs, pad=pad))
        assert m.records == recs and not m.probe and (m.addr_sz, m.port_sz) == (4, 4)
    assert recs[0].write_addrs() == [0x100] * 3
    assert wr(0x100, [1, 2, 3]).write_addrs() == [0x100, 0x104, 0x108]


def test_reply_records():
    recs = [wr(0x0, [1]), rd([4, 8], ret=0x55, flags=EB.F_BCA | EB.F_RFF | EB.F_CYC), rd([12], ret=0x99)]
    rep = EB.reply_for(recs, [7, 9, 11])
    assert rep == [EB.Record(writes=[7, 9], base_write=0x55, flags=EB.F_WCA | EB.F_WFF | EB.F_CYC),
                   EB.Record(writes=[11], base_write=0x99)]


def test_stock_client_packets():
    # LiteX: flags bit-reversed; its own clients send 0, so litex_write / litex_read are spec-valid records
    assert EB.litex_record(EB.LITEX["wff"], writes=[5], base_write=8)[8] == 0x40
    assert EB.decode(EB.litex_record(EB.LITEX["wff"], writes=[5], base_write=8)).records[0].flags == EB.F_RCA
    assert EB.decode(EB.litex_write(0x10, [1, 2])).records == [wr(0x10, [1, 2])]
    assert EB.decode(EB.litex_read([0x10, 0x14], cookie=3)).records == [rd([0x10, 0x14], ret=3)]
    assert EB.wbtool_write(0x10, 0xAB) == bytes.fromhex("4e6f1044 00000000 000f0100 00000010 000000ab")
    assert len(EB.wbtool_read(0x10)) == 20 and EB.decode(EB.wbtool_read(0x10)).records[0].reads == [0x10]
    assert EB.libeb_read([4])[4] == EB.F_BCA | EB.F_RFF | EB.F_CYC and len(EB.libeb_read([4])) == 16
    assert EB.decode(EB.libeb_write(0x20, [5, 6], fifo=True)).records[0].write_addrs() == [0x20, 0x20]
    assert len(EB.probe(5, litex=True)) == 12 and EB.decode(EB.probe(5, litex=True)).probe_id == 5
    assert EB.decode(EB.cfg_read([8, 12])).records[0].flags == EB.F_RCA


def test_decode_errors():
    with pytest.raises(EB.EbError):
        EB.decode(b"\x4e\x6f")                                   # runt
    with pytest.raises(EB.EbError):
        EB.decode(bytes.fromhex("4e6e1044 00000000"))            # magic
    with pytest.raises(EB.EbError):
        EB.decode(EB.encode([wr(0, [1, 2])])[:-4])               # record past the end
    with pytest.raises(EB.EbError):
        EB.decode(bytes.fromhex("4e6f1088") + EB.Record(reads=[0]).encode())   # 64-bit widths
    with pytest.raises(EB.EbError):
        EB.Record(writes=list(range(256)))


def test_reference_slave():
    mem = {}
    errs = {0xBAD0}

    def read(a):
        return mem.get(a, a ^ 0xFF), a in errs

    def write(a, v, be):
        if a not in errs:
            mem[a] = v
        return a in errs

    s = EB.Slave(read, write)
    assert EB.decode(s.handle(EB.probe(7))).probe_reply
    assert s.handle(EB.encode([wr(0x40, [5, 6])])) is None                # writes only: no reply
    m = EB.decode(s.handle(EB.encode([wr(0xBAD0, [1]), rd([0x40, 0x44, 0xBAD0], ret=0x10)])))
    assert m.nr and m.records == [EB.Record(writes=[5, 6, 0], base_write=0x10)]
    # error register (config 0/4): one bit per bus operation, bit 0 = the last; then the SDB pointer and MSI
    m = EB.decode(s.handle(EB.encode([rd([0, 4, 8, 12, 40, 44], flags=EB.F_RCA)])))
    assert m.records[0].writes == [0, 0b1001, 0, 0xF000_0000, 0, 2]
    assert s.handle(b"junk") is None
