import struct

import pytest

from amaranth_etherbone import sdb

DEVS = [("ram", 0x0000_0000, 64 * 1024), ("regs", 0xF000_1000, 4096), ("fifo", 0xF000_4000, 1024),
        ("fifo-status", 0xF000_4400, 1024)]
VENDOR = 0x8000_0000_1234_5678


def test_layout_and_round_trip():
    t = sdb.table(DEVS, VENDOR, "my-bus", integration=("my-design", 0x2A), date=0x20261225)
    assert len(t) == 64 * (1 + len(DEVS) + 1)
    assert t[:4] == b"SDB-" and struct.unpack_from(">HBB", t, 4) == (6, 1, 0)
    assert [t[64 * k + 63] for k in range(6)] == [0x00, 0x01, 0x01, 0x01, 0x01, 0x80]
    words = sdb.rom_words(DEVS, VENDOR, "my-bus", integration=("my-design", 0x2A), date=0x20261225)
    assert struct.pack(">%dI" % len(words), *words) == t
    d = sdb.decode(words)
    assert d[0]["records"] == 6 and d[0]["name"] == "my-bus" and (d[0]["first"], d[0]["last"]) == (0, 0xFFFFFFFF)
    for rec, (name, base, size) in zip(d[1:5], DEVS):
        assert (rec["name"], rec["first"], rec["last"]) == (name, base, base + size - 1)
        assert rec["vendor"] == VENDOR and rec["date"] == 0x20261225 and rec["version"] == 1
        assert rec["device"] == base >> 8
    assert d[5]["type"] == sdb.T_INTEGRATION and d[5]["name"] == "my-design" and d[5]["version"] == 0x2A
    assert d[5]["first"] is None
    # device record: abi_class 0, major 1, minor 0, bus_specific 32-bit big-endian
    assert struct.unpack_from(">HBBI", t, 64) == (0, 1, 0, sdb.BUS_32_BE)


def test_device_ids_distinct_within_a_page():
    """Two 1 KiB windows in one 4 KiB page get two ids (base >> 12 would give one)."""
    ids = [r["device"] for r in sdb.decode(sdb.rom_words(DEVS, VENDOR, "b", date=1))[1:]]
    assert len(set(ids)) == len(ids)
    ids12 = [r["device"] for r in sdb.decode(sdb.rom_words(DEVS, VENDOR, "b", date=1,
                                                           device_id=lambda b: b >> 12))[1:]]
    assert len(set(ids12)) < len(ids12)


def test_without_integration_and_errors():
    d = sdb.decode(sdb.rom_words(DEVS[:1], VENDOR, "b", date=1))
    assert [r["type"] for r in d] == [0, 1]
    with pytest.raises(ValueError):
        sdb.table([("x" * 20, 0, 4)], VENDOR, "b")
    with pytest.raises(ValueError):
        sdb.table([("x", 0, 0)], VENDOR, "b")
    with pytest.raises(ValueError):
        sdb.decode([0] * 16)
    with pytest.raises(ValueError):
        sdb.decode(sdb.rom_words(DEVS, VENDOR, "b", date=1)[:40])


def test_bcd_date():
    import datetime
    assert sdb.bcd_date(datetime.date(2026, 12, 25)) == 0x20261225
