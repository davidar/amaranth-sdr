"""SDB (Self-Describing Bus) tables for an Etherbone / Wishbone slave, as libetherbone's eb-ls and eb-find read them.
Pure Python. Format: the fpga-config-space SDB specification (sdb.tex) as etherbone-core's etherbone.h lays it out:
every record 64 bytes, big-endian, last byte = record type.

    interconnect (0x00): u32 magic "SDB-", u16 records (header included), u8 version 1, u8 bus type 0 (Wishbone),
                         component [0, 0xFFFFFFFF], the interconnect's name
    device (0x01), one per device: u16 abi_class 0, u8 major 1, u8 minor 0, u32 bus_specific (default 0x04:
                         32-bit, big-endian), component [base, base + size - 1], its device id, version
    integration (0x80):  24 reserved bytes, product: the design's name, version and date (optional)

Every product carries a vendor id. A vendor without one registered may use a "self-blessed" id with bit 63 set.

Device ids. `device_id_from_base` (the default) uses the device's base >> 8, which keeps ids distinct for devices
down to 256 bytes apart. Using base >> 12 is not enough when two 1 KiB windows share a 4 KiB page: libetherbone's
eb-find then reports both windows for one vendor:device pair.

table(...) gives the bytes, rom_words(...) the same as 32-bit big-endian values (what a 32-bit bus read of table
offset 4k returns: a slave holds them in a small ROM and returns 0 past the end), decode(words) parses a table back.
"""
import datetime
import struct

T_INTERCONNECT, T_DEVICE, T_INTEGRATION = 0x00, 0x01, 0x80
SDB_MAGIC = 0x5344422D
BUS_32_BE = 0x04                # bus_specific: 32-bit data, big-endian
NAME_LEN = 19


def device_id_from_base(base):
    """The default device id: base >> 8 (module docstring)."""
    return (base >> 8) & 0xFFFFFFFF


def bcd_date(day=None):
    """A date as SDB stores it: 0xYYYYMMDD in BCD (today when day is None)."""
    day = day or datetime.date.today()
    return int(day.strftime("%Y%m%d"), 16)


def _name(s):
    b = s.encode("ascii")
    if len(b) > NAME_LEN:
        raise ValueError("SDB name %r is longer than %d characters" % (s, NAME_LEN))
    return b + b" " * (NAME_LEN - len(b))


def _product(vendor, device, version, date, name, rtype):
    return struct.pack(">QIII", vendor, device, version, date) + _name(name) + bytes([rtype])


def _component(first, last, *product):
    return struct.pack(">QQ", first, last) + _product(*product)


def table(devices, vendor_id, interconnect_name, integration=None, date=None, version=1,
          bus_specific=BUS_32_BE, device_id=device_id_from_base):
    """The SDB table as bytes.

    devices:           [(name, base, size)] in table order (size in bytes, > 0)
    vendor_id:         64-bit vendor id of every record
    interconnect_name: the interconnect record's name (at most 19 ASCII characters, as every name)
    integration:       None, or (name, version): an integration record naming the design
    date:              SDB date (bcd_date); None = today
    version:           the version field of the interconnect and device records
    device_id:         base -> device id
    """
    date = bcd_date() if date is None else date
    n = 1 + len(devices) + (integration is not None)
    out = struct.pack(">IHBB", SDB_MAGIC, n, 1, 0) + _component(
        0, 0xFFFFFFFF, vendor_id, 0, version, date, interconnect_name, T_INTERCONNECT)
    for name, base, size in devices:
        if size <= 0:
            raise ValueError("device %r has size %d" % (name, size))
        out += struct.pack(">HBBI", 0, 1, 0, bus_specific) + _component(
            base, base + size - 1, vendor_id, device_id(base), version, date, name, T_DEVICE)
    if integration is not None:
        iname, iversion = integration
        out += bytes(24) + _product(vendor_id, 0, iversion & 0xFFFFFFFF, date, iname, T_INTEGRATION)
    assert len(out) == 64 * n
    return out


def rom_words(*args, **kwargs):
    """table(...) as 32-bit big-endian values."""
    t = table(*args, **kwargs)
    return list(struct.unpack(">%dI" % (len(t) // 4), t))


def decode(words):
    """-> list of dicts (type, first, last, vendor, device, version, date, name, records) from 32-bit big-endian
    values; `records` is the record count on the interconnect record, None on the others; first / last are None on
    an integration record."""
    b = struct.pack(">%dI" % len(words), *words)
    magic, n = struct.unpack_from(">IH", b, 0)
    if magic != SDB_MAGIC:
        raise ValueError("no SDB magic: %#x" % magic)
    if len(b) < 64 * n:
        raise ValueError("table says %d records, %d bytes given" % (n, len(b)))
    out = []
    for k in range(n):
        r = b[64 * k:64 * k + 64]
        rtype = r[63]
        if rtype == T_INTEGRATION:
            vendor, device, version, date = struct.unpack_from(">QIII", r, 24)
            first = last = None
        else:
            first, last, vendor, device, version, date = struct.unpack_from(">QQQIII", r, 8)
        out.append(dict(type=rtype, first=first, last=last, vendor=vendor, device=device, version=version, date=date,
                        name=r[44:63].decode("ascii").rstrip(), records=n if k == 0 else None))
    return out
