# SPDX-License-Identifier: MIT
"""Meshtastic and MeshCore air-frame field parsing (no decryption).

Meshtastic: the 16-byte packet header documented in Meshtastic's "Mesh Broadcast Algorithm" page, the modem
presets of its "Radio Settings" page, and the default-channel frequency slot rule. MeshCore: the packet format of
MeshCore's ``docs/packet_format.md``.
"""

import struct
from dataclasses import dataclass

__all__ = [
    "MESHTASTIC_PRESETS", "MESHTASTIC_SYNC_WORD", "MeshtasticHeader", "parse_meshtastic", "djb2",
    "meshtastic_slot", "MESHCORE_SYNC_WORD", "MESHCORE_ROUTE", "MESHCORE_PAYLOAD", "MeshCorePacket",
    "parse_meshcore",
]

MESHTASTIC_SYNC_WORD = 0x2B
MESHTASTIC_PREAMBLE = 16

# name: (SF, CR 1..4 = 4/5..4/8, BW Hz)
MESHTASTIC_PRESETS = {
    "ShortTurbo": (7, 1, 500e3),
    "ShortFast": (7, 1, 250e3),
    "ShortSlow": (8, 1, 250e3),
    "MediumTurbo": (9, 1, 500e3),
    "MediumFast": (9, 1, 250e3),
    "MediumSlow": (10, 1, 250e3),
    "LongTurbo": (11, 4, 500e3),
    "LongFast": (11, 1, 250e3),
    "LongModerate": (11, 4, 125e3),
    "LongSlow": (12, 4, 125e3),
}


@dataclass
class MeshtasticHeader:
    dest: int
    sender: int
    packet_id: int
    flags: int
    channel_hash: int
    next_hop: int
    relay_node: int
    payload: bytes

    @property
    def hop_limit(self):
        return self.flags & 7

    @property
    def want_ack(self):
        return bool(self.flags & 0x08)

    @property
    def via_mqtt(self):
        return bool(self.flags & 0x10)

    @property
    def hop_start(self):
        return (self.flags >> 5) & 7

    @property
    def broadcast(self):
        return self.dest == 0xFFFFFFFF

    def node(self, which="sender"):
        return "!%08x" % getattr(self, which)


def parse_meshtastic(frame):
    """16-byte header (little-endian u32 fields) + encrypted payload. Returns None if shorter than 16 bytes."""
    b = bytes(frame)
    if len(b) < 16:
        return None
    dest, sender, pid = struct.unpack_from("<III", b, 0)
    return MeshtasticHeader(dest, sender, pid, b[12], b[13], b[14], b[15], b[16:])


def djb2(text):
    h = 5381
    for c in text.encode() if isinstance(text, str) else bytes(text):
        h = (h * 33 + c) & 0xFFFFFFFF
    return h


def meshtastic_slot(name, f_start_hz, f_end_hz, bw_hz):
    """Default-slot rule (channel_num 0): slot = djb2(name) mod n_slots; returns (slot, centre_hz).
    ``name`` = the primary channel's name, or the preset's display name when blank."""
    n = int((f_end_hz - f_start_hz) // bw_hz)
    slot = djb2(name) % n
    return slot, f_start_hz + bw_hz / 2 + slot * bw_hz


MESHCORE_SYNC_WORD = 0x12
MESHCORE_ROUTE = {0: "transport-flood", 1: "flood", 2: "direct", 3: "transport-direct"}
MESHCORE_PAYLOAD = {0: "REQ", 1: "RESPONSE", 2: "TXT_MSG", 3: "ACK", 4: "ADVERT", 5: "GRP_TXT", 6: "GRP_DATA",
                    7: "ANON_REQ", 8: "PATH", 9: "TRACE", 10: "MULTIPART", 11: "CONTROL", 15: "RAW_CUSTOM"}


@dataclass
class MeshCorePacket:
    header: int
    transport_codes: tuple       # (u16, u16) for route types 0 and 3, else None
    path_length: int
    path: list                   # hashes as bytes
    payload: bytes
    error: str = ""

    @property
    def route_type(self):
        return self.header & 3

    @property
    def route(self):
        return MESHCORE_ROUTE[self.route_type]

    @property
    def payload_type(self):
        return (self.header >> 2) & 0xF

    @property
    def payload_name(self):
        return MESHCORE_PAYLOAD.get(self.payload_type, "type%d" % self.payload_type)

    @property
    def payload_version(self):
        return self.header >> 6

    @property
    def hop_count(self):
        return self.path_length & 0x3F

    @property
    def hash_size(self):
        return (self.path_length >> 6) + 1


def parse_meshcore(frame):
    """Split a MeshCore packet into its fields. Malformed packets come back with ``error`` set."""
    b = bytes(frame)
    if len(b) < 2:
        return MeshCorePacket(b[0] if b else 0, None, 0, [], b"", "short")
    hdr = b[0]
    pos = 1
    tc = None
    if hdr & 3 in (0, 3):
        if len(b) < pos + 4 + 1:
            return MeshCorePacket(hdr, None, 0, [], b"", "short")
        tc = struct.unpack_from("<HH", b, pos)
        pos += 4
    pl = b[pos]
    pos += 1
    count, size = pl & 0x3F, (pl >> 6) + 1
    err = ""
    if size == 4:
        err = "reserved hash size"
    n = count * size
    if n > 64:
        err = err or "path too long"
    if pos + n > len(b):
        return MeshCorePacket(hdr, tc, pl, [], b"", err or "short")
    path = [b[pos + i * size:pos + (i + 1) * size] for i in range(count)]
    pos += n
    payload = b[pos:]
    if len(payload) > 184:
        err = err or "payload too long"
    return MeshCorePacket(hdr, tc, pl, path, payload, err)
