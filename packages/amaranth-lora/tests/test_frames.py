# SPDX-License-Identifier: MIT
from amaranth_lora import frames as f


def test_meshtastic_header_example():
    h = f.parse_meshtastic(bytes.fromhex("ffffffff7856341250792d51c6e30078c8c3b14d"))
    assert h.broadcast and h.node() == "!12345678" and h.packet_id == 0x512D7950
    assert (h.hop_limit, h.hop_start, h.want_ack, h.via_mqtt) == (6, 6, False, False)
    assert (h.channel_hash, h.next_hop, h.relay_node) == (0xE3, 0, 0x78)
    assert h.payload == bytes.fromhex("c8c3b14d")
    assert f.parse_meshtastic(b"\x00" * 15) is None


def test_meshtastic_slots():
    assert f.meshtastic_slot("LongFast", 915.0e6, 928.0e6, 250e3) == (19, 919.875e6)
    assert f.meshtastic_slot("LongFast", 902.0e6, 928.0e6, 250e3) == (19, 906.875e6)
    assert f.djb2("") == 5381


def test_presets():
    assert f.MESHTASTIC_PRESETS["LongFast"] == (11, 1, 250e3)
    assert f.MESHTASTIC_PRESETS["LongSlow"] == (12, 4, 125e3)


def test_meshcore_examples():
    p = f.parse_meshcore(bytes.fromhex("2e008004c241716a"))
    assert (p.route, p.payload_name, p.payload_version, p.hop_count) == ("direct", "CONTROL", 0, 0)
    assert p.payload == bytes.fromhex("8004c241716a") and not p.error
    p = f.parse_meshcore(bytes.fromhex("1200a9da1f5f"))
    assert (p.route, p.payload_name) == ("direct", "ADVERT")


def test_meshcore_transport_and_path():
    pkt = bytes([0x00 | (5 << 2)]) + (0x1234).to_bytes(2, "little") + (0xABCD).to_bytes(2, "little")
    pkt += bytes([(1 << 6) | 3]) + bytes(range(6)) + b"msg"
    p = f.parse_meshcore(pkt)
    assert p.route == "transport-flood" and p.payload_name == "GRP_TXT"
    assert p.transport_codes == (0x1234, 0xABCD)
    assert p.hash_size == 2 and p.hop_count == 3 and p.path == [b"\x00\x01", b"\x02\x03", b"\x04\x05"]
    assert p.payload == b"msg"
    assert f.parse_meshcore(bytes([0x01, 0xC1, 0, 0, 0, 0])).error == "reserved hash size"
    assert f.parse_meshcore(bytes([0x01, 0x05, 1])).error == "short"
