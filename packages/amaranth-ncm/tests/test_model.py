"""The host receive model (amaranth_ncm.model) against hand-made NTBs: every NTH16 / NDP16 / entry check, the USB
transfer rules, and the transmit model against the device-side reference parser."""
import struct

import pytest

from amaranth_ip import frames as F
from amaranth_ncm import model as G

DEV_MAC = bytes.fromhex("020000000001")


def frame(n=100, tag=0):
    return F.build_udp6(b"\x33\x33\0\0\0\1", DEV_MAC, F.eui64_ll(DEV_MAC), bytes.fromhex("ff02" + "00" * 13 + "01"),
                        5005, 5005, bytes([tag]) * n)


def rx(ntb, rx_max=16384):
    r = G.CdcNcmRx(rx_max)
    ok, frames = r.rx_fixup(ntb)
    return r, ok, frames


# ---- NTH16 / NDP16 checks, one by one ---------------------------------------------------------------------

def test_good_ntb():
    fs = [frame(100, 1), frame(33, 2), frame(1500, 3)]
    r, ok, got = rx(G.build_ntb(1, fs))
    assert ok and got == fs and r.stats.rx_ntbs == 1


def test_too_short():
    r, ok, got = rx(G.build_ntb(1, [frame()])[:19])
    assert not ok and r.stats.rx_errors == 1 and "too short" in r.stats.log[0]


def test_bad_nth_signature():
    b = bytearray(G.build_ntb(1, [frame()])); b[0] ^= 1
    r, ok, got = rx(bytes(b))
    assert not ok and got == []


def test_block_length_vs_rx_max():
    """wBlockLength is only compared with rx_max; it is not a bound on the parse (the transfer length is)."""
    fs = [frame(100)]
    ntb = bytearray(G.build_ntb(1, fs))
    struct.pack_into("<H", ntb, 8, 16385)
    assert not rx(bytes(ntb))[1]
    struct.pack_into("<H", ntb, 8, 16384)
    r, ok, got = rx(bytes(ntb))
    assert ok and got == fs                      # wBlockLength > transfer: not checked
    struct.pack_into("<H", ntb, 8, 0)
    assert rx(bytes(ntb))[2] == fs               # 0: also not checked
    # an NTB longer than rx_max is rejected whole
    big = G.build_ntb(1, [frame(16000)], block_len=16388)
    r, ok, got = rx(big, 16384)
    assert not ok and got == []


def test_whole_transfer_bounds_frames_not_wblocklength():
    """A frame past wBlockLength but inside the transfer is delivered: the transfer's length is the bound."""
    fs = [frame(100), frame(200)]
    ntb = bytearray(G.build_ntb(1, fs))
    struct.pack_into("<H", ntb, 8, 40)
    assert rx(bytes(ntb))[2] == fs


def test_sequence_glitch_only_counts():
    r = G.CdcNcmRx(16384)
    for s in (0, 1, 2, 5, 6, 0xFFFF, 0, 1):
        assert r.rx_fixup(G.build_ntb(s, [frame()]))[0]
    assert r.stats.seq_glitches == 2             # 2 -> 5 and 6 -> 0xffff; 0xffff -> 0 is the legal wrap


def test_first_sequence_zero_is_not_a_glitch():
    r = G.CdcNcmRx(16384)
    r.rx_fixup(G.build_ntb(0, [frame()]))
    r.rx_fixup(G.build_ntb(1, [frame()]))
    assert r.stats.seq_glitches == 0


def test_ndp_offset_past_end():
    ntb = bytearray(G.build_ntb(1, [frame()]))
    struct.pack_into("<H", ntb, 10, len(ntb) - 4)
    assert not rx(bytes(ntb))[1]


def test_ndp_length_min():
    ntb = bytearray(G.build_ntb(1, [frame()]))
    struct.pack_into("<H", ntb, 16, 0x0C)
    assert not rx(bytes(ntb))[1]


def test_ndp_length_past_end():
    ntb = bytearray(G.build_ntb(1, [frame(20)]))
    struct.pack_into("<H", ntb, 16, 8 + 4 * 100)
    r, ok, got = rx(bytes(ntb[:200]))
    assert not ok


def test_bad_ndp_signature_is_not_an_error():
    """A bad NDP16 signature skips to wNextNdpIndex (err_ndp) and the NTB still counts as received."""
    ntb = bytearray(G.build_ntb(1, [frame()])); ntb[12] ^= 1
    r, ok, got = rx(bytes(ntb))
    assert ok and got == [] and r.stats.bad_ndp_sign == 1 and r.stats.rx_ntbs == 1


def test_empty_first_entry():
    ntb = bytearray(G.build_ntb(1, [frame()]))
    struct.pack_into("<HH", ntb, 20, 0, 0)
    r, ok, got = rx(bytes(ntb))
    assert ok and got == [] and r.stats.empty_ndp == 1


def test_entries_after_null_ignored():
    fs = [frame(10, 1), frame(10, 2), frame(10, 3)]
    ntb = bytearray(G.build_ntb(1, fs))
    struct.pack_into("<HH", ntb, 24, 0, 0)       # entry 1 = null
    assert rx(bytes(ntb))[2] == fs[:1]


def test_bad_entry_stops_rest():
    fs = [frame(10, 1), frame(10, 2), frame(10, 3)]
    ntb = bytearray(G.build_ntb(1, fs))
    struct.pack_into("<HH", ntb, 24, 100, 13)    # entry 1 shorter than ETH_HLEN
    r, ok, got = rx(bytes(ntb))
    assert ok and got == fs[:1] and r.stats.ignored_frames == 1
    struct.pack_into("<HH", ntb, 24, len(ntb) - 10, 20)    # runs past the transfer
    assert rx(bytes(ntb))[2] == fs[:1]


def test_frame_longer_than_rx_max_rejected():
    f = frame(3000)
    ntb = G.build_ntb(1, [f])
    assert rx(ntb, 2048)[2] == [] and rx(ntb, 4096)[2] == [f]


def test_ndp_chain_and_loopcount():
    """wNextNdpIndex chains; a self-loop stops after 51 NDPs."""
    f = frame(10)
    ntb = bytearray(G.build_ntb(1, [f]))
    struct.pack_into("<H", ntb, 18, 12)          # NDP -> itself
    r, ok, got = rx(bytes(ntb))
    assert ok and len(got) == 51


def test_ndp32_signature_in_ndp16_slot():
    ntb = bytearray(G.build_ntb(1, [frame()]))
    struct.pack_into("<I", ntb, 12, 0x304D434E | 0x01000000)
    assert rx(bytes(ntb))[2] == []


# ---- usbnet / USB transfer rules --------------------------------------------------------------------------------

def test_usb_transfers_cut():
    a = bytes(range(256)) * 64                   # 16 KiB full buffer
    b = b"\x01" * 1000                           # short end
    assert G.usb_transfers([(a, False), (b, True)], 32768) == [a + b]
    assert G.usb_transfers([(a, False), (a, False)], 32768) == [a + a]        # exactly full URB: complete
    # an NTB longer than the URB splits over two transfers (the host then rejects both)
    assert G.usb_transfers([(a, False), (a, False), (b, True)], 32768) == [a + a, b]
    with pytest.raises(G.UsbOverflow):
        G.usb_transfers([(a, False), (b, True)], 16384 + 512)                 # packet crosses the URB end
    with pytest.raises(ValueError):
        G.usb_transfers([(b"\0" * 2048, True)], 32768)                         # PKTEND on 1 KiB multiple
    assert G.usb_transfers([(a, False)], 65536) == [None]                     # still pending


def test_receive_short_transfer_counts_length_error():
    r = G.CdcNcmRx(16384)
    assert r.receive([b"\0" * 10]) == [] and r.stats.rx_length_errors == 1


# ---- host transmit --------------------------------------------------------------------------------------------------

def test_linux_tx_round_trip():
    """Frames through the transmit model come back from the reference parser, one or many per NTB, at every payload
    remainder; no NTB ends on a max-packet multiple below the maximum."""
    fs = [frame(n, n & 0xFF) for n in (0, 1, 2, 3, 100, 500, 900, 64)]
    for rem in range(4):
        for most in (1, 3, 0):
            ntbs = G.LinuxNcmTx(ndp_out_remainder=rem, max_datagrams=most).build_all(fs)
            assert sum((G.parse_out_ntb(t) for t in ntbs), []) == fs
            assert [struct.unpack_from("<H", t, 6)[0] for t in ntbs] == list(range(len(ntbs)))
            assert all(len(t) == 2048 or len(t) % 1024 for t in ntbs)
