"""Frame sequences of the BleTx golden traces (tests/data/bletx_golden.npz, test_tx_golden.py). Random payloads."""
import numpy as np


def _pdu(seed, length):
    rng = np.random.default_rng(seed)
    return bytes([int(rng.integers(0, 256)), length]) + bytes(rng.integers(0, 256, length, dtype=np.uint8).tolist())


CASES = {
    "adv_empty": [{"payload": _pdu(0, 0)}],
    "adv_slow": [{"payload": _pdu(9, 9), "ch": 39, "gap": 300}],                     # a byte every ~2.6 us
    "data_ch": [{"payload": _pdu(5, 5), "aa": 0x50654E5D, "ch": 12, "ci": 0x6B3C1A}],  # preamble 0x55
    "underrun": [{"payload": _pdu(7, 6), "gap": 1200}],                               # bytes too slow: closed early
    "long": [{"payload": _pdu(21, 40), "aa": 0x71764129, "ch": 3, "ci": 0x123456}],
    "back_to_back": [{"payload": _pdu(11, 3), "ch": 2}, {"payload": _pdu(12, 0), "ch": 17},
                     {"payload": _pdu(13, 1), "aa": 0x12345678, "ch": 30, "ci": 0x0F0F0F}],
}
