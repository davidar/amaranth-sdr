# SPDX-License-Identifier: MIT
"""LoRa PHY model, receiver and transmitter written from public documents and a clean-room specification.

Modules:
    model   bit chain both ways (whitening, CRC, header, Hamming, interleavers, Gray mapping)
    tx      waveform synthesis
    rx      float numpy receiver for recorded complex baseband
    frames  Meshtastic and MeshCore air-frame field parsing (no decryption)
    modem   one radio configuration bundled with those calls
"""

from .modem import Modem  # noqa: F401
