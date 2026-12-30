# SPDX-License-Identifier: MIT
"""One radio configuration (SF, bandwidth, coding, sync word, preamble) bundled with the encode / synthesise /
receive calls of this package, for callers that pass a configuration around (applications, tests)."""

from dataclasses import dataclass
from typing import Optional

from . import model, rx, tx

__all__ = ["Modem"]


@dataclass
class Modem:
    sf: int = 7
    bw: float = 125e3
    cr: int = 1                      # 1..4 = 4/5..4/8
    crc: bool = True
    sync_word: int = 0x12
    preamble: int = 8
    signed_sync: bool = False        # LR11x0 form of the sync ids (tx.sync_ids)
    long_interleaving: bool = False  # transmit with the long interleaver (header CR field 5-7)
    ldro: Optional[bool] = None      # None = automatic (model.ldro_auto)
    li_ldro: str = "reduced"         # LDRO + long interleaving reading used when transmitting

    @property
    def n(self):
        """Chips per symbol."""
        return 1 << self.sf

    @property
    def symbol_s(self):
        return self.n / self.bw

    @property
    def ldro_enabled(self):
        return model.ldro_auto(self.sf, self.bw) if self.ldro is None else bool(self.ldro)

    @property
    def cr_field(self):
        """CR field written in the header."""
        return model.cr_field_for(self.cr, self.long_interleaving)

    def sync_ids(self):
        return tx.sync_ids(self.sync_word, self.sf, self.signed_sync)

    def payload_symbols(self, length):
        """Chirps after the 2.25 down-chirps for a payload of ``length`` bytes."""
        return model.n_payload_symbols(self.sf, length, self.cr, self.crc, self.ldro_enabled, False,
                                       self.long_interleaving, self.li_ldro)

    def airtime_s(self, length):
        return (self.preamble + 4.25 + self.payload_symbols(length)) * self.symbol_s

    def encode(self, payload):
        """Payload bytes -> payload chirp ids (header block first)."""
        return model.encode(payload, self.sf, self.cr, self.crc, self.ldro_enabled, False,
                            self.long_interleaving, self.li_ldro)

    def frame_symbols(self, ids):
        return tx.frame_symbols(ids, self.sf, self.preamble, self.sync_word, self.signed_sync)

    def frame_iq(self, payload, fs, t0_chips=0.0):
        """Payload bytes -> complex baseband of the whole frame at ``fs`` (unit amplitude)."""
        return tx.synthesize(self.frame_symbols(self.encode(payload)), self.sf, self.bw, fs, t0_chips)

    def decode(self, ids, li_ldro="both"):
        """Payload chirp ids -> model.Decoded (explicit header)."""
        return model.decode(list(ids), self.sf, self.ldro_enabled, None, li_ldro)

    def receive(self, iq, fs, **kw):
        """rx.receive at this SF / bandwidth / LDRO setting."""
        return rx.receive(iq, fs, self.sf, self.bw, ldro=self.ldro, **kw)
