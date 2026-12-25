"""VITA 49 (VRT) for Amaranth designs: the packet codec (`codec`, pure Python + numpy) and the gateware packetiser
(`stream`, imported on its own: it needs Amaranth, the codec does not)."""
from . import codec

__all__ = ["codec"]
