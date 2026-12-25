"""VITA 49 (VRT) for Amaranth designs: the packet codec (`codec`, pure Python + numpy), the tolerant
reader (`read`), the DIFI profile (`difi`) and the gateware packetiser
(`stream`, imported on its own: it needs Amaranth, the codec does not)."""
from . import codec, difi, read

__all__ = ["codec", "difi", "read"]
