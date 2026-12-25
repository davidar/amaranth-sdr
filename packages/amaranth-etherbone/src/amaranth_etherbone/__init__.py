"""Etherbone for Amaranth designs: the protocol codec and a reference slave (`codec`), SDB tables (`sdb`) and the
gateware record engine (`slave`, imported on its own: it needs Amaranth, the other two do not)."""
from . import codec, sdb

__all__ = ["codec", "sdb"]
