"""USB CDC-NCM for Amaranth designs: host models and reference NTB builders (`model`, pure Python), and the gateware
(`parser`, `mux`, imported on their own: they need Amaranth, `model` does not)."""
from . import model

__all__ = ["model"]
