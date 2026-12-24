"""amaranth-crypto: a ring-oscillator TRNG with SP 800-90B health tests (trng), and SP 800-90B measurement helpers
(sp80090b)."""
from .trng import RingOscTrng, xilinx_ring, model_ring

__all__ = ["RingOscTrng", "xilinx_ring", "model_ring"]
