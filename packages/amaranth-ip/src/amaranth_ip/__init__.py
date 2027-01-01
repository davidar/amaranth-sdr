"""Ethernet / IP pieces for Amaranth designs: frame builders and a host input model (`frames`, pure Python), a responder
for ARP, Neighbour Discovery and ICMP echo (`responder`) and a frame FIFO (`fifo`); the last two are imported on their
own: they need Amaranth, `frames` does not."""
from . import frames

__all__ = ["frames"]
