# Changelog

## 0.1.0 (unreleased)

First release.

- `frames`: Ethernet frame builders (UDP over IPv4 and IPv6, ARP, Neighbour Discovery, ICMP and ICMPv6 echo, with the
  replies to them), the Internet checksum, IPv6 address helpers, and `HostStack`, a model of a host's IP / UDP input.
- `responder`: `NetResponder`, ARP / Neighbour Discovery / ICMP echo from fixed addresses, frames in and frames out.
- `fifo`: `FrameFifo`, a word FIFO for frame streams that carries each frame's length.
