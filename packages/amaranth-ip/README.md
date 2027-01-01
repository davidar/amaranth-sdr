# amaranth-ip

Ethernet, IPv4 and IPv6 pieces for [Amaranth HDL](https://amaranth-lang.org/) designs that are not tied to what carries
the frames (a USB network function, a MAC): a responder that makes a device reachable and pingable without a CPU, a
FIFO for frame streams, and the frame builders and host model a test bench needs.

| Module | What it does |
|---|---|
| `amaranth_ip.frames` | Frames as bytes: UDP over IPv4 and IPv6, ARP, Neighbour Solicitation / Advertisement (duplicate address detection too), ICMP and ICMPv6 echo, and the reply to each request; the Internet checksum (`csum16`, `fold`, `inet_csum`); `eui64_ll`, `solicited_node`; `HostStack`, a host's IP / UDP input reduced to accept or drop and the payload a socket reads |
| `amaranth_ip.responder` | `NetResponder` (Amaranth): answers ARP, IPv6 Neighbour Solicitations (duplicate address detection too) and ICMP / ICMPv6 echo from fixed own addresses; frames in, reply frames out |
| `amaranth_ip.fifo` | `FrameFifo` (Amaranth): a word FIFO for a stream of frames, each word stored with its `last` and its frame's length, with a high-water mark |

`frames` is pure Python (no Amaranth import, no other dependency). `responder` and `fifo` need Amaranth 0.5
(`pip install -e ".[gateware]"`); the package's `__init__` does not import it.

**Provenance.** Written from the RFCs (768, 791, 792, 826, 1071, 2464, 4291, 4443, 4861, 6936, 8200), each named where
it is used.

## Quick start

```sh
git clone https://github.com/davidar/amaranth-sdr && cd amaranth-sdr/packages/amaranth-ip
pip install -e ".[test]"
python -m pytest -q                    # 28 tests, about ten seconds
```

```python
from amaranth_ip import frames

host, dev = bytes.fromhex("020000000002"), bytes.fromhex("020000000001")
host_ip, dev_ip = frames.eui64_ll(host), frames.eui64_ll(dev)
request = frames.ns_request(host, host_ip, dev_ip)           # what a block under test receives
expected = frames.na_reply(dev, dev_ip, request)             # what it should send, byte for byte

f = frames.build_udp6(host, dev, dev_ip, host_ip, 5000, 6000, b"hello", checksum=True)
d = frames.HostStack(host, host_ip6=host_ip).deliver(f)
assert d.dport == 6000 and d.payload == b"hello"
```

## Frame streams

A frame is a stream of 32-bit words, first byte in [7:0], with **two zero bytes first** and then the Ethernet frame, so
that the IP header starts on a word: `data`, `last`, `valid`, `ready`, and `len`, the frame's length in bytes without
the two, held for the whole frame.

`FrameFifo(depth)`, domain `sync`. In: that stream as `i_data`, `i_last`, `i_valid`, `i_ready`, `i_len`. Out: the same as `o_*`, and `hwm`, the FIFO's high-water mark
in words. `i_ready` is the FIFO's room only and never depends on `i_valid`, so the input can be one branch of a fork.
This is the stream amaranth-ncm's `NcmOutParser` puts out.

## `NetResponder(router=False)`

Enough of ARP, Neighbour Discovery and ICMP for a device with fixed addresses to be found and pinged: a host can resolve
it, so UDP to it flows, with no CPU and no stack on the device.

| Request | Reply |
|---|---|
| ARP request for `own_ip4` | ARP reply (RFC 826) |
| ICMPv4 echo to `own_ip4` | echo reply (RFC 792); IP header and ICMP checksums verified, the reply's updated by RFC 1624 |
| Neighbour Solicitation for `own_ip6`, to it or to its solicited-node group; from `::` for duplicate address detection | Neighbour Advertisement with the Target Link-Layer Address option (RFC 4861); to `ff02::1` with S = 0 for duplicate address detection |
| ICMPv6 echo to `own_ip6`, or to `ff02::1` from a unicast source | echo reply from `own_ip6` (RFC 4443 4.2) |

Everything else is dropped and counted (`dropped`; `csum_errors` for a request whose checksum is wrong). A frame must
be exactly as long as its IP length says. One frame at a time: the input stalls while a reply goes out (put a
`FrameFifo` in front if the stream has other consumers). Frames up to 2048 bytes.

Ports, domain `sync`: the frame stream below as `i_*` and `o_*`; `own_mac` (48), `own_ip4` (32), `own_ip6` (128), most
significant byte first, with reset values 02:00:00:00:00:01, 169.254.0.1 and fe80::ff:fe00:1 that a design should
replace; counters `arp_replies`, `na_replies`, `echo4_replies`, `echo6_replies`, `dropped`, `csum_errors`.
`router=True` sets the R flag in the advertisements, for a device that also sends Router Advertisements from this
address (RFC 4861 7.2.5: a host clears its router mark on an advertisement with R = 0).

It does not answer for other addresses, fragments, IPv4 options, or IPv6 extension headers, and it has no UDP.

## Host model

`HostStack(host_mac, host_ip4=None, host_ip6=None, no_check6_rx=False).deliver(frame)` returns a `Datagram` or None
(the reasons are counted in `drops`). It checks the destination addresses, the lengths, the IPv4 header checksum and the
UDP checksum. A zero UDP checksum over IPv6 is dropped unless `no_check6_rx` is set (RFC 6936; on Linux the socket option
UDP_NO_CHECK6_RX).

## Tested

`tests/test_responder.py` runs the responder in Amaranth's simulator under random back-pressure: each reply must equal,
byte for byte, what `frames` builds for the request (echo payloads from 0 to 1400 bytes), and what is not for it must be
dropped and counted. `tests/test_frames.py` checks the builders against the RFCs' own examples and field layouts, and every checksum by
verifying it over the finished frame. `tests/test_fifo.py` runs the FIFO in Amaranth's simulator with a slow consumer:
words, `last` and lengths in order, no stall until it is full, nothing lost when it is.

## Limits

No IPv6 extension headers, IPv4 options are skipped by the host model and never built, no fragments, no VLAN tags. The
IPv4 UDP builder sends checksum 0 (none). The only gateware here is the FIFO.

## Licence

MIT; see [LICENSE](LICENSE).
