# amaranth-ncm

The data path of a USB CDC-NCM network function for [Amaranth HDL](https://amaranth-lang.org/) designs, for an FPGA that
sits behind a USB controller chip (an EZ-USB FX3, for example): the host sees a standard network interface, the FPGA
sees Ethernet frames.

**Data path only.** Descriptors, the class requests (GET_NTB_PARAMETERS, SetNtbInputSize, ...), notifications and the
endpoints themselves are the USB controller's job, usually its firmware's. What the firmware advertises must match the
gateware: dwNtbOutMaxSize at most the parser's `max_ntb_bytes`.

| Module | What it does |
|---|---|
| `amaranth_ncm.parser` | `NcmOutParser` (Amaranth), host -> device: stores each NTB (NCM Transfer Block), checks it, walks its NDP16 chain and puts out the Ethernet frames, realigned to words |
| `amaranth_ncm.wrap` | `NtbWrap` (Amaranth), device -> host: one frame in, one single-datagram NTB out |
| `amaranth_ncm.mux` | `NtbMux` (Amaranth), device -> host: whole NTBs from several sources onto one endpoint, strict priority, per-input start gates, one wSequence |
| `amaranth_ncm.model` | The other side, in Python: a host's NTB-16 receive path (`CdcNcmRx`), USB transfer rules (`usb_transfers`), NTBs as a Linux host lays them out (`LinuxNcmTx`), a reference builder (`build_ntb`) and device-side parser (`parse_out_ntb`) |

`model` is pure Python with no dependency. The gateware needs Amaranth 0.5 (`pip install -e ".[gateware]"`); the
package's `__init__` does not import it. The tests use [amaranth-ip](../amaranth-ip)'s frame builders. For NTBs longer
than one FX3 DMA buffer see `amaranth_fx3.longpackets` in [amaranth-fx3](../amaranth-fx3).

**Provenance.** The parser was written from the rules in [docs/PARSER_RULES.md](docs/PARSER_RULES.md), which cite the
CDC-NCM 1.0 specification (with Errata 1), by an implementer who did not read Linux's cdc_ncm.c. The model was written
from the same specification without consulting kernel code; it replaced an earlier model ported from Linux's driver and
keeps that one's interface. Places where it follows what Linux does and the specification is silent are marked "host
policy" in the code.

## Quick start

```sh
git clone https://github.com/davidar/amaranth-sdr && cd amaranth-sdr/packages/amaranth-ncm
pip install -e ../amaranth-ip -e ".[test]"
python -m pytest -q                    # 48 tests, under half a minute
```

```python
from amaranth import *
from amaranth_ncm.parser import NcmOutParser
from amaranth_ncm.mux import NtbMux

m = Module()
m.submodules.rx = rx = NcmOutParser(max_ntb_bytes=2048)     # = the dwNtbOutMaxSize the firmware advertises
m.submodules.tx = tx = NtbMux(2)                            # input 0 goes first
# OUT endpoint -> rx.i_data / i_last / i_valid / i_ready; rx.o_* -> the frame consumer
# NTB sources -> tx.i[k]["data" / "last" / "valid" / "ready"]; tx.o -> the IN endpoint
```

All streams are 32-bit words in USB byte order, first byte in bits [7:0], in the domain `sync` (rename it with
`DomainRenamer`).

## `NcmOutParser(max_ntb_bytes=2048)`

In: `i_data`, `i_last` (the end of a USB transfer or of the controller's buffer), `i_valid`, `i_ready`. Out: `o_data`,
`o_last`, `o_valid`, `o_ready`, and `o_len`, the frame's length in bytes, held for the whole frame. Each frame starts
with two zero bytes, so its IP header is word aligned, and is zero filled to a whole word.

`max_ntb_bytes` is a power of two; the NTB store is one memory of that size. NTBs are framed by wBlockLength, so several
can share a buffer, and the walk takes up to 8 NDP16s per NTB and any number of datagrams. The input stalls while an NTB
is walked (store and forward: one clock per word in, about one per word out).

Counters: `ntbs`, `dgrams`, `ntb_errors` (bad NTH16 or block length: the rest of the buffer is dropped), `ndp_errors`
(bad NDP16: the walk ends), `dgram_errors` (entry out of bounds: that NDP16 ends).

## `NtbWrap(max_frame_words=520)`

The transmit side at its plainest: every frame leaves as an NTB of its own (NTH16, one NDP16 at offset 12 with one
entry, the frame at offset 30). In: a frame stream as the parser gives it (`i_data`, `i_last`, `i_valid`, `i_ready`,
`i_len`; two zero bytes first, which is what puts the frame at 30: the 28 header bytes are seven words and the frame's
words follow as they come). Out: `o_data`, `o_last`, `o_valid`, `o_ready`. wBlockLength is the frame's end rounded up to
a word, plus one zero word when that would be a multiple of 1024 bytes (the length rule below). wSequence is 0, for
`NtbMux` to write. The source holds `i_valid` and `i_len` from the frame's first word until its last is taken; the NTB's
first word comes two clocks after the frame's is offered.

With [amaranth-ip](../amaranth-ip)'s `NetResponder` between the parser and a wrapper, the function answers ARP,
Neighbour Discovery and ping by itself.

## `NtbMux(n)`

`i[k]` and `o` are dicts of `data`, `last`, `valid`, `ready`; each packet is a complete NTB. The lowest-numbered input
with an NTB waiting goes first, and a started NTB always completes. wSequence (the upper half of word 1) is replaced by
the mux's own count, so sources can leave it 0. `start_ok[k]` (default 1) holds input k at NTB boundaries, for example
while the store behind the output is not nearly empty; `sent[k]` counts its NTBs.

## Host behaviour worth knowing

- **Length rule, device -> host.** An NTB shorter than the host's input size must end on a short packet, so its length
  must not be a multiple of the bulk packet size (1024 bytes at SuperSpeed). Add a zero word inside wBlockLength when it
  would be.
- **Linux, host -> device.** With dwNtbOutMaxSize 2048 at SuperSpeed, Linux does not pad its NTBs; it adds one zero byte
  when the length would be a multiple of 1024 below 2048. An NTB of exactly 2048 bytes ends without a short packet, so
  the next one can follow it in the same controller buffer. The parser handles both.
- **Bundling.** With dwNtbOutMaxSize 16384 Linux packs up to 40 datagrams per NTB (ten of 1514 bytes), pads NTBs
  over 13312 bytes to the full size, and holds a lone datagram for up to about 1.2 ms. wNtbOutMaxDatagrams = 1 avoids
  the wait. A 2048-byte parser refuses such NTBs, so firmware and gateware have to agree.

## Tested

In Amaranth's simulator, against `model`: NTBs in Linux's layout at every datagram alignment, several per buffer,
truncated, malformed and bundled to 16 KiB; and 500 generated NTBs, most of them mutated in some header field, where the
gateware's frames and all five counters must equal a Python model of docs/PARSER_RULES.md (`NCM_RULES_N` raises the
number). The mux is tested for whole NTBs, its sequence, priority and gates. The wrapper: frames of 14 to 2019 bytes, the
header fields, the length rule at each boundary, and the model's receive path takes what it sends.

The checks against Linux are against its behaviour **as modelled**: no kernel runs in the tests.

Size from Yosys 0.72 `synth_xilinx -family xc7 -flatten` (estimates, not place and route): the parser 425 LUTs, 412
flip-flops and one RAMB18 at 2048 bytes, 465 LUTs, 430 flip-flops and four RAMB36 at 16384; the two-input mux 43 LUTs
and 20 flip-flops.

## Limits

- 32-bit words only, and 16-bit NTBs (NTB-16) only: no NTB-32, no CRC mode ("NCM1").
- One NTB in the parser at a time.
- `NtbWrap` puts one frame in each NTB. There is no bundling builder here (several frames per NTB need every length
  before the first frame: a store, or fixed lengths).

## Licence

MIT; see [LICENSE](LICENSE).
