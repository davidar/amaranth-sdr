# Etherbone interoperability notes

What the stock Etherbone tools accept and expect, found while bringing up a 32-bit Etherbone slave (UDP over IPv6,
gateware) and the codec in this package. Tools: libetherbone and its eb-* tools (etherbone-core), wishbone-tool
(litex-hub wishbone-utils) with its GDB server, and LiteX's litex_client. Every finding below was seen against a
software model of the slave and against the gateware in simulation; the codec's `Slave` follows the same rules.

## 1. The tools

| tool | source | licence | notes |
|---|---|---|---|
| libetherbone 2.1.4 and eb-ls, eb-read, eb-write, eb-put, eb-get, eb-find, eb-snoop, eb-tunnel | gitlab.com/ohwr/project/etherbone-core (`api/`) | LGPL-3 | No distribution package was available. Without libtool, the 23 library sources and the tools build with gcc by hand and a written config.h (eb-tunnel and eb-discover use library-internal symbols, so they link the objects). |
| wishbone-tool 0.7.9 | github.com/litex-hub/wishbone-utils | Apache-2.0 | `cargo build --release` in `wishbone-tool/`. |
| litex_client (litex_cli) | github.com/enjoy-digital/litex | BSD-2 | |

Nothing of these tools is copied here; they are used as test partners only.

Addressing: libetherbone takes `udp6/<host>/<port>` and resolves it with getaddrinfo, so a link-local address with a
zone (`udp6/fe80::1%eth0/60368`) works. wishbone-tool's UDP mode binds 0.0.0.0 on the remote port and takes no IPv6
address, and LiteX's tools speak IPv4 too: reach an IPv6-only slave through a small TCP-to-UDP relay (section 4).

## 2. libetherbone against a 32-bit slave

Accepted: probe and widths negotiation; the SDB walk (config register 8 by an RCA read, then the table); reads and
writes; the error register (eb-read and eb-write read config register 0 in the same message and fail the cycle when a
bit is set: `etherbone cycle error: one or more operations failed`, exit 1); replies padded with 4 zero bytes after
the header (read as an empty record); config register 0x28 (MSI granted) = 2, "no MSI"; eb-put of a block into a
FIFO-like window (refused before sending when it would run past the device's end in the SDB table); eb-get of the SDB
table byte for byte; eb-tunnel (TCP to UDP).

- **SDB device ids must be unique per vendor.** With device id = base >> 12, two 1 KiB windows in one 4 KiB page get
  the same id, and `eb-find <host> <vendor> <id>` returns both bases. `sdb.device_id_from_base` uses base >> 8.
- **eb-ls prints no integration record** (its source has a `fixme` for that record type; `-v` says "Device N not
  present (80)"). Check the integration record with eb-get or your own reader (`sdb.decode`).
- **16-bit accesses** to a slave that offers 32/32 only are widened to 32 bits with a warning; with `-f` they are
  refused.
- eb-discover broadcasts; it was not needed.

### libetherbone's own slave (eb-snoop) against this codec

`eb-snoop -a 32 -d 32 <port> 0x1000-0x1fff`, requests built with `codec`, replies decoded with it:

    probe                    -> 4e6f164412345678                 PR | NR, version 1, widths 0x44, the id echoed
    probe, LiteX's 12 bytes  -> (no reply)                       libetherbone ignores the longer probe
    write + read, padded     -> 4e6f1444000f020000000077deadbeef11223344
    read, unpadded           -> 4e6f1444000f020000000099deadbeef11223344
    libeb_read (BCA|RFF|CYC) -> 4e6f14440e0f01000000800011223344   reply flags 0x0e = CYC|WCA|WFF (= reply_for)
    litex_write, wbtool_write -> (no reply)                      write-only messages get none
    cfg_read 0, 4, 8, 12     -> ... 00000000 00000000 00000000 00002000   error status, then its SDB address
    be = 0x3 read            -> ... 0000beef                     it masks partial byte enables

- Its replies carry **no pad**; `codec.decode` reads both forms.
- **Error register scope differs between slaves.** libetherbone's slave clears the error shift register for every
  message; a slave may instead keep shifting across messages (the last 64 operations). Masters read it in the same
  message as the operations, where both agree.
- Its slave keeps a 64 KiB SDB region at its SDB offset, so a read there never errs.

## 3. LiteX

- LiteX's etherbone.py encodes the record flags **bit-reversed** (bca 0x01, rca 0x02, rff 0x04, cyc 0x10, wca 0x20,
  wff 0x40) and its header is 8 bytes (4 zero bytes after the 4-byte header). Its clients always send flags 0, so they
  work with a spec slave. `codec.litex_record` builds such messages as test vectors.
- LiteX's 12-byte probe: a slave that answers it as a probe keeps litex_server happy.
- `litex_cli --regs` reads every register in csr.csv and stops with a KeyError at the first write-only one
  (`CSRRegister.read` refuses mode "wo"). Filter the dump, or skip "wo" rows in `dump_registers` (a 4-line change).
  An unfiltered dump also reads any register whose read stalls the slave.

## 4. wishbone-tool

Through a relay (TCP from wishbone-tool's `--ethernet-tcp` mode to UDP):

- **It does not read litex_server's banner.** A relay that sends the banner first makes wishbone-tool's first read
  return part of the banner text as the value, silently (it would misread a stock litex_server the same way). A relay
  that waits a moment and sends the banner only to a client that has not spoken first serves both LiteX's client and
  wishbone-tool.
- **It never sees a Wishbone error**: it does not read config register 0, so an erring read shows as 0, and its GDB
  server shows a core with all-zero registers when the debug window errs. Check the window yourself first.
- **No bursts over Ethernet** (`--burst-length` fails: its Ethernet bridge has no burst read).
- csr.csv rows (constants, csr_base, csr_register, memory regions) load and resolve by name.

### Its GDB server on a VexRiscv

At start-up it halts the core, probes for an MMU (reads, writes and re-reads satp) and resumes; it halts again on
every GDB connection, and `D` resumes. Registers are read by injecting `addi x0, xN, 0` (pc: `auipc x0, 0`) and
reading the debug result register; CSRs by `csrrs x1, csr, x0`; memory by bus reads of the CPU address. Its flush is
`fence.i` + 3 nops, which does not flush VexRiscv's data cache: a slave that lets the host write RAM while the core is
halted must flush the data cache itself on resume.

- **A resume race**, seen about once in ten runs on a loaded host: after `D` the core was halted again. Its `resume()`
  marks the CPU running first, then restores registers and flushes, and only then writes HALT_CLEAR; its 200 ms poll
  thread can read the status in between, see "halted while running", take it for a halt event and write HALT_SET.
  Each bridge access is a network round trip, so the window is real. Check the status after wishbone-tool exits and
  resume through the debug window if needed.
- **A core held in reset** answers the debug plugin's halt, status and resume (the plugin has its own reset) but never
  takes an injected instruction; wishbone-tool then reads the result register's stale value for every register. The
  slave should answer such injections with a Wishbone error after a timeout, and a checker should count those errors
  and treat "one value in all registers" as a failure.
- No RISC-V gdb is needed to test it: a minimal remote-serial-protocol client (`?`, ^C, `g`, `p20`, `m`, `D`) drives it.
