#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""GDB on a VexRiscv core behind an Etherbone slave on UDP: wishbone-tool's GDB server through ebrelay's TCP front, with
what that takes to be dependable, and a small GDB remote protocol client for a check without gdb.

    ebgdb.py SLAVE [--port 1234] [--iface IF] [--ram-addr 0]      halt, registers, pc, one RAM word, resume

wishbone-tool (litex-hub/wishbone-utils; built from source) serves GDB for a VexRiscv whose debug bus is on the
Wishbone bus the slave masters (wishbone-tool's own default address for it, or its --debug-offset). The pieces:

    wbtool_path() -> path or None          $WISHBONE_TOOL, then $PATH
    start_wbtool(cmd, relay)               start it and see its first packet, again when it hangs at start -> (process, hangs)
    GdbClient(port)                        the remote serial protocol over TCP: cmd(pkt), interrupt(), close()
    gdb_check(slave, ram_word=None, ...)   halt, registers, pc, a RAM peek, resume -> dict(ok, text, ...)

What wishbone-tool does that matters (wishbone-tool/crates/core/riscv/mod.rs, server/mod.rs; found by running it,
December 2026):
- it HALTS the core when its GDB server starts (the MMU probe: halt, read / write / read satp, resume) and again on
  every GDB connection. Whatever the core runs in real time stops meanwhile;
- it cannot see a Wishbone error (it never reads Etherbone's config register 0): when the debug bus answers with an
  error, every read is 0 and it reports a running core with all-zero registers. Read the slave's error register
  yourself before believing it;
- it can hang at start (crates/bridge/src/bridges/ethernet.rs): its connect thread posts OpenedDevice once, and
  connect(), called after, clears the slot and waits for it. When the TCP connect is done first the message is lost: the
  tool sits connected, sends nothing, prints nothing and never opens its GDB port (3 of 200 starts when pinned to
  one CPU, 0 of 400 unpinned on a quiet host). start_wbtool() recognises that and starts it again;
- 4-byte memory reads are bus reads of the CPU address, 1- and 2-byte reads too (shifted words).
"""
import argparse, os, shutil, socket, subprocess, sys, time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ebrelay import TcpRelay  # noqa: E402

GDB_REGS = 33                              # x0..x31 + pc, what wishbone-tool's 'g' returns (no satp: no MMU)


def wbtool_path():
    """$WISHBONE_TOOL, else wishbone-tool on PATH; None when there is none."""
    p = os.environ.get("WISHBONE_TOOL")
    if p: return p if os.access(p, os.X_OK) else None
    return shutil.which("wishbone-tool")


def free_tcp_port():
    s = socket.socket(); s.bind(("127.0.0.1", 0)); p = s.getsockname()[1]; s.close()
    return p


class GdbError(RuntimeError):
    pass


WBTOOL_HANG_S = 2.0          # connected to the relay this long without a packet: hung (a healthy start sends in ~2 ms)
WBTOOL_TRIES = 5


def start_wbtool(cmd, relay, **popen):
    """Popen(cmd), wishbone-tool against `relay` (ebrelay.TcpRelay), once it has sent its first packet or exited; killed
    and started again when it hangs at start (module docstring). -> (process, number of hung starts)."""
    for hung in range(WBTOOL_TRIES):
        n0 = relay.st["packets"]
        p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, **popen)
        while (relay.silent_s() or 0) < WBTOOL_HANG_S:
            if relay.st["packets"] > n0 or p.poll() is not None: return p, hung
            time.sleep(0.01)
        p.kill(); p.communicate()
        dl = time.monotonic() + 2.0                 # the relay sees that client go before the next one connects
        while relay.silent_s() is not None and time.monotonic() < dl: time.sleep(0.01)
    raise GdbError("wishbone-tool hung at start %d times (connected to the relay, sent nothing)" % WBTOOL_TRIES)


class GdbClient:
    """The GDB remote serial protocol, client side, as much as the gdb stage needs: packets with checksums and acks
    (no no-ack mode), and the ^C interrupt."""

    def __init__(self, port, host="127.0.0.1", timeout=10.0, connect_s=10.0, server=None):
        """server: the server's Popen; no more waiting for its port once it has exited."""
        dl = time.monotonic() + connect_s
        while True:
            try:
                self.s = socket.create_connection((host, port), timeout=timeout); break
            except OSError:
                if server is not None and server.poll() is not None:
                    raise GdbError("the gdb server exited (code %d) before it listened" % server.returncode)
                if time.monotonic() > dl: raise
                time.sleep(0.1)
        self.buf = b""

    def close(self):
        try: self.s.close()
        except OSError: pass

    def _byte(self):
        while not self.buf:
            b = self.s.recv(4096)
            if not b: raise GdbError("gdb server closed the connection")
            self.buf += b
        c, self.buf = self.buf[:1], self.buf[1:]
        return c

    def _packet(self):
        """The next $...#cc packet (acks and noise before it skipped); sends '+'."""
        while self._byte() != b"$": pass
        body = b""
        while True:
            c = self._byte()
            if c == b"#": break
            body += c
        cs = self._byte() + self._byte()
        if int(cs, 16) != sum(body) & 0xFF: raise GdbError("bad checksum on %r" % body)
        self.s.sendall(b"+")
        return body.decode("ascii", "replace")

    def cmd(self, pkt):
        """Send one packet and return the reply packet's body."""
        b = pkt.encode("ascii")
        self.s.sendall(b"$" + b + b"#%02x" % (sum(b) & 0xFF))
        return self._packet()

    def interrupt(self):
        self.s.sendall(b"\x03")
        return self._packet()


def _le32(hex8):
    return int.from_bytes(bytes.fromhex(hex8), "little")


def gdb_check(slave, ram_addr=0x0, ram_word=None, wbtool=None, timeout=10.0, log=None):
    """wishbone-tool's GDB server through a TcpRelay to `slave` (the Etherbone slave's UDP address): connect (the server
    halts the core), '?', ^C, 'g' (33 registers), 'p20' (pc), 'm<ram_addr>,4' (compared with ram_word when given; a
    callable is called right after, while the core is still halted), then 'D' (the server resumes the core).
    -> dict(ok, text, regs, pc, ram, steps); ok None when there is no wishbone-tool."""
    log = log or (lambda m: None)
    wbtool = wbtool or wbtool_path()
    if not wbtool: return dict(ok=None, text="skip: wishbone-tool not found (on PATH, or $WISHBONE_TOOL)")
    rel = TcpRelay(slave, port=0, banner=False, log=log).start()
    gport = free_tcp_port()
    cmdline = [wbtool, "--ethernet-host", "127.0.0.1", "--ethernet-port", str(rel.port), "--ethernet-tcp",
               "-s", "gdb", "--gdb-port", str(gport)]
    steps, out = [], dict(ok=False, cmdline=" ".join(cmdline), regs=None, pc=None, ram=None)
    g = p = None
    try:
        p, out["hung_starts"] = start_wbtool(cmdline, rel)
        g = GdbClient(gport, timeout=timeout, server=p)
        steps.append(("?", g.cmd("?")))
        steps.append(("^C", g.interrupt()))
        regs = g.cmd("g")
        if len(regs) != 8 * GDB_REGS: raise GdbError("'g' returned %d hex digits, not %d" % (len(regs), 8 * GDB_REGS))
        out["regs"] = [_le32(regs[8 * k:8 * k + 8]) for k in range(GDB_REGS)]
        out["pc"] = _le32(g.cmd("p20"))
        m = g.cmd("m%x,4" % ram_addr)
        out["ram"] = _le32(m) if len(m) == 8 else None
        if callable(ram_word): ram_word = ram_word()     # e.g. the same word over Etherbone, while still halted
        steps.append(("D", g.cmd("D")))
        ok = out["pc"] == out["regs"][32] and out["regs"][0] == 0 and out["ram"] is not None \
            and (ram_word is None or out["ram"] == ram_word)
        out.update(ok=ok, text="wishbone-tool GDB via relay: halted (%s), pc 0x%08x, sp 0x%08x, RAM[0x%x] = %s%s; "
                   "detached (resume)" % (steps[1][1], out["pc"], out["regs"][2], ram_addr,
                                          "0x%08x" % out["ram"] if out["ram"] is not None else m,
                                          "" if ram_word is None else (" (bus read 0x%08x: %s)" % (
                                              ram_word, "same" if out["ram"] == ram_word else "DIFFERS"))))
    except (OSError, GdbError) as e:
        out.update(ok=False, text="wishbone-tool GDB via relay failed: %r" % (e,))
    finally:
        if g is not None: g.close()
        tail = ""
        if p is not None:
            p.terminate()
            try: tail = p.communicate(timeout=5)[0]
            except subprocess.TimeoutExpired: p.kill(); tail = p.communicate()[0]
        rel.close()
        out["wbtool_log"] = tail[-2000:]
        if out.get("hung_starts"): out["text"] += "; wishbone-tool hung at start %d time(s), started again" % out["hung_starts"]
        if out["regs"] is None and tail.strip(): out["text"] += "; wishbone-tool: %s" % tail.strip()[-300:]
        out["relay"] = dict(rel.st)
    out["steps"] = steps
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("slave", help="the Etherbone slave's address")
    ap.add_argument("--port", type=int, default=1234); ap.add_argument("--iface", help="for a link-local IPv6 address")
    ap.add_argument("--ram-addr", type=lambda x: int(x, 0), default=0, help="address of the word to read")
    a = ap.parse_args(argv)
    if ":" in a.slave: dst = (a.slave, a.port, 0, socket.if_nametoindex(a.iface) if a.iface else 0)
    else: dst = (a.slave, a.port)
    r = gdb_check(dst, ram_addr=a.ram_addr, log=print)
    print(r["text"])
    return 0 if r["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
