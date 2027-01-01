#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""A TCP front for an Etherbone slave on UDP, in litex_server's framing: for tools that only speak TCP or only IPv4.

    ebrelay.py SLAVE [--port 1234] [--iface IF] [--listen 1234] [--banner auto|on|off]

LiteX's clients (litex_cli, litescope, RemoteClient) talk to litex_server over TCP, and wishbone-tool's UDP mode binds
0.0.0.0 and so cannot reach an IPv6 link-local slave; its --ethernet-tcp mode can reach this. The relay is
litex_server's TCP side without a bus of its own: every packet the client sends goes to the slave as one datagram, and
the slave's reply goes back on the stream.

    ebrelay.py fe80::1234 --iface usb0 --listen 1234
    litex_cli --csr-csv csr.csv --read some_register
    wishbone-tool --ethernet-host 127.0.0.1 --ethernet-port 1234 --ethernet-tcp 0xf0000000

What it is not: a bridge between Etherbone dialects. The client's records reach the slave as they are, so the slave
has to accept what the client sends (docs/INTEROP.md: record flags, padding).
"""
import argparse, collections, select, socket, sys, threading, time

try:
    from amaranth_etherbone import codec as EB
except ImportError:                                  # run from a checkout without the package installed
    import os
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
    from amaranth_etherbone import codec as EB


class TcpRelay:
    """litex_server's TCP side (litex/tools/litex_server.py: a banner, then Etherbone packets framed by their own
    headers, EtherboneIPC.receive_packet), forwarded one packet per datagram over UDP to the slave. A request with
    reads waits for its reply (`timeout`; sent again up to `retries` times, but only when it has no writes: a lost
    reply to a packet with writes is not a reason to write twice); the reply goes back on the TCP stream.

    banner: litex_server sends "CommUDP:<ip>:<port>" on accept and LiteX's client waits for it before its first
    packet; wishbone-tool --ethernet-tcp does not read it and sends at once, so a banner sent to it is taken as the
    first reply (measured: a read returned 0x313a3132, the banner's "1:12").
    "auto" (default) waits AUTO_BANNER_S for the client: a client that speaks first gets no banner, a silent one gets
    it. True / False force it."""

    AUTO_BANNER_S = 0.3

    def __init__(self, slave, port=1234, bind="127.0.0.1", banner="auto", timeout=1.0, retries=2, log=print):
        self.slave = slave                          # the slave's UDP address: (host, port) or IPv6's 4-tuple with scope
        self.family = socket.AF_INET6 if ":" in slave[0] else socket.AF_INET
        self.port, self.bind, self.banner, self.timeout, self.retries, self.log = port, bind, banner, timeout, \
            retries, log
        self.srv = None; self.thread = None; self._stop = threading.Event(); self.st = collections.Counter()
        self._quiet_since = None                    # when the client now connected was accepted, until its first packet

    def silent_s(self):
        """Seconds the present client has been connected without sending a packet; None without such a client."""
        t = self._quiet_since
        return None if t is None else time.monotonic() - t

    def start(self):
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind((self.bind, self.port)); self.srv.listen(1)
        self.port = self.srv.getsockname()[1]
        self.thread = threading.Thread(target=self._run, name="ebrelay", daemon=True); self.thread.start()
        return self

    def close(self):
        self._stop.set()
        if self.srv is not None:
            try: self.srv.close()
            except OSError: pass
        if self.thread is not None: self.thread.join(2.0)

    def _run(self):
        while not self._stop.is_set():
            try: c, _a = self.srv.accept()
            except OSError: break
            self._quiet_since = time.monotonic()
            u = socket.socket(self.family, socket.SOCK_DGRAM)
            try:
                send = self.banner
                if send == "auto":
                    r, _, _ = select.select([c], [], [], self.AUTO_BANNER_S)
                    send = not r; self.st["banner" if send else "no_banner"] += 1
                if send: c.sendall(b"CommUDP:%s:%d" % (self.bind.encode(), self.port))   # litex_server's form
                while True:
                    pkt = self._recv_packet(c)
                    if pkt is None: break
                    self._quiet_since = None; self.st["packets"] += 1
                    rep = self._forward(u, pkt)
                    if rep is not None: c.sendall(rep)
            except OSError as e:
                self.log("ebrelay: %s" % e)
            finally:
                self._quiet_since = None
                c.close(); u.close()

    @staticmethod
    def _recv_exact(c, n):
        b = b""
        while len(b) < n:
            x = c.recv(n - len(b))
            if not x: return None
            b += x
        return b

    def _recv_packet(self, c):
        """One packet: the 8-byte header (with LiteX's 4 pad bytes) and one record, sized from its counts (32-bit)."""
        h = self._recv_exact(c, 12)
        if h is None: return None
        wc, rc = h[10], h[11]
        body = self._recv_exact(c, 4 * (wc + rc + (wc > 0) + (rc > 0))) if (wc or rc) else b""
        return None if body is None else h + body

    def _forward(self, u, pkt):
        try: m = EB.decode(pkt)
        except EB.EbError: self.st["bad"] += 1; return None
        has_r = any(r.reads for r in m.records)
        has_w = any(r.writes for r in m.records)
        for _ in range(1 + (0 if has_w or not has_r else self.retries)):
            u.sendto(pkt, self.slave); self.st["tx"] += 1
            if not has_r: return None
            dl = time.monotonic() + self.timeout
            while time.monotonic() < dl:
                r, _, _ = select.select([u], [], [], max(0.0, dl - time.monotonic()))
                if not r: break
                rep, _src = u.recvfrom(4096)
                self.st["rx"] += 1
                return rep
        self.st["lost"] += 1
        self.log("ebrelay: no reply from the slave (%s)" % ("writes: not resent" if has_w else "gave up"))
        return None


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("slave", help="the slave's address")
    ap.add_argument("--port", type=int, default=1234, help="the slave's UDP port (default 1234, LiteX's)")
    ap.add_argument("--iface", help="the interface, for a link-local IPv6 address")
    ap.add_argument("--listen", type=int, default=1234, help="TCP port on 127.0.0.1 (default 1234, litex_server's)")
    ap.add_argument("--banner", choices=("auto", "on", "off"), default="auto",
                    help="litex_server's banner: auto = only to a client that waits for it (LiteX does, wishbone-tool "
                         "does not)")
    a = ap.parse_args(argv)
    if ":" in a.slave: dst = (a.slave, a.port, 0, socket.if_nametoindex(a.iface) if a.iface else 0)
    else: dst = (a.slave, a.port)
    rel = TcpRelay(dst, port=a.listen, banner={"auto": "auto", "on": True, "off": False}[a.banner]).start()
    print("ebrelay: tcp 127.0.0.1:%d -> udp %s port %d" % (rel.port, a.slave, a.port), flush=True)
    try:
        while True: time.sleep(3600)
    except KeyboardInterrupt:
        rel.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
