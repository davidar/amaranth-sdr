"""Transparent TCP splice for an access point run in a rootless container: the clients' TCP connections
end in the CONTAINER's Linux TCP stack instead of travelling through to pasta's.

Why: in the first run on air 62 % of the downlink TCP segments were TCP-level duplicates. The only TCP sender on
the Wi-Fi side of the container was pasta's own TCP (pasta terminates the namespace's connections and re-originates
them on the host), which answers each duplicate ACK by handing its whole window again; on a lossy Wi-Fi leg that
became a storm of 100-200 frames per 50 ms against the relay's queue. With this splice the clients talk to Linux TCP
(SACK, RACK-TLP, CUBIC, TCP small queues against the hwsim radio's pending queue), and pasta's leg is
container-to-host only, which never loses a segment, so its resend logic never runs.

How: the container script installs (nft, iptables-nft fallback; NET_ADMIN of the container's userns suffices, and the
kernel autoloads nft_redir / xt_REDIRECT on first use)

    table ip ap_splice { chain pre { type nat hook prerouting priority dstnat;
        iifname "wlan-ap" ip daddr != 192.168.80.0/24 meta l4proto tcp redirect to :8790 } }

and runs this on 192.168.80.1:8790. Each accepted connection's original destination comes from SO_ORIGINAL_DST
(conntrack); the splice connects there from the container itself (out through pasta, no NAT needed) and copies both
ways with half-close. UDP, ICMP and DNS are untouched (NAT through pasta as before).

    python -m wifihost.tcp_splice --listen 192.168.80.1:8790 [--stats-secs 10]

One line per closed connection (client, destination, bytes each way, seconds) and a summary line per --stats-secs;
JSON totals at SIGTERM. Tests: tests/test_host_tcp_splice.py (a redirect-free loop: the original destination is injected).
"""
import argparse, asyncio, collections, json, signal, socket, struct, sys, time

SO_ORIGINAL_DST = 80                      # linux/netfilter_ipv4.h
BUF = 1 << 16


def original_dst(sock):
    """(ip, port) the client connected to before the redirect, from conntrack (IPv4)."""
    raw = sock.getsockopt(socket.SOL_IP, SO_ORIGINAL_DST, 16)
    port = struct.unpack_from("!H", raw, 2)[0]
    return socket.inet_ntoa(raw[4:8]), port


class Splice:
    def __init__(self, listen=("192.168.80.1", 8790), connect_timeout=15.0, log=print, dst_of=original_dst):
        self.listen, self.connect_timeout, self.log, self.dst_of = listen, connect_timeout, log, dst_of
        self.counts = collections.Counter(); self.active = 0; self.server = None

    async def start(self):
        self.server = await asyncio.start_server(self._client, self.listen[0], self.listen[1], reuse_address=True,
                                                 limit=BUF)
        self.listen = self.server.sockets[0].getsockname()[:2]
        return self

    @staticmethod
    def _nodelay(w):
        s = w.get_extra_info("socket")
        if s is not None:
            try: s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            except OSError: pass

    async def _pipe(self, r, w, key):
        n = 0
        try:
            while True:
                b = await r.read(BUF)
                if not b: break
                w.write(b); n += len(b)
                await w.drain()
            if w.can_write_eof(): w.write_eof()
        except (ConnectionError, OSError):
            self.counts["reset_" + key] += 1
        finally:
            self.counts["bytes_" + key] += n
        return n

    async def _client(self, cr, cw):
        t0 = time.monotonic()
        peer = cw.get_extra_info("peername")
        self.counts["accepted"] += 1
        try:
            dst = self.dst_of(cw.get_extra_info("socket"))
        except OSError as e:
            self.counts["no_orig_dst"] += 1; self.log("splice: %s: no original destination (%s)" % (peer, e))
            cw.close(); return
        if tuple(dst) == tuple(self.listen):
            self.counts["loop"] += 1; cw.close(); return        # a direct connection to the splice port itself
        try:
            ur, uw = await asyncio.wait_for(asyncio.open_connection(dst[0], dst[1], limit=BUF), self.connect_timeout)
        except (OSError, asyncio.TimeoutError) as e:
            self.counts["connect_fail"] += 1
            self.log("splice: %s:%d -> %s:%d connect failed: %r" % (peer[0], peer[1], dst[0], dst[1], e))
            cw.close(); return                                  # the client sees a reset/close, as with a refusal
        self._nodelay(cw); self._nodelay(uw)
        self.active += 1; self.counts["connected"] += 1
        try:
            up, down = await asyncio.gather(self._pipe(cr, uw, "up"), self._pipe(ur, cw, "down"))
        finally:
            self.active -= 1
            for w in (cw, uw):
                try: w.close()
                except Exception: pass                          # noqa: BLE001
        self.log("splice: %s:%d -> %s:%d up %d B down %d B %.1f s" % (peer[0], peer[1], dst[0], dst[1], up, down,
                                                                     time.monotonic() - t0))

    def stats(self):
        return {"listen": "%s:%d" % tuple(self.listen), "active": self.active, **dict(self.counts)}


async def amain(a):
    host, port = a.listen.rsplit(":", 1)
    sp = await Splice((host, int(port)), connect_timeout=a.connect_timeout,
                      log=lambda m: print(m, flush=True)).start()
    print("splice listening on %s:%d" % tuple(sp.listen), flush=True)
    stop = asyncio.Event()
    for sig in (signal.SIGTERM, signal.SIGINT):
        asyncio.get_running_loop().add_signal_handler(sig, stop.set)
    prev = {}
    while not stop.is_set():
        try: await asyncio.wait_for(stop.wait(), a.stats_secs)
        except asyncio.TimeoutError: pass
        s = sp.stats(); d = {k: v - prev.get(k, 0) for k, v in s.items() if isinstance(v, int)}
        prev = s
        print("splice: active %d, new %d, down %d B up %d B, connect failures %d" % (
            s["active"], d.get("connected", 0), d.get("bytes_down", 0), d.get("bytes_up", 0), d.get("connect_fail", 0)),
            flush=True)
    sp.server.close()
    print(json.dumps(sp.stats()), flush=True)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--listen", default="192.168.80.1:8790")
    ap.add_argument("--connect-timeout", type=float, default=15.0)
    ap.add_argument("--stats-secs", type=float, default=10.0)
    asyncio.run(amain(ap.parse_args(argv)))


if __name__ == "__main__":
    main()
    sys.stdout.flush()
