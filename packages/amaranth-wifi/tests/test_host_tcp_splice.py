"""tcp_splice.Splice without nft: the original destination is injected (dst_of), so the copy loop, half-close,
byte counts and connect failures are tested on loopback."""
import asyncio, os

from wifihost import tcp_splice as S


def run(coro):
    return asyncio.run(coro)


def test_splice_copies_both_ways_with_half_close():
    async def go():
        payload = os.urandom(3 << 20)
        async def server(r, w):
            req = await r.read()                      # until the client's half-close
            w.write(payload + req[:10]); await w.drain(); w.close()
        srv = await asyncio.start_server(server, "127.0.0.1", 0)
        dst = srv.sockets[0].getsockname()[:2]
        logs = []
        sp = await S.Splice(("127.0.0.1", 0), log=logs.append, dst_of=lambda s: dst).start()
        r, w = await asyncio.open_connection(*sp.listen)
        w.write(b"GET /3MB\r\n"); w.write_eof()
        got = await r.read()
        w.close()
        await asyncio.sleep(0.05)
        sp.server.close(); srv.close()
        return payload, got, sp.stats(), logs
    payload, got, st, logs = run(go())
    assert got == payload + b"GET /3MB\r\n"
    assert st["connected"] == 1 and st["bytes_down"] == len(got) and st["bytes_up"] == 10 and st["active"] == 0
    assert any("down %d B" % len(got) in m for m in logs)


def test_splice_connect_failure_closes_client():
    async def go():
        sp = await S.Splice(("127.0.0.1", 0), log=lambda m: None, dst_of=lambda s: ("127.0.0.1", 1),
                            connect_timeout=2).start()
        r, w = await asyncio.open_connection(*sp.listen)
        got = await r.read()
        sp.server.close()
        return got, sp.stats()
    got, st = run(go())
    assert got == b"" and st["connect_fail"] == 1


def test_splice_refuses_loop_to_itself():
    async def go():
        holder = {}
        sp = S.Splice(("127.0.0.1", 0), log=lambda m: None, dst_of=lambda s: holder["self"])
        await sp.start(); holder["self"] = sp.listen
        r, w = await asyncio.open_connection(*sp.listen)
        got = await r.read()
        sp.server.close()
        return got, sp.stats()
    got, st = run(go())
    assert got == b"" and st["loop"] == 1
