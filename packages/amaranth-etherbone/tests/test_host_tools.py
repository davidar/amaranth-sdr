# SPDX-License-Identifier: MIT
"""host/ebrelay.py and host/ebgdb.py without the tools they serve: the relay between made-up TCP clients that behave as
LiteX's and wishbone-tool's do and the codec's reference slave on UDP; the GDB client against a made-up server; the
restart of a wishbone-tool that hangs at start, with a stand-in that hangs once."""
import os, socket, sys, threading, time

import pytest

from amaranth_etherbone import codec as EB

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "host"))
import ebgdb  # noqa: E402
from ebrelay import TcpRelay  # noqa: E402


class UdpSlave:
    """codec.Slave over a dict, on UDP 127.0.0.1; `deaf` makes it drop everything."""
    def __init__(self):
        self.mem = {}; self.deaf = False; self.seen = 0
        self.slave = EB.Slave(lambda a: (self.mem.get(a, 0), a >= 0x8000_0000), lambda a, v, be: self.mem.__setitem__(a, v))
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); self.s.bind(("127.0.0.1", 0)); self.s.settimeout(0.1)
        self.addr = self.s.getsockname(); self.stop = False
        self.t = threading.Thread(target=self.run, daemon=True); self.t.start()

    def run(self):
        while not self.stop:
            try: buf, src = self.s.recvfrom(4096)
            except socket.timeout: continue
            self.seen += 1
            rep = None if self.deaf else self.slave.handle(buf)
            if rep is not None: self.s.sendto(rep, src)

    def close(self):
        self.stop = True; self.t.join(1.0); self.s.close()


@pytest.fixture
def slave():
    s = UdpSlave()
    yield s
    s.close()


@pytest.fixture
def relay(slave):
    made = []

    def make(**kw):
        kw.setdefault("log", lambda m: None)
        r = TcpRelay(slave.addr, port=0, **kw).start(); made.append(r); return r
    yield make
    for r in made: r.close()


def recv_exact(c, n):
    b = b""
    while len(b) < n:
        x = c.recv(n - len(b)); assert x; b += x
    return b


def test_a_client_that_speaks_first_gets_no_banner(slave, relay):
    """wishbone-tool --ethernet-tcp: sends at once and would take a banner for its first reply."""
    rel = relay()
    c = socket.create_connection(("127.0.0.1", rel.port)); c.settimeout(3)
    c.sendall(EB.wbtool_write(0x1100, 0xCAFE0001))
    c.sendall(EB.wbtool_read(0x1100))
    rep = EB.decode(recv_exact(c, 20))
    assert rep.records[0].writes == [0xCAFE0001] and slave.mem[0x1100] == 0xCAFE0001
    c.close()
    assert rel.st["no_banner"] == 1 and rel.st["banner"] == 0 and rel.st["packets"] == 2 and rel.st["lost"] == 0


def test_a_client_that_waits_gets_litex_servers_banner(slave, relay):
    """LiteX's RemoteClient reads the banner before its first packet."""
    rel = relay(); slave.mem[0x2000] = 0x12345678; slave.mem[0x2004] = 0x9ABCDEF0
    c = socket.create_connection(("127.0.0.1", rel.port)); c.settimeout(3)
    banner = b"CommUDP:127.0.0.1:%d" % rel.port
    assert recv_exact(c, len(banner)) == banner
    req = EB.litex_read([0x2000, 0x2004])
    c.sendall(req)
    rep = EB.decode(recv_exact(c, len(req)))            # a reply to n reads is as long as the request
    assert rep.records[0].writes == [0x12345678, 0x9ABCDEF0]
    c.close()
    assert rel.st["banner"] == 1


def test_banner_forced_on_reaches_a_client_that_spoke_first(slave, relay):
    """Why "auto" is the default: with the banner forced, a client that does not expect it reads it as data."""
    rel = relay(banner=True)
    c = socket.create_connection(("127.0.0.1", rel.port)); c.settimeout(3)
    c.sendall(EB.wbtool_read(0x1100))
    assert recv_exact(c, 8) == b"CommUDP:"
    c.close()


def test_a_lost_read_is_sent_again_a_lost_write_is_not(slave, relay):
    rel = relay(timeout=0.1, retries=2); slave.deaf = True
    c = socket.create_connection(("127.0.0.1", rel.port)); c.settimeout(3)
    c.sendall(EB.wbtool_read(0x1100))
    dl = time.monotonic() + 3
    while rel.st["lost"] < 1 and time.monotonic() < dl: time.sleep(0.01)
    assert rel.st["lost"] == 1 and rel.st["tx"] == 3                       # the read: once and two more times
    c.sendall(EB.encode([EB.Record(writes=[1], base_write=0x1100, reads=[0x1100], base_ret=0)]))
    while rel.st["lost"] < 2 and time.monotonic() < dl: time.sleep(0.01)
    assert rel.st["lost"] == 2 and rel.st["tx"] == 4                       # writes and reads in one packet: once
    c.close()


# ---------------------------------------------------------------------------------------------------- GDB client
def rsp(body):
    return b"$" + body + b"#%02x" % (sum(body) & 0xFF)


def test_gdb_client_packets_acks_and_interrupt():
    srv = socket.socket(); srv.bind(("127.0.0.1", 0)); srv.listen(1); port = srv.getsockname()[1]
    got = []

    def serve():
        c, _ = srv.accept()
        got.append(c.recv(64)); c.sendall(b"+" + rsp(b"S05"))              # '?': an ack, then the answer
        assert c.recv(1) == b"+"
        got.append(c.recv(1)); c.sendall(rsp(b"T02"))                       # ^C
        assert c.recv(1) == b"+"
        got.append(c.recv(64)); c.sendall(b"+$bad#00")                      # a wrong checksum
        c.close()
    t = threading.Thread(target=serve, daemon=True); t.start()
    g = ebgdb.GdbClient(port, timeout=3)
    assert g.cmd("?") == "S05" and g.interrupt() == "T02"
    with pytest.raises(ebgdb.GdbError, match="checksum"): g.cmd("g")
    g.close(); t.join(2); srv.close()
    assert got == [b"$?#3f", b"\x03", b"$g#67"]


def test_gdb_client_gives_up_when_the_server_has_exited():
    class Gone:
        returncode = 3
        def poll(self): return 3
    s = socket.socket(); s.bind(("127.0.0.1", 0)); port = s.getsockname()[1]; s.close()      # nobody listens here
    t0 = time.monotonic()
    with pytest.raises(ebgdb.GdbError, match="exited .code 3."): ebgdb.GdbClient(port, connect_s=10, server=Gone())
    assert time.monotonic() - t0 < 5


# ---------------------------------------------------------------------------------------------------- the hang
def stub(tmp_path, body):
    p = tmp_path / "wbtool-stub"
    p.write_text("#!%s\nimport os, socket, sys, time\na = sys.argv\n%s\n" % (sys.executable, body)); p.chmod(0o755)
    return str(p)


def test_a_wishbone_tool_that_hangs_at_start_is_started_again(slave, relay, tmp_path, monkeypatch):
    """The stand-in connects and sends nothing on its first start (the hang); on its second it sends one read."""
    monkeypatch.setattr(ebgdb, "WBTOOL_HANG_S", 0.4)
    rel = relay(banner=False)
    ran = str(tmp_path / "ran")
    s = stub(tmp_path, """
s = socket.create_connection(("127.0.0.1", int(a[1])))
if not os.path.exists(%r):
    open(%r, "w").close(); time.sleep(60)
s.sendall(bytes.fromhex(a[2])); s.recv(20); print("done")""" % (ran, ran))
    p, hung = ebgdb.start_wbtool([s, str(rel.port), EB.wbtool_read(0x1100).hex()], rel)
    assert hung == 1 and p.communicate(timeout=5)[0].strip() == "done" and p.returncode == 0


def test_gdb_check_without_the_tool_and_with_one_that_exits(slave, tmp_path, monkeypatch):
    monkeypatch.delenv("WISHBONE_TOOL", raising=False); monkeypatch.setenv("PATH", str(tmp_path))
    assert ebgdb.gdb_check(slave.addr)["ok"] is None
    t0 = time.monotonic()
    r = ebgdb.gdb_check(slave.addr, wbtool=stub(tmp_path, "print('no such option'); sys.exit(3)"))
    assert r["ok"] is False and "exited (code 3)" in r["text"] and "no such option" in r["text"], r
    assert time.monotonic() - t0 < 8                      # not the 10 s wait for a port nobody will open
