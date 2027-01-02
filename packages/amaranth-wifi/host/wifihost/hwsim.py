"""mac80211_hwsim's generic netlink family "MAC80211_HWSIM" from userspace: standard library
only (socket AF_NETLINK / NETLINK_GENERIC, struct), so it runs in any Python (the relay, the end-to-end container).

  GenlSocket   family resolution (CTRL_CMD_GETFAMILY), send, receive with attribute parsing, ACK handling.
  Hwsim        NEW_RADIO / DEL_RADIO, REGISTER (become the medium owner of this netns' netgroup: every radio here
               then sends its frames to us), parse HWSIM_CMD_FRAME from the kernel, TX_INFO_FRAME (the TX status the
               kernel waits for, by cookie), and FRAME to the kernel (a received frame for one radio).

Kernel facts this relies on (drivers/net/wireless/virtual/mac80211_hwsim_main.c, as of v6.11 / master in December 2026):
  * every op needs CAP_NET_ADMIN in the netns' user namespace (GENL_UNS_ADMIN_PERM): root on the host, or a
    container / user namespace that owns its netns;
  * a radio is created in the requesting socket's netns and belongs to that netns' netgroup for life; frames of a
    netgroup go to the portid that REGISTERed there (one owner per netgroup; it is dropped when the socket closes;
    DESTROY_RADIO_ON_CLOSE radios go with it);
  * with PERM_ADDR given, addresses[1] (the ADDR_TRANSMITTER / ADDR_RECEIVER key) is the permanent address itself
    (auto-generated radios use address 0 with 0x40 set instead);
  * the pending TX queue has no timeout: every FRAME must get a TX_INFO_FRAME.
"""
import errno, os, socket, struct

NETLINK_GENERIC = 16
NLM_F_REQUEST, NLM_F_ACK, NLM_F_MULTI = 1, 4, 2
NLMSG_ERROR, NLMSG_DONE = 2, 3
GENL_ID_CTRL = 0x10
CTRL_CMD_GETFAMILY = 3
CTRL_ATTR_FAMILY_ID, CTRL_ATTR_FAMILY_NAME = 1, 2

# drivers/net/wireless/virtual/mac80211_hwsim.h (stock numbering, v6.11 = master)
CMD_REGISTER, CMD_FRAME, CMD_TX_INFO_FRAME, CMD_NEW_RADIO, CMD_DEL_RADIO, CMD_GET_RADIO = 1, 2, 3, 4, 5, 6
CMD_ADD_MAC_ADDR, CMD_DEL_MAC_ADDR = 7, 8
A_ADDR_RECEIVER, A_ADDR_TRANSMITTER, A_FRAME, A_FLAGS, A_RX_RATE, A_SIGNAL, A_TX_INFO, A_COOKIE = 1, 2, 3, 4, 5, 6, 7, 8
A_CHANNELS, A_RADIO_ID, A_REG_HINT_ALPHA2, A_REG_CUSTOM_REG, A_REG_STRICT_REG, A_SUPPORT_P2P_DEVICE = 9, 10, 11, 12, 13, 14
A_USE_CHANCTX, A_DESTROY_RADIO_ON_CLOSE, A_RADIO_NAME, A_NO_VIF, A_FREQ, A_PAD, A_TX_INFO_FLAGS, A_PERM_ADDR = \
    15, 16, 17, 18, 19, 20, 21, 22
TX_CTL_REQ_TX_STATUS, TX_CTL_NO_ACK, TX_STAT_ACK = 1, 2, 4
TX_RC_MCS, TX_RC_VHT_MCS = 1 << 3, 1 << 8          # enum hwsim_tx_rate_flags
MAX_RATES = 4

# hwsim_rates[] on 2.4 GHz: 0-3 = DSSS/CCK 1, 2, 5.5, 11; 4-11 = OFDM 6..54
RATE_IDX_MBPS = {0: 1, 1: 2, 2: 5.5, 3: 11, 4: 6, 5: 9, 6: 12, 7: 18, 8: 24, 9: 36, 10: 48, 11: 54}
OFDM_IDX = {6: 4, 9: 5, 12: 6, 18: 7, 24: 8, 36: 9, 48: 10, 54: 11}


def nla(t, data):
    data = bytes(data)
    n = 4 + len(data)
    return struct.pack("<HH", n, t) + data + b"\0" * ((-n) % 4)


def nla_u32(t, v): return nla(t, struct.pack("<I", v & 0xFFFFFFFF))
def nla_u64(t, v): return nla(t, struct.pack("<Q", v))
def nla_flag(t): return nla(t, b"")
def nla_str(t, s): return nla(t, s.encode() + b"\0")


def parse_attrs(b):
    out = {}; i = 0
    while i + 4 <= len(b):
        n, t = struct.unpack_from("<HH", b, i)
        if n < 4: break
        out[t & 0x3FFF] = bytes(b[i + 4:i + n])
        i += (n + 3) & ~3
    return out


class NetlinkError(OSError):
    pass


class GenlSocket:
    def __init__(self, family=None):
        self.sock = socket.socket(socket.AF_NETLINK, socket.SOCK_RAW, NETLINK_GENERIC)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1 << 20)
        self.sock.bind((0, 0))
        self.portid = self.sock.getsockname()[0]
        self.seq = 1; self.backlog = []
        self.family = self.resolve(family) if family else None

    def fileno(self):
        return self.sock.fileno()

    def close(self):
        self.sock.close()

    def send(self, cmd, attrs=b"", family=None, flags=NLM_F_REQUEST, version=1):
        fam = self.family if family is None else family
        self.seq += 1
        payload = struct.pack("<BBH", cmd, version, 0) + attrs
        hdr = struct.pack("<IHHII", 16 + len(payload), fam, flags, self.seq, 0)
        self.sock.send(hdr + payload)
        return self.seq

    def recv_raw(self, block=True):
        """[(type, flags, seq, payload bytes)] of one datagram."""
        try:
            d = self.sock.recv(1 << 17, 0 if block else socket.MSG_DONTWAIT)
        except BlockingIOError:
            return []
        out = []; i = 0
        while i + 16 <= len(d):
            n, typ, flg, seq, pid = struct.unpack_from("<IHHII", d, i)
            if n < 16: break
            out.append((typ, flg, seq, d[i + 16:i + n])); i += (n + 3) & ~3
        return out

    def request(self, cmd, attrs=b"", family=None):
        """Send with NLM_F_ACK and wait for the ACK / error of that sequence number; returns the replies (genl
        payloads: (cmd, attrs dict)) that came first. Other messages meanwhile go to self.backlog."""
        seq = self.send(cmd, attrs, family, NLM_F_REQUEST | NLM_F_ACK)
        replies = []
        while True:
            for typ, flg, s, p in self.recv_raw():
                if typ == NLMSG_ERROR:
                    err = struct.unpack_from("<i", p)[0]
                    if s != seq: continue
                    if err < 0: raise NetlinkError(-err, "netlink cmd %d: %s" % (cmd, os.strerror(-err)))
                    self.last_ack = err                  # NEW_RADIO answers the radio's index here (>= 0)
                    return replies
                if s == seq and typ != NLMSG_DONE:
                    replies.append((p[0], parse_attrs(p[4:])))
                elif typ >= 0x10:
                    self.backlog.append((typ, p))

    def resolve(self, name):
        r = self.request(CTRL_CMD_GETFAMILY, nla_str(CTRL_ATTR_FAMILY_NAME, name), family=GENL_ID_CTRL)
        for _, a in r:
            if CTRL_ATTR_FAMILY_ID in a: return struct.unpack("<H", a[CTRL_ATTR_FAMILY_ID][:2])[0]
        raise NetlinkError(errno.ENOENT, "genl family %s" % name)


class FrameMsg:
    """A HWSIM_CMD_FRAME from the kernel: a frame one of our radios wants transmitted."""
    __slots__ = ("transmitter", "frame", "flags", "freq", "rates", "cookie", "rate_flags")

    def __init__(self, a):
        self.transmitter = a.get(A_ADDR_TRANSMITTER)
        self.frame = a.get(A_FRAME, b"")
        self.flags = struct.unpack("<I", a[A_FLAGS][:4])[0] if A_FLAGS in a else 0
        self.freq = struct.unpack("<I", a[A_FREQ][:4])[0] if A_FREQ in a else None
        self.cookie = struct.unpack("<Q", a[A_COOKIE][:8])[0] if A_COOKIE in a else None
        r = a.get(A_TX_INFO, b"")
        self.rates = [struct.unpack_from("<bB", r, 2 * i) for i in range(len(r) // 2)]
        self.rate_flags = a.get(A_TX_INFO_FLAGS, b"")

    @property
    def no_ack(self):
        return bool(self.flags & TX_CTL_NO_ACK)

    def first_rate_idx(self):
        for idx, cnt in self.rates:
            if idx >= 0 and cnt > 0: return idx
        return None

    def tries(self):
        return sum(c for i, c in self.rates if i >= 0)

    def mcs_idx(self):
        """Rate indices of the chain that are HT/VHT MCS indices, not legacy ones (HWSIM_ATTR_TX_INFO_FLAGS: packed
        {s8 idx; u16 flags} per entry; enum hwsim_tx_rate_flags mirrors IEEE80211_TX_RC_*: bit 0 USE_RTS_CTS, 1
        USE_CTS_PROTECT, 2 SHORT_PREAMBLE, 3 MCS, ... 8 VHT_MCS). Empty when the kernel sent no flags."""
        f = self.rate_flags or b""
        out = set()
        for k in range(len(f) // 3):
            idx, fl = struct.unpack_from("<bH", f, 3 * k)
            if idx >= 0 and fl & (TX_RC_MCS | TX_RC_VHT_MCS): out.add(idx)
        return out


class Hwsim:
    def __init__(self, sock=None):
        self.g = sock or GenlSocket("MAC80211_HWSIM")

    def fileno(self):
        return self.g.fileno()

    def new_radio(self, name=None, perm_addr=None, channels=1, destroy_on_close=True, no_vif=False):
        a = nla_u32(A_CHANNELS, channels)
        if destroy_on_close: a += nla_flag(A_DESTROY_RADIO_ON_CLOSE)
        if name: a += nla_str(A_RADIO_NAME, name)
        if perm_addr is not None: a += nla(A_PERM_ADDR, perm_addr)
        if no_vif: a += nla_flag(A_NO_VIF)
        self.g.request(CMD_NEW_RADIO, a)
        return self.g.last_ack                          # the radio index

    def del_radio(self, name):
        self.g.request(CMD_DEL_RADIO, nla_str(A_RADIO_NAME, name))

    def register(self):
        self.g.request(CMD_REGISTER)

    def poll(self, block=False):
        """[FrameMsg] of the kernel messages waiting (ADD/DEL_MAC_ADDR and others are dropped)."""
        out = []
        msgs = self.g.backlog; self.g.backlog = []
        for typ, p in msgs:
            if p and p[0] == CMD_FRAME: out.append(FrameMsg(parse_attrs(p[4:])))
        while True:
            got = self.g.recv_raw(block=block and not out)
            if not got: break
            for typ, flg, seq, p in got:
                if typ == self.g.family and p and p[0] == CMD_FRAME:
                    out.append(FrameMsg(parse_attrs(p[4:])))
            block = False
        return out

    def tx_info(self, transmitter, cookie, flags, signal=-50, rates=((4, 1),)):
        """TX status of the frame with `cookie` (HWSIM_CMD_TX_INFO_FRAME); rates = [(idx, count)] attempts used."""
        r = b"".join(struct.pack("<bB", i, c) for i, c in list(rates)[:MAX_RATES])
        r += struct.pack("<bB", -1, 0) * (MAX_RATES - min(len(rates), MAX_RATES))
        a = (nla(A_ADDR_TRANSMITTER, transmitter) + nla_u32(A_FLAGS, flags) + nla_u32(A_SIGNAL, signal)
             + nla(A_TX_INFO, r) + nla_u64(A_COOKIE, cookie))
        self.g.send(CMD_TX_INFO_FRAME, a)

    def rx_frame(self, receiver, frame, rate_idx=4, signal=-50, freq=None):
        """A received frame (no FCS) for the radio whose addresses[1] is `receiver`."""
        a = nla(A_ADDR_RECEIVER, receiver) + nla(A_FRAME, frame) + nla_u32(A_RX_RATE, rate_idx) + nla_u32(A_SIGNAL, signal)
        if freq: a += nla_u32(A_FREQ, freq)
        self.g.send(CMD_FRAME, a)


# ---------------------------------------------------------------------- a fake for tests (no kernel)
def hwsim_in_netns(path):
    """An Hwsim whose netlink socket belongs to the network namespace at `path` (/proc/PID/ns/net), so the radio it
    creates and the frames it relays are that namespace's: the relay outside an access-point container. A socket
    keeps the namespace it was opened in and setns() moves one thread only, so a short-lived thread joins the
    namespace and opens the socket; nothing has to come back. The caller must be inside the user namespace that
    owns `path` (`podman unshare ...` for a rootless container)."""
    import os, threading
    out = {}
    def run():
        try:
            fd = os.open(path, os.O_RDONLY)
            try: os.setns(fd, os.CLONE_NEWNET)
            finally: os.close(fd)
            out["hw"] = Hwsim()
        except OSError as e:
            out["err"] = e
    t = threading.Thread(target=run, name="hwsim-netns"); t.start(); t.join()
    if "err" in out:
        raise OSError(out["err"].errno, "network namespace %s: %s (inside the user namespace that owns it?)" % (path, out["err"].strerror))
    return out["hw"]


class FakeHwsim:
    """Hwsim's interface without a kernel: frames from the "kernel" are queued by kernel_tx(), TX statuses and
    injected frames are recorded (.statuses, .injected). A pipe makes fileno() selectable."""

    def __init__(self):
        self.r, self.w = os.pipe(); os.set_blocking(self.r, False)
        self.queue = []; self.statuses = []; self.injected = []; self.radios = []; self.registered = False
        self._cookie = 0

    def fileno(self):
        return self.r

    def new_radio(self, name=None, perm_addr=None, **kw):
        self.radios.append((name, perm_addr))

    def register(self):
        self.registered = True

    def kernel_tx(self, transmitter, frame, flags=TX_CTL_REQ_TX_STATUS, freq=2447, rates=((4, 3), (-1, 0))):
        self._cookie += 1
        a = {A_ADDR_TRANSMITTER: transmitter, A_FRAME: frame, A_FLAGS: struct.pack("<I", flags),
             A_FREQ: struct.pack("<I", freq), A_COOKIE: struct.pack("<Q", self._cookie),
             A_TX_INFO: b"".join(struct.pack("<bB", i, c) for i, c in rates)}
        self.queue.append(FrameMsg(a)); os.write(self.w, b"x")
        return self._cookie

    def poll(self, block=False):
        try:
            os.read(self.r, 4096)
        except BlockingIOError:
            pass
        q, self.queue = self.queue, []
        return q

    def tx_info(self, transmitter, cookie, flags, signal=-50, rates=((4, 1),)):
        self.statuses.append({"transmitter": transmitter, "cookie": cookie, "flags": flags, "signal": signal,
                              "rates": list(rates)})

    def rx_frame(self, receiver, frame, rate_idx=4, signal=-50, freq=None):
        self.injected.append({"receiver": receiver, "frame": frame, "rate_idx": rate_idx, "signal": signal, "freq": freq})
