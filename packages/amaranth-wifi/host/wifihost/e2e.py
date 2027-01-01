"""End-to-end test of the relay without a radio: real hostapd on a real mac80211_hwsim radio, a real wpa_supplicant
station on a second hwsim radio in its own network namespace, and between them relay.HwsimRelay on radio.SoftRadio
and a software air that hands the AP's transmissions to the station radio and the station's to the AP. Association,
static addresses and a ping across the air; open and WPA2-PSK; optional loss on the air.

Two netgroups, two medium owners: the AP radio is created by the relay's socket in this network namespace; the station
radio by a second socket opened inside the station's namespace (so this process is that radio's medium too). A
namespace per side makes the ping cross the air instead of the loopback.

Needs: mac80211_hwsim loaded with radios=0 (modprobe mac80211_hwsim radios=0 support_p2p_device=0), hostapd,
wpa_supplicant, iw, ip, ping, nsenter / unshare, and CAP_NET_ADMIN + CAP_NET_RAW + CAP_SYS_ADMIN in a user namespace
that owns this network namespace. A rootless container provides that (host/hwsim-e2e.sh).

    python -m wifihost.e2e --secs 40 --out e2e-open.json
    python -m wifihost.e2e --wpa --loss 0.2 --out e2e-wpa-lossy.json
"""
import argparse, json, os, random, re, select, subprocess, sys, tempfile, time

from . import hwsim as H
from . import mac as M
from . import relay as R
from .radio import SoftRadio

BSSID = "02:00:00:00:01:00"
STA = "02:00:00:00:02:00"
AP_IP, STA_IP = "192.168.80.1", "192.168.80.2"
SSID = "hwsim-e2e"
PSK = "hwsim-e2e-passphrase"
CLONE_NEWNET = 0x40000000
HOSTAPD = """interface=%(ifname)s
driver=nl80211
ctrl_interface=%(ctrl)s
ssid=%(ssid)s
hw_mode=g
channel=%(chan)d
ieee80211n=0
wmm_enabled=0
supported_rates=60 90 120 180 240 360 480 540
basic_rates=60 120 240
beacon_int=100
dtim_period=1
auth_algs=1
ignore_broadcast_ssid=0
ap_max_inactivity=300
"""
HOSTAPD_WPA = "wpa=2\nwpa_key_mgmt=WPA-PSK\nrsn_pairwise=CCMP\nwpa_passphrase=%s\n"


class StationAir:
    """The air between the SoftRadio (the AP) and the station's hwsim radio."""

    def __init__(self, sta_hw, sta_addr, bssid, freq, radio, loss=0.0, seed=1):
        self.loss = loss; self.rng = random.Random(seed)
        self.hw, self.sta, self.bssid, self.freq, self.radio = sta_hw, M.mac_bytes(sta_addr), M.mac_bytes(bssid), freq, radio
        self.counts = {"sta_tx": 0, "ap_tx": 0, "ap_to_sta": 0, "sta_status_ack": 0, "lost_on_air": 0}

    def on_sta_kernel(self, m):
        """A frame the station radio transmits: to the AP's receiver; its TX status (the AP's PHY ACKs its address)."""
        self.counts["sta_tx"] += 1
        h = M.parse(m.frame)
        group = h is not None and bool(h.addr1[0] & 1)
        to_ap = h is not None and h.addr1 == self.bssid
        idx = m.first_rate_idx()
        self.radio.deliver(m.frame, rate=H.RATE_IDX_MBPS.get(idx, 6) if idx is not None and idx >= 4 else 6)
        ok = to_ap or group or m.no_ack
        if ok: self.counts["sta_status_ack"] += 1
        self.hw.tx_info(m.transmitter, m.cookie, H.TX_STAT_ACK if ok else 0, -40,
                        rates=[(idx if idx is not None else 4, 1)])

    def on_ap_tx(self, p, rate):
        """SoftRadio's air: one attempt of the AP. -> True / False / None (acknowledged / not / nobody to)."""
        self.counts["ap_tx"] += 1
        h = M.parse(p)
        if h is None: return None
        idx = H.OFDM_IDX.get(rate, 0 if rate == "dsss1" else 1)
        if self.loss and self.rng.random() < self.loss:      # the frame never reaches the station: no ACK either
            self.counts["lost_on_air"] += 1
            return False if h.addr1 == self.sta else None
        if h.addr1 == self.sta or h.addr1[0] & 1:
            self.counts["ap_to_sta"] += 1
            self.hw.rx_frame(self.sta, p, idx, -45, self.freq)
        return True if h.addr1 == self.sta else None


def sh(cmd, **kw):
    return subprocess.run(cmd, capture_output=True, text=True, **kw)


def ns(pid, *cmd):
    return ["nsenter", "-t", str(pid), "-n"] + list(cmd)


def first_iface(pid):
    for line in sh(ns(pid, "iw", "dev")).stdout.splitlines():
        if line.strip().startswith("Interface "): return line.split()[1]
    return None


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--wpa", action="store_true", help="WPA2-PSK (CCMP in mac80211) instead of open")
    ap.add_argument("--secs", type=float, default=40, help="give up after this long")
    ap.add_argument("--pings", type=int, default=20)
    ap.add_argument("--out", default=None)
    ap.add_argument("--workdir", default=None)
    ap.add_argument("--chan", type=int, default=6)
    ap.add_argument("--loss", type=float, default=0.0, help="fraction of the AP's frames lost on the air (unicast "
                    "ones then get no ACK: the relay's resends and true no-ACK statuses are exercised)")
    a = ap.parse_args(argv)
    wd = a.workdir or tempfile.mkdtemp(prefix="hwsim-e2e-")
    os.makedirs(wd, exist_ok=True)
    log = open(os.path.join(wd, "harness.log"), "a")
    T0 = time.monotonic()
    def say(m):
        line = "%8.3f %s" % (time.monotonic() - T0, m); print(line, flush=True); log.write(line + "\n"); log.flush()
    procs = []
    rep = {"variant": "wpa2" if a.wpa else "open", "workdir": wd, "loss": a.loss}
    try:
        nsp = subprocess.Popen(["unshare", "-n", "sleep", "3600"]); procs.append(nsp)
        time.sleep(0.2)
        hw = H.Hwsim()
        hw.new_radio("e2e-ap", M.mac_bytes(BSSID)); hw.register()
        me = os.open("/proc/self/ns/net", os.O_RDONLY); other = os.open("/proc/%d/ns/net" % nsp.pid, os.O_RDONLY)
        os.setns(other, CLONE_NEWNET)
        try:
            sta_hw = H.Hwsim()
        finally:
            os.setns(me, CLONE_NEWNET)
        sta_hw.new_radio("e2e-sta", M.mac_bytes(STA)); sta_hw.register()
        ap_if = R.phy_netdev("e2e-ap"); R.rename_netdev(ap_if, "wlan-ap"); ap_if = "wlan-ap"
        sta_if = first_iface(nsp.pid)
        say("radios: AP %s (%s) here, station %s (%s) in netns of pid %d" % (ap_if, BSSID, sta_if, STA, nsp.pid))
        radio = SoftRadio()
        air = StationAir(sta_hw, STA, BSSID, M.chan_mhz(a.chan), radio, loss=a.loss); radio.air = air.on_ap_tx
        relay = R.HwsimRelay(hw, radio, BSSID, a.chan, pcap=M.Pcap(os.path.join(wd, "relay.pcap")), log=say)
        radio.on_frame = relay.on_frame; radio.on_result = relay.on_result; relay.phy = radio
        conf = HOSTAPD % {"ifname": ap_if, "ctrl": os.path.join(wd, "hostapd-ctrl"), "ssid": SSID, "chan": a.chan}
        if a.wpa: conf += HOSTAPD_WPA % PSK
        open(os.path.join(wd, "hostapd.conf"), "w").write(conf)
        net = ('  key_mgmt=WPA-PSK\n  proto=RSN\n  pairwise=CCMP\n  group=CCMP\n  psk="%s"\n' % PSK) if a.wpa else "  key_mgmt=NONE\n"
        open(os.path.join(wd, "wpas.conf"), "w").write('network={\n  ssid="%s"\n  scan_freq=%d\n%s}\n' % (SSID, M.chan_mhz(a.chan), net))
        hp = subprocess.Popen(["hostapd", "-t", os.path.join(wd, "hostapd.conf")],
                              stdout=open(os.path.join(wd, "hostapd.log"), "w"), stderr=subprocess.STDOUT); procs.append(hp)
        sh(["ip", "addr", "add", AP_IP + "/24", "dev", ap_if])
        sh(ns(nsp.pid, "ip", "addr", "add", STA_IP + "/24", "dev", sta_if))
        wp = subprocess.Popen(ns(nsp.pid, "wpa_supplicant", "-t", "-D", "nl80211", "-i", sta_if, "-c",
                                 os.path.join(wd, "wpas.conf")),
                              stdout=open(os.path.join(wd, "wpa_supplicant.log"), "w"), stderr=subprocess.STDOUT)
        procs.append(wp)
        t_start = time.monotonic(); t_assoc = None; ping = None; ping_out = None; last_chk = 0; last_line = t_start
        prev = {}
        while time.monotonic() - t_start < a.secs:
            select.select([hw, sta_hw], [], [], 0.001)
            relay.poll_kernel()
            for m in sta_hw.poll(): air.on_sta_kernel(m)
            radio.pump()
            relay.service(radio.snapshot)
            now = time.monotonic()
            if now - last_line >= 2:
                last_line = now; s, prev = relay.line(prev); say(s)
            if t_assoc is None and now - last_chk > 0.25:
                last_chk = now
                st = sh(ns(nsp.pid, "iw", "dev", sta_if, "link")).stdout
                ready = "Connected to" in st
                if ready and a.wpa:
                    wl = open(os.path.join(wd, "wpa_supplicant.log")).read()
                    ready = "EAPOL-4WAY-HS-COMPLETED" in wl or "CTRL-EVENT-CONNECTED" in wl
                if ready:
                    t_assoc = now - t_start; say("station connected after %.2f s:\n%s" % (t_assoc, st.strip()))
                    ping = subprocess.Popen(ns(nsp.pid, "ping", "-c", str(a.pings), "-i", "0.2", "-W", "2", AP_IP),
                                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            if ping is not None and ping.poll() is not None:
                ping_out = ping.stdout.read(); say("ping:\n" + ping_out.strip()); break
        rep["assoc_s"] = t_assoc
        if ping_out:
            m = re.search(r"(\d+) packets transmitted, (\d+) received", ping_out)
            rt = re.search(r"= ([\d.]+)/([\d.]+)/([\d.]+)/([\d.]+) ms", ping_out)
            rep["ping"] = {"sent": int(m.group(1)), "received": int(m.group(2))} if m else {"raw": ping_out}
            if rt: rep["ping"].update(min_ms=float(rt.group(1)), avg_ms=float(rt.group(2)), max_ms=float(rt.group(3)))
        rep["relay"] = relay.stats(); rep["air"] = dict(air.counts); rep["radio"] = dict(radio.counts)
        hl = open(os.path.join(wd, "hostapd.log")).read()
        rep["hostapd_events"] = [l for l in hl.splitlines() if "AP-STA-CONNECTED" in l or "AP-ENABLED" in l
                                 or "EAPOL-4WAY-HS-COMPLETED" in l or "did not acknowledge" in l][:20]
        rep["pass"] = bool(rep.get("ping") and rep["ping"].get("received", 0) >= max(1, int(0.9 * a.pings)))
    finally:
        for p in reversed(procs):
            try: p.terminate(); p.wait(timeout=3)
            except Exception: pass                                      # noqa: BLE001
    say("result: %s" % json.dumps({k: rep.get(k) for k in ("variant", "pass", "assoc_s", "ping")}))
    if a.out:
        with open(a.out, "w") as f: json.dump(rep, f, indent=1, default=str)
    return rep


if __name__ == "__main__":
    r = main()
    sys.stdout.flush(); sys.stderr.flush()
    os._exit(0 if r.get("pass") else 1)
