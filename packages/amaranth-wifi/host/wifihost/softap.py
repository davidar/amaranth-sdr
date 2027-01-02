"""An access point on the software radio, for trying the AP container (host/ap-run.sh --soft) without hardware.

Creates a mac80211_hwsim radio in this network namespace, names its interface, and runs relay.HwsimRelay on
radio.SoftRadio until SIGTERM. hostapd, the addresses, NAT and DHCP are somebody else's job (host/ap-container.sh).
Prints "relay running" once the radio exists.

With --station a wpa_supplicant client is set up as in e2e.py: a second hwsim radio in a network namespace of its own,
joined to the AP through a software air. The namespace's holder pid and the station's interface name are written to
--station-file ("PID IFNAME"), so a caller can run a DHCP client, a ping or a download in there
(nsenter -t PID -n ...). This is how the whole recipe is checked end to end: association, WPA2, a lease, NAT, the
name server and the TCP splice.

    python -m wifihost.softap --ifname wlan-ap --chan 6
    python -m wifihost.softap --ifname wlan-ap --chan 6 --station --ssid test --psk-file /psk --station-file /run/sta
    python -m wifihost.softap --chan 6 --netns /proc/PID/ns/net      (the radio in another namespace; not with --station)
"""
import argparse, os, select, signal, subprocess, sys, time

from . import hwsim as H
from . import mac as M
from . import relay as R
from .e2e import BSSID, STA, CLONE_NEWNET, StationAir, first_iface, ns
from .radio import SoftRadio


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--ifname", default="wlan-ap")
    ap.add_argument("--chan", type=int, default=6)
    ap.add_argument("--stats-secs", type=float, default=10.0)
    ap.add_argument("--pcap", default=None, help="write the frames both ways to this pcap")
    ap.add_argument("--station", action="store_true", help="a wpa_supplicant client in a network namespace of its own")
    ap.add_argument("--ssid", default="amaranth-ap")
    ap.add_argument("--psk-file", default=None, help="the station's WPA2 passphrase (absent: an open network)")
    ap.add_argument("--station-file", default="/run/softap-station")
    ap.add_argument("--workdir", default="/run")
    ap.add_argument("--netns", default=None, help="create the AP radio in this network namespace (a path such as "
                    "/proc/PID/ns/net) instead of the current one: the relay outside the AP container")
    a = ap.parse_args(argv)
    stop = []
    signal.signal(signal.SIGTERM, lambda *_: stop.append(1)); signal.signal(signal.SIGINT, lambda *_: stop.append(1))
    say = lambda m: print(m, flush=True)                                            # noqa: E731
    procs = []
    hw = H.hwsim_in_netns(a.netns) if a.netns else H.Hwsim()
    hw.new_radio("soft-ap", M.mac_bytes(BSSID)); hw.register()
    if not a.netns:                       # in another namespace the interface is that side's to name (ap-container.sh)
        dev = R.phy_netdev("soft-ap")
        if dev is None: raise SystemExit("no interface for the radio soft-ap (wiphy names are global: is another softap running?)")
        R.rename_netdev(dev, a.ifname)
    radio = SoftRadio()
    sta_hw = air = None
    try:
        if a.station:
            nsp = subprocess.Popen(["unshare", "-n", "sleep", "infinity"]); procs.append(nsp)
            time.sleep(0.2)
            me = os.open("/proc/self/ns/net", os.O_RDONLY); other = os.open("/proc/%d/ns/net" % nsp.pid, os.O_RDONLY)
            os.setns(other, CLONE_NEWNET)
            try:
                sta_hw = H.Hwsim()
            finally:
                os.setns(me, CLONE_NEWNET)
            sta_hw.new_radio("soft-sta", M.mac_bytes(STA)); sta_hw.register()
            sta_if = first_iface(nsp.pid)
            air = StationAir(sta_hw, STA, BSSID, M.chan_mhz(a.chan), radio)
            if a.psk_file:
                net = '  key_mgmt=WPA-PSK\n  proto=RSN\n  pairwise=CCMP\n  group=CCMP\n  psk="%s"\n' % open(a.psk_file).read().strip()
            else:
                net = "  key_mgmt=NONE\n"
            conf = os.path.join(a.workdir, "softap-wpas.conf")
            fd = os.open(conf, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
            os.write(fd, ('network={\n  ssid="%s"\n  scan_freq=%d\n%s}\n' % (a.ssid, M.chan_mhz(a.chan), net)).encode())
            os.close(fd)
            procs.append(subprocess.Popen(ns(nsp.pid, "wpa_supplicant", "-t", "-D", "nl80211", "-i", sta_if, "-c", conf),
                                          stdout=open(os.path.join(a.workdir, "softap-wpas.log"), "w"),
                                          stderr=subprocess.STDOUT))
            with open(a.station_file, "w") as f: f.write("%d %s\n" % (nsp.pid, sta_if))
            say("station %s (%s) in the network namespace of pid %d" % (sta_if, STA, nsp.pid))
        radio.air = air.on_ap_tx if air else (lambda p, rate: None)
        relay = R.HwsimRelay(hw, radio, BSSID, a.chan, pcap=M.Pcap(a.pcap) if a.pcap else None, log=say)
        radio.on_frame = relay.on_frame; radio.on_result = relay.on_result; relay.phy = radio
        say("relay running on channel %d (%d MHz), software radio, AP %s on %s" % (a.chan, M.chan_mhz(a.chan), BSSID, a.ifname))
        prev = {}; last = time.monotonic()
        while not stop:
            select.select([hw] + ([sta_hw] if sta_hw else []), [], [], 0.001)
            relay.poll_kernel()
            if sta_hw:
                for m in sta_hw.poll(): air.on_sta_kernel(m)
            radio.pump()
            relay.service(radio.snapshot)
            if time.monotonic() - last >= a.stats_secs:
                last = time.monotonic(); s, prev = relay.line(prev); say(s)
    finally:
        for p in reversed(procs):
            try: p.terminate(); p.wait(timeout=3)
            except Exception: pass                                      # noqa: BLE001
    say("relay stopped")


if __name__ == "__main__":
    main()
    sys.stdout.flush()
