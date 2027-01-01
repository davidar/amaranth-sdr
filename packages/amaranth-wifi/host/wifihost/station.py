"""Wi-Fi station role: the wpa_supplicant configuration for a radio behind the relay (relay.py, role sta), from one
small credentials file, so a run on hardware and a rehearsal on the software radio use the same configuration.

Credentials file (default ~/.config/amaranth-wifi/sta.conf, mode 0600; mounted read-only in a container), `key=value` lines, `#` comments:

    ssid=test-network
    psk=the-passphrase            (omit for an open network)
    bssid=02:00:00:00:00:01       (optional: only this AP)

What the configuration pins, and why :
  * freq_list / scan_freq = the one channel the gateware is tuned to: the kernel's software scan only visits that
    frequency (frames the kernel puts on any other channel are answered "not acked" by the relay at once);
  * disable_ht / disable_vht: the board transmits and decodes legacy OFDM only (HT data is received as an L-SIG
    header); a station that advertises HT gets HT-MCS frames from an 11n AP such as an ESP32 soft-AP, which the board
    cannot decode or ACK. wpa_supplicant 2.11 has no disable_he; mac80211 drops HE with HT;
  * ieee80211w=0 (no PMF), no bgscan (no off-channel background scans).

    python -m wifihost.station wpas-conf --conf /sta.conf --chan 8 --out /run/wpas.conf
    python -m wifihost.station check --conf sta.conf     (prints the SSID and security, not the key)
"""
import argparse, os, re, sys

DEFAULT_CONF = os.path.expanduser("~/.config/amaranth-wifi/sta.conf")


def chan_mhz(ch):
    return 2484 if ch == 14 else 2407 + 5 * ch


def read_conf(path):
    """{'ssid', 'psk' (or None), 'bssid' (or None)} from a credentials file; ValueError on anything malformed."""
    d = {}
    for n, line in enumerate(open(path), 1):
        line = line.rstrip("\n")
        if not line.strip() or line.lstrip().startswith("#"): continue
        if "=" not in line: raise ValueError("%s:%d: expected key=value" % (path, n))
        k, v = line.split("=", 1)
        d[k.strip()] = v
    if not d.get("ssid"): raise ValueError("%s: no ssid=" % path)
    out = {"ssid": d["ssid"], "psk": d.get("psk") or None, "bssid": (d.get("bssid") or "").strip().lower() or None}
    if len(out["ssid"].encode()) > 32 or re.search(r'["\n\\]', out["ssid"]):
        raise ValueError("ssid must be 1-32 octets without quotes or backslashes")
    if out["psk"] is not None:
        if not 8 <= len(out["psk"]) <= 63 or re.search(r'["\n\\]', out["psk"]) or not out["psk"].isprintable():
            raise ValueError("psk must be 8-63 printable characters without quotes or backslashes")
    if out["bssid"] and not re.fullmatch(r"([0-9a-f]{2}:){5}[0-9a-f]{2}", out["bssid"]):
        raise ValueError("bssid must be aa:bb:cc:dd:ee:ff")
    return out


def wpas_conf(ssid, psk=None, chan=8, bssid=None, ctrl="/run/wpa"):
    f = chan_mhz(chan)
    sec = ("  key_mgmt=WPA-PSK\n  proto=RSN\n  pairwise=CCMP\n  group=CCMP\n  psk=\"%s\"\n" % psk) if psk else \
        "  key_mgmt=NONE\n"
    return ("ctrl_interface=%s\nap_scan=1\nfreq_list=%d\n"
            "network={\n  ssid=\"%s\"\n%s  scan_ssid=1\n  scan_freq=%d\n  freq_list=%d\n%s"
            "  ieee80211w=0\n  disable_ht=1\n  disable_vht=1\n  bgscan=\"\"\n}\n"
            % (ctrl, f, ssid, ("  bssid=%s\n" % bssid) if bssid else "", f, f, sec))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    w = sub.add_parser("wpas-conf"); w.add_argument("--conf", default=DEFAULT_CONF); w.add_argument("--chan", type=int, default=8)
    w.add_argument("--out", required=True); w.add_argument("--ctrl", default="/run/wpa")
    c = sub.add_parser("check"); c.add_argument("--conf", default=DEFAULT_CONF)
    a = ap.parse_args(argv)
    try:
        d = read_conf(a.conf)
    except (OSError, ValueError) as e:
        print("wifi-sta credentials: %s" % e, file=sys.stderr); return 2
    if a.cmd == "check":
        print("SSID %s, %s%s" % (d["ssid"], "WPA2-PSK" if d["psk"] else "open", (", BSSID " + d["bssid"]) if d["bssid"] else ""))
        return 0
    old = os.umask(0o077)
    try:
        with open(a.out, "w") as f: f.write(wpas_conf(d["ssid"], d["psk"], a.chan, d["bssid"], a.ctrl))
    finally:
        os.umask(old)
    print("SSID %s (%s) on channel %d (%d MHz), HT off" % (d["ssid"], "WPA2-PSK" if d["psk"] else "open", a.chan,
                                                        chan_mhz(a.chan)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
