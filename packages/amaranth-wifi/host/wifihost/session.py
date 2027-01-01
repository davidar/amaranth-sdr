"""Session analysis for an access point behind the relay: reads the hwsim relay's pcap (DLT 105, both
directions: every frame the kernel handed to the relay, and every FCS-good frame the relay injected into the kernel)
and optionally the relay log's 10 s lines, and answers "why were frames not acknowledged" with what the pcap can show:

  join        authentication / association / disassociation / deauthentication and DHCP message times per station
  power save  the station's PM bit over time (doze periods), and how many downlink frames the relay would have put
              on air while the station had signalled doze, at hand time and at the relay's queue latencies
  re-hands    downlink frames the kernel handed MORE THAN ONCE with the same 802.11 sequence number: mac80211 does
              this for a frame reported not-acked while it believes the station dozes (status.c: "assume that this
              TX packet failed because of that", ieee80211_handle_filtered_frame), so a re-hand marks a frame that
              went to a sleeping station
  TCP         downlink TCP segments: new / duplicate at the TCP level (same flow + sequence, new 802.11 sequence:
              the TCP sender resent it) / re-handed (same 802.11 sequence); goodput (unique bytes); how many TCP
              duplicates follow a duplicate ACK of the station within 2 ms (a go-back-N sender answering each
              duplicate ACK with its whole window)
  uplink      the station's Retry-bit frames whose original (same type + sequence, < 100 ms earlier) the relay had
              already received FCS-good: the gateware heard the frame, so the station did not get (or we did not
              send) the SIFS ACK; split by whether we had handed downlink traffic in the 50 ms before (busy) or not
  bins        all of the above per --bin seconds, merged with the relay's "kernel N status ack A noack B retries R"
              lines (auto-aligned on the kernel-frame counts)

    python -m wifihost.session RELAY.pcap [--relay-log relay-*.log] [--sta 02:00:..] [--json out.json]

No tshark needed (the 802.11 / LLC / IPv4 / TCP / UDP headers are parsed here); the pcap holds neighbours' frames:
do not publish one. Tests: tests/test_host_session.py (synthetic session).
"""
import argparse, bisect, collections, json, os, re, struct, sys, zlib

from . import mac as M

AP_DEFAULT = "02:00:00:00:00:01"
PS_DELAYS_MS = (0, 5, 26, 60, 120)
SNAP_IPV4 = b"\xaa\xaa\x03\x00\x00\x00\x08\x00"
RELAY_LINE = re.compile(r"kernel (\d+) status ack (\d+) noack (\d+) retries (\d+) \| to kernel (\d+)")
DHCP_TYPES = {1: "discover", 2: "offer", 3: "request", 4: "decline", 5: "ack", 6: "nak", 7: "release", 8: "inform"}


class Rec:
    __slots__ = ("t", "frame", "h", "tx", "tcp", "dhcp")

    def __init__(self, t, frame, h, tx):
        self.t, self.frame, self.h, self.tx = t, frame, h, tx
        self.tcp = None; self.dhcp = None


def ip_payload(frame, h):
    """(src ip, dst ip, proto, l4 bytes) of an unprotected data frame carrying LLC/SNAP IPv4, or None."""
    if h.ftype != M.TYPE_DATA or h.protected or h.sub & 4: return None     # null / qos-null carry nothing
    off = h.hdr_len + (2 if h.sub & 8 else 0) + (6 if h.to_ds and h.from_ds else 0)
    if frame[off:off + 8] != SNAP_IPV4: return None
    ip = frame[off + 8:]
    if len(ip) < 20 or ip[0] >> 4 != 4: return None
    ihl = (ip[0] & 15) * 4; tot = struct.unpack_from(">H", ip, 2)[0]
    return ip[12:16], ip[16:20], ip[9], ip[ihl:tot]


def tcp_info(l4):
    """(sport, dport, seq, ack, payload length, flags) of a TCP segment."""
    if len(l4) < 20: return None
    sp, dp, seq, ack = struct.unpack_from(">HHII", l4)
    doff = (l4[12] >> 4) * 4
    return sp, dp, seq, ack, max(0, len(l4) - doff), l4[13]


def dhcp_type(l4):
    """DHCP message type of a UDP 67/68 datagram, or None."""
    if len(l4) < 8: return None
    sp, dp = struct.unpack_from(">HH", l4)
    if {sp, dp} != {67, 68}: return None
    b = l4[8:]
    if len(b) < 240 or b[236:240] != b"\x63\x82\x53\x63": return None
    i = 240
    while i + 1 < len(b) and b[i] != 255:
        if b[i] == 0: i += 1; continue
        if b[i] == 53 and i + 2 < len(b): return DHCP_TYPES.get(b[i + 2], b[i + 2])
        i += 2 + b[i + 1]
    return None


def load(records, ap):
    """[Rec] from [(t, frame)] (mac.read_pcap); tx = the frame came from the kernel (addr2 == ap)."""
    ap = M.mac_bytes(ap)
    out = []
    for t, f in records:
        h = M.parse(f)
        if h is None: continue
        r = Rec(t, f, h, h.addr2 == ap)
        p = ip_payload(f, h)
        if p is not None:
            src, dst, proto, l4 = p
            if proto == 6:
                ti = tcp_info(l4)
                if ti: r.tcp = (src, dst) + ti
            elif proto == 17:
                r.dhcp = dhcp_type(l4)
        out.append(r)
    return out


def parse_relay_lines(text):
    """[(kernel, ack, noack, retries, to_kernel)] from the relay log's 10 s lines."""
    return [tuple(int(x) for x in m.groups()) for m in RELAY_LINE.finditer(text)]


def _pct(v, f):
    return v[min(len(v) - 1, int(f * (len(v) - 1)))] if v else None


def align(kernel_per_bin_fn, relay, offsets):
    """(offset s, mean squared error): the shift whose pcap kernel-frame counts per bin best match the relay lines'
    'kernel N' (least squares; the relay's 10 s periods start at "relay running", a little before the first frame)."""
    best = None
    for off in sorted(offsets, key=abs):                 # ties go to the smallest shift
        k = kernel_per_bin_fn(off)
        n = min(len(k), len(relay))
        if n == 0: continue
        err = sum((k[i] - relay[i][0]) ** 2 for i in range(n)) / n
        if best is None or err < best[1]: best = (off, err)
    return best


def analyse(recs, ap=AP_DEFAULT, sta=None, bin_s=10.0, relay=None, t0=None):
    apb = M.mac_bytes(ap)
    if not recs: return {"frames": 0}
    # the station: the non-AP address with the most unicast frames to/from us
    if sta is None:
        c = collections.Counter()
        for r in recs:
            if r.tx and not (r.h.addr1[0] & 1): c[r.h.addr1] += 1
            elif not r.tx and r.h.addr1 == apb and r.h.addr2: c[r.h.addr2] += 1
        sta = c.most_common(1)[0][0] if c else None
    stab = M.mac_bytes(sta) if sta is not None else None
    t_first = recs[0].t
    out = {"ap": M.mac_str(apb), "sta": M.mac_str(stab) if stab else None, "frames": len(recs),
           "duration_s": round(recs[-1].t - t_first, 3)}
    up = [r for r in recs if not r.tx and r.h.addr2 == stab]
    dl = [r for r in recs if r.tx and r.h.addr1 == stab and r.h.ftype == M.TYPE_DATA and not r.h.sub & 4]

    # ---- join timeline
    ev = []
    for r in recs:
        if stab not in (r.h.addr1, r.h.addr2): continue
        if r.h.ftype == M.TYPE_MGMT and r.h.sub in (M.ST_AUTH, M.ST_ASSOC_REQ, M.ST_ASSOC_RESP, M.ST_REASSOC_REQ,
                                                    M.ST_REASSOC_RESP, M.ST_DISASSOC, M.ST_DEAUTH):
            ev.append((r.t, ("ap->sta " if r.tx else "sta->ap ") + r.h.kind))
        elif r.dhcp:
            ev.append((r.t, ("ap->sta " if r.tx else "sta->ap ") + "dhcp " + str(r.dhcp)))
    # the kernel re-sends a station's broadcast DHCP to the BSS: keep the station's own and the unicast replies
    out["timeline"] = [(round(t - t_first, 4), e) for t, e in ev]

    # ---- power save
    pm = [(r.t, bool(r.h.pwrmgt)) for r in up if r.h.ftype in (M.TYPE_DATA, M.TYPE_MGMT)]
    pt = [p[0] for p in pm]
    dozes = []; ps = False; t_ps = None; n_pm1_null = n_null = 0
    for r in up:
        if r.h.ftype == M.TYPE_DATA and r.h.sub & 4:
            n_null += 1; n_pm1_null += bool(r.h.pwrmgt)
    for t, p in pm:
        if p and not ps: t_ps = t
        if not p and ps and t_ps is not None: dozes.append(t - t_ps)
        ps = p
    dozes.sort()

    def ps_at(t):
        j = bisect.bisect_right(pt, t) - 1
        return pm[j][1] if j >= 0 else False
    out["power_save"] = {
        "null_frames": n_null, "null_pm1": n_pm1_null, "doze_periods": len(dozes),
        "doze_ms": {"p50": round(1e3 * _pct(dozes, .5), 1), "p90": round(1e3 * _pct(dozes, .9), 1),
                    "max": round(1e3 * dozes[-1], 1)} if dozes else None,
        "doze_total_s": round(sum(dozes), 2),
        "ps_polls": sum(1 for r in up if r.h.ftype == M.TYPE_CTRL and r.h.sub == M.ST_PSPOLL),
        "dl_in_ps_at_delay_ms": {d: sum(ps_at(r.t + d / 1e3) for r in dl) for d in PS_DELAYS_MS},
        "dl_frames": len(dl)}

    # ---- re-hands (same 802.11 sequence AND same body handed again within 2 s; the body check keeps sequence-number
    # wrap at thousands of frames per second from counting as re-hands)
    hands = {}; rehand = []
    for r in dl:
        s = (r.h.seq, zlib.crc32(r.frame[24:]))
        if s in hands and r.t - hands[s] < 2.0: rehand.append((hands[s], r.t, r))
        hands[s] = r.t
    rh_ps = sum(1 for a, b, _ in rehand if any(pm[k][1] for k in range(bisect.bisect_left(pt, a), bisect.bisect_left(pt, b))))
    gaps = sorted(b - a for a, b, _ in rehand)
    out["rehand"] = {"frames": len(rehand), "with_doze_between": rh_ps,
                     "gap_ms_p50": round(1e3 * _pct(gaps, .5), 1) if gaps else None}
    rehand_ids = {id(r) for _, _, r in rehand}

    # ---- TCP (downlink payload segments to the station; uplink ACKs from it)
    seen_t = set(); tcp_cls = {}
    for r in dl:
        if r.tcp is None or r.tcp[6] == 0: continue
        src, dst, sp, dp, seq, ack, ln, fl = r.tcp
        k = (src, sp, dst, dp, seq)
        if id(r) in rehand_ids: tcp_cls[id(r)] = "rehand"
        elif k in seen_t: tcp_cls[id(r)] = "dup"
        else: tcp_cls[id(r)] = "new"
        seen_t.add(k)
    uniq = sum(r.tcp[6] for r in dl if tcp_cls.get(id(r)) == "new")
    handed = sum(r.tcp[6] for r in dl if id(r) in tcp_cls)
    # duplicate ACKs from the station (pure ACK, same ack number as its previous pure ACK on that flow), then the
    # TCP duplicates the sender handed within 2 ms of one
    last_ack = {}; dupack_t = []; seen_up = set()
    for r in up:
        if r.tcp is None: continue
        key = (r.h.seq, r.h.sub)
        if r.h.retry and key in seen_up: continue                       # an 802.11 retry of a frame we have
        seen_up.add(key)
        src, dst, sp, dp, seq, ack, ln, fl = r.tcp
        f = (src, sp, dst, dp)
        if ln == 0 and not fl & 0x07:                                   # pure ACK (no SYN/FIN/RST)
            if last_ack.get(f) == ack: dupack_t.append(r.t)
            last_ack[f] = ack
    dup_after = sum(1 for r in dl if tcp_cls.get(id(r)) == "dup" and
                    0 <= r.t - (dupack_t[bisect.bisect_right(dupack_t, r.t) - 1] if bisect.bisect_right(dupack_t, r.t) else -9) <= 0.002)
    ncls = collections.Counter(tcp_cls.values())
    out["tcp"] = {"dl_segments": len(tcp_cls), "new": ncls["new"], "dup": ncls["dup"], "rehand": ncls["rehand"],
                  "unique_bytes": uniq, "handed_bytes": handed,
                  "amplification": round(handed / uniq, 2) if uniq else None,
                  "dup_acks_from_sta": len(dupack_t), "dups_within_2ms_of_dup_ack": dup_after}

    # ---- uplink retries whose original we received
    dlt = [r.t for r in dl]
    seen = {}; ul = collections.Counter()
    for r in up:
        if r.h.seq is None: continue
        key = (r.h.ftype, r.h.sub, r.h.seq)
        i = bisect.bisect_left(dlt, r.t - 0.05)
        busy = i < len(dlt) and dlt[i] < r.t
        if not r.h.retry:
            ul["orig_busy" if busy else "orig_idle"] += 1
        elif key in seen and r.t - seen[key] < 0.1:
            ul["dup_retry_busy" if busy else "dup_retry_idle"] += 1
        else:
            ul["retry_only"] += 1
        seen[key] = r.t
    out["uplink"] = dict(ul, frames=len(up))

    # ---- per bin
    def kernel_bins(off):
        k = collections.Counter()
        for r in recs:
            if r.tx: k[int((r.t - t_first - off) // bin_s)] += 1
        n = max(k) + 1 if k else 0
        return [k.get(i, 0) for i in range(n)]
    off = 0.0
    if relay:
        a = align(kernel_bins, relay, [x / 10 for x in range(-100, 21)])
        if a: off = a[0]
    if t0 is not None: off = t0 - t_first
    out["bin_offset_s"] = off
    B = collections.defaultdict(collections.Counter)
    bt = collections.defaultdict(list)
    for r in recs:
        b = int((r.t - t_first - off) // bin_s)
        if r.tx: B[b]["kernel"] += 1
    for r in dl:
        b = int((r.t - t_first - off) // bin_s)
        B[b]["dl"] += 1; B[b]["dl_bytes"] += len(r.frame); bt[b].append(r.t)
        c = tcp_cls.get(id(r))
        if c: B[b]["tcp_" + c] += 1
        if c == "new": B[b]["goodput_bytes"] += r.tcp[6]
    for r in up:
        b = int((r.t - t_first - off) // bin_s)
        B[b]["ul"] += 1; B[b]["ul_retry"] += r.h.retry
        if r.h.ftype == M.TYPE_DATA and r.h.sub & 4: B[b]["ul_null"] += 1
    nb = max(list(B) + [len(relay or []) - 1]) + 1
    rows = []
    for b in range(nb):
        x = B.get(b, collections.Counter())
        tt = bt.get(b, [])
        mx50 = max((bisect.bisect_left(tt, t + 0.05) - i for i, t in enumerate(tt)), default=0)
        row = {"bin": b, "kernel": x["kernel"], "dl": x["dl"], "dl_kB": round(x["dl_bytes"] / 1e3, 1),
               "dl_max_per_50ms": mx50, "tcp_new": x["tcp_new"], "tcp_dup": x["tcp_dup"], "tcp_rehand": x["tcp_rehand"],
               "goodput_kbit_s": round(8 * x["goodput_bytes"] / bin_s / 1e3, 1),
               "ul": x["ul"], "ul_retry": x["ul_retry"], "ul_null": x["ul_null"]}
        if relay and b < len(relay):
            k, ack, noack, retries, tok = relay[b]
            row.update(relay_kernel=k, relay_ack=ack, relay_noack=noack, relay_retries=retries)
        rows.append(row)
    out["bins"] = rows
    gp = [r["goodput_kbit_s"] for r in rows]
    out["goodput_kbit_s"] = {"mean": round(8 * uniq / max(1e-9, out["duration_s"]) / 1e3, 1), "best_bin": max(gp) if gp else 0}
    return out


def report(a, relay_stats=None):
    L = []
    w = L.append
    w("AP %s, station %s, %d frames over %.1f s" % (a["ap"], a["sta"], a["frames"], a["duration_s"]))
    w("join timeline (s from the first frame):")
    for t, e in a["timeline"][:40]:
        w("  %8.3f  %s" % (t, e))
    p = a["power_save"]
    w("power save: %d null frames (%d with PM=1), %d doze periods, doze p50 %s ms p90 %s ms, %.1f s dozing; "
      "PS-Polls %d" % (p["null_frames"], p["null_pm1"], p["doze_periods"], (p["doze_ms"] or {}).get("p50"),
                       (p["doze_ms"] or {}).get("p90"), p["doze_total_s"], p["ps_polls"]))
    w("  downlink frames (%d) the station had signalled doze for, if put on air at hand time + d:" % p["dl_frames"])
    w("    " + "  ".join("d=%d ms: %d (%.0f%%)" % (d, n, 100 * n / max(1, p["dl_frames"])) for d, n in p["dl_in_ps_at_delay_ms"].items()))
    rh = a["rehand"]
    w("re-handed by the kernel with the same 802.11 sequence: %d (%d with a doze between: mac80211's PS filtering), "
      "gap p50 %s ms" % (rh["frames"], rh["with_doze_between"], rh["gap_ms_p50"]))
    t = a["tcp"]
    w("downlink TCP segments: %d = new %d + TCP-level duplicates %d + re-handed %d; unique %d B of %d B handed "
      "(x%s); duplicate ACKs from the station %d, TCP duplicates within 2 ms of one %d"
      % (t["dl_segments"], t["new"], t["dup"], t["rehand"], t["unique_bytes"], t["handed_bytes"], t["amplification"],
         t["dup_acks_from_sta"], t["dups_within_2ms_of_dup_ack"]))
    u = a["uplink"]
    oi, ob = u.get("orig_idle", 0), u.get("orig_busy", 0)
    di, db = u.get("dup_retry_idle", 0), u.get("dup_retry_busy", 0)
    w("uplink: %d frames; retries of frames we HAD received (our SIFS ACK not taken): idle %d of %d (%.1f%%), "
      "busy %d of %d (%.1f%%); retries without the original heard %d"
      % (u["frames"], di, oi, 100 * di / max(1, oi), db, ob, 100 * db / max(1, ob), u.get("retry_only", 0)))
    g = a["goodput_kbit_s"]
    w("goodput (unique TCP payload): mean %.1f kbit/s, best bin %.1f kbit/s" % (g["mean"], g["best_bin"]))
    w("bins (offset %.1f s):" % a["bin_offset_s"])
    hdr = "  bin kernel  dl  max50ms  tcp new/dup/rehand  goodput  ul retry null"
    if a["bins"] and "relay_noack" in a["bins"][0]: hdr += " | relay kernel ack noack retries"
    w(hdr)
    for r in a["bins"]:
        s = "  %3d %6d %4d %7d   %4d %4d %4d   %7.1f  %4d %4d %4d" % (
            r["bin"], r["kernel"], r["dl"], r["dl_max_per_50ms"], r["tcp_new"], r["tcp_dup"], r["tcp_rehand"],
            r["goodput_kbit_s"], r["ul"], r["ul_retry"], r["ul_null"])
        if "relay_noack" in r:
            s += " | %6d %4d %5d %5d" % (r["relay_kernel"], r["relay_ack"], r["relay_noack"], r["relay_retries"])
        w(s)
    if relay_stats:
        c = relay_stats.get("counts", {})
        w("relay totals: statuses ack %s noack %s, of the noack: queue overflow %s, airtime-cap drops %s, PS filtered/"
          "flushed %s/%s; attempts acked %s / no-ack %s; host resends %s"
          % (c.get("status_ack"), c.get("status_noack"), c.get("res_overflow", 0), c.get("q_airtime_drop", 0),
             c.get("ps_filtered", 0), c.get("ps_flushed", 0), c.get("res_acked"), c.get("res_no-ack"), c.get("host_retries")))
        t = a["tcp"]
        w("acceptance: TCP resends %.1f%% of downlink TCP segments (target < 5%%), "
          "queue overflows %s (target 0)" % (100.0 * t["dup"] / max(1, t["dl_segments"]), c.get("res_overflow", 0)))
    return "\n".join(L)


def relay_json(text):
    """The relay's exit JSON (the last '{' at column 0 .. end), or None."""
    i = text.rfind("\n{")
    if i < 0: return None
    try:
        return json.loads(text[i + 1:])
    except ValueError:
        return None


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("pcap")
    ap.add_argument("--relay-log", default=None)
    ap.add_argument("--ap", default=AP_DEFAULT)
    ap.add_argument("--sta", default=None)
    ap.add_argument("--bin", type=float, default=10.0)
    ap.add_argument("--json", default=None)
    a = ap.parse_args(argv)
    recs = load(M.read_pcap(a.pcap), a.ap)
    relay = rj = None
    if a.relay_log:
        txt = open(a.relay_log).read()
        relay = parse_relay_lines(txt); rj = relay_json(txt)
    res = analyse(recs, a.ap, a.sta, a.bin, relay)
    print(report(res, rj))
    if a.json:
        with open(a.json, "w") as f: json.dump(res, f, indent=1, default=str)
    return res


if __name__ == "__main__":
    main()
