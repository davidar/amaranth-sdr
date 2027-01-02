#!/bin/sh
# Inside the access-point container (started by host/ap-run.sh; PID 1 in a rootless user namespace with NET_ADMIN +
# NET_RAW over the container's own network namespace only). Everything an access point needs around the relay:
#
#   the radio     a mac80211_hwsim radio in THIS network namespace, with the relay as its medium. Either the relay
#                 is a command run here (RELAY_CMD, e.g. the software radio of --soft, or your radio's relay when its
#                 device is passed into the container), or it runs outside and creates the radio in this namespace
#                 (no RELAY_CMD: this script waits for a wireless interface to appear). The interface is renamed $IFN.
#   hostapd       802.11g, OFDM rates only, no 802.11n, WPA2-PSK (CCMP in mac80211: the radio sees encrypted frames)
#                 or open. MAX_RATE below 54 (an AP receiver that decodes only up to that rate) and CCK=1 (a DSSS
#                 receiver that decodes CCK) change the rates offered (wifihost.mac.hostapd_rates). No country code:
#                 a user namespace cannot set the regulatory domain, and the world domain covers channels 1-11.
#   addresses     $NET.1/24 on the interface; dnsmasq: DHCP .10-.50, DNS forwarded to the container's resolver
#   NAT           nft masquerade of the clients out of the container's uplink (nft_masq must already be loaded on
#                 the host; iptables-nft as a fallback)
#   TCP splice    SPLICE=1: the clients' TCP ends here (wifihost.tcp_splice + an nft redirect), so the lossy Wi-Fi leg
#                 has Linux TCP at both ends and the container's user-mode network only carries container-to-host
#                 TCP. The splice must be LISTENING before the redirect goes in: with the redirect and no listener
#                 every client connection is refused, which a phone shows as "connected, no internet".
#   SELFTEST=1    with the --station client of wifihost.softap: a lease, a ping to the AP, a name through dnsmasq,
#                 an HTTP download (through NAT and the splice); prints RESULT lines and ends with exit 0 / 1.
#
# SIGINT / SIGTERM stop dnsmasq, hostapd (its deauthentications still go out), the splice, then the relay.
# Environment: IFN SSID CHAN NET OPEN PSKF MAX_RATE CCK SPLICE RELAY_CMD SELFTEST URL OUT (defaults below).
set -u
SRC=$(cd "$(dirname "$0")" && pwd)
export PYTHONPATH="$SRC${PYTHONPATH:+:$PYTHONPATH}" PYTHONUNBUFFERED=1
IFN=${IFN:-wlan-ap}; SSID=${SSID:-amaranth-ap}; CHAN=${CHAN:-6}; NET=${NET:-192.168.80}; OPEN=${OPEN:-0}
PSKF=${PSKF:-/psk}; MAX_RATE=${MAX_RATE:-54}; CCK=${CCK:-0}; SPLICE=${SPLICE:-1}; RELAY_CMD=${RELAY_CMD:-}
SELFTEST=${SELFTEST:-0}; URL=${URL:-http://example.com/}; OUT=${OUT:-/out}
say() { echo "[run] $*"; }
prefix() { tail -n +1 -F "$2" 2>/dev/null | sed -u "s/^/[$1] /" & }

if [ "$OPEN" = 0 ]; then
  PSK=$(cat "$PSKF" 2>/dev/null) || { say "no passphrase file $PSKF (ap-run.sh makes one; OPEN=1 for an open network)"; exit 2; }
  case $PSK in *[!A-Za-z0-9-]*|"") say "the passphrase in $PSKF must be 8-63 of [A-Za-z0-9-]"; exit 2;; esac
  [ ${#PSK} -ge 8 ] && [ ${#PSK} -le 63 ] || { say "the passphrase in $PSKF must be 8-63 characters"; exit 2; }
fi
RL=$OUT/relay.log; HL=$OUT/hostapd.log; DL=$OUT/dnsmasq.log; SPL=$OUT/splice.log
: >"$HL"; : >"$DL"; : >"$SPL"; [ -z "$RELAY_CMD" ] || : >"$RL"
[ -z "$RELAY_CMD" ] || prefix relay "$RL"; prefix hostapd "$HL"; prefix dnsmasq "$DL"; prefix splice "$SPL"
RELAY=""; HAPD=""; DNSM=""; SPID=""; RC=0
stop() {
  trap '' INT TERM
  say "stopping: dnsmasq, hostapd, the splice, then the relay"
  [ -n "$DNSM" ] && kill -TERM "$DNSM" 2>/dev/null
  [ -n "$HAPD" ] && { kill -TERM "$HAPD" 2>/dev/null; sleep 1; }
  [ -n "$SPID" ] && kill -TERM "$SPID" 2>/dev/null
  if [ -n "$RELAY" ]; then
    kill -TERM "$RELAY" 2>/dev/null
    i=0; while kill -0 "$RELAY" 2>/dev/null && [ $i -lt 40 ]; do sleep 0.5; i=$((i + 1)); done
    kill -0 "$RELAY" 2>/dev/null && { say "the relay did not stop in 20 s: killing it"; kill -KILL "$RELAY"; }
  fi
  sleep 0.5; say "stopped (exit $RC); logs in the output directory"; exit $RC
}
trap stop INT TERM

# the radio
if [ -n "$RELAY_CMD" ]; then
  # shellcheck disable=SC2086
  $RELAY_CMD >"$RL" 2>&1 &
  RELAY=$!; say "relay: $RELAY_CMD (pid $RELAY)"
else
  say "waiting for a relay outside to create its radio in this network namespace"
fi
i=0; W=""; until [ -n "$W" ]; do
  W=$(iw dev 2>/dev/null | awk '$1 == "Interface" { print $2; exit }')
  [ -z "$RELAY" ] || kill -0 "$RELAY" 2>/dev/null || { say "the relay exited before its radio appeared"; RELAY=""; RC=1; stop; }
  i=$((i + 1)); [ $i -lt 240 ] || { say "no radio after 120 s"; RC=1; stop; }
  [ -n "$W" ] || sleep 0.5; done
if [ "$W" != "$IFN" ]; then ip link set dev "$W" down; ip link set dev "$W" name "$IFN"; fi
say "radio interface $W -> $IFN"
ip addr add "$NET.1/24" dev "$IFN"

# hostapd
RATES=$(python3 -c "import sys; from wifihost import mac as M; print(';'.join(M.hostapd_rates($MAX_RATE, bool($CCK))))") \
  || { say "MAX_RATE=$MAX_RATE is not an OFDM rate"; RC=2; stop; }
( umask 077
  cat >/run/hostapd.conf <<EOF
interface=$IFN
driver=nl80211
ctrl_interface=/run/hostapd
ssid=$SSID
hw_mode=g
channel=$CHAN
ieee80211n=0
wmm_enabled=0
supported_rates=${RATES%;*}
basic_rates=${RATES#*;}
beacon_int=100
dtim_period=1
auth_algs=1
ignore_broadcast_ssid=0
ap_max_inactivity=300
EOF
  [ "$OPEN" = 1 ] || printf 'wpa=2\nwpa_key_mgmt=WPA-PSK\nrsn_pairwise=CCMP\nwpa_passphrase=%s\n' "$PSK" >>/run/hostapd.conf )
SEC="WPA2-PSK, passphrase from $PSKF"; [ "$OPEN" = 0 ] || SEC="open"
hostapd -t /run/hostapd.conf >"$HL" 2>&1 &
HAPD=$!
i=0; until grep -q "AP-ENABLED" "$HL"; do
  kill -0 $HAPD 2>/dev/null || { say "hostapd exited"; HAPD=""; RC=1; stop; }
  i=$((i + 1)); [ $i -lt 60 ] || { say "no AP-ENABLED after 30 s"; RC=1; stop; }; sleep 0.5; done

# NAT
if nft -f - <<EOF 2>/dev/null
table ip ap_nat {
  chain post { type nat hook postrouting priority srcnat; policy accept; ip saddr $NET.0/24 oifname != "$IFN" masquerade; }
}
EOF
then say "NAT: nft masquerade for $NET.0/24"
elif iptables -t nat -A POSTROUTING -s "$NET.0/24" ! -o "$IFN" -j MASQUERADE 2>/dev/null
then say "NAT: iptables(-nft) MASQUERADE for $NET.0/24"
else say "NAT: FAILED (nft_masq / xt_MASQUERADE not loaded on the host?): clients reach $NET.1 only"; fi
say "ip_forward=$(cat /proc/sys/net/ipv4/ip_forward), uplink $(ip -4 route show default | awk '{print $5; exit}')"

# the TCP splice: listening first, the redirect second
if [ "$SPLICE" = 1 ]; then
  python3 -m wifihost.tcp_splice --listen "$NET.1:8790" >"$SPL" 2>&1 &
  SPID=$!
  i=0; until grep -q "splice listening" "$SPL"; do
    kill -0 $SPID 2>/dev/null || { SPID=""; break; }
    i=$((i + 1)); [ $i -lt 40 ] || break; sleep 0.25; done
  if [ -z "$SPID" ] || ! grep -q "splice listening" "$SPL"; then
    say "TCP splice: NOT listening (see splice.log): no redirect, the clients' TCP goes through the container's network"
  elif nft -f - <<EOF 2>/dev/null
table ip ap_splice {
  chain pre {
    type nat hook prerouting priority dstnat; policy accept;
    iifname "$IFN" ip daddr != $NET.0/24 meta l4proto tcp redirect to :8790
  }
}
EOF
  then say "TCP splice: nft redirect of the clients' TCP to $NET.1:8790"
  elif iptables -t nat -A PREROUTING -i "$IFN" ! -d "$NET.0/24" -p tcp -j REDIRECT --to-ports 8790 2>/dev/null
  then say "TCP splice: iptables(-nft) REDIRECT of the clients' TCP to $NET.1:8790"
  else say "TCP splice: FAILED to install the redirect: the clients' TCP goes through the container's network"; fi
else say "TCP splice: off"; fi

dnsmasq --no-daemon --conf-file=/dev/null --interface="$IFN" --bind-interfaces --except-interface=lo \
    --dhcp-range="$NET.10,$NET.50,255.255.255.0,12h" --dhcp-option=option:router,"$NET.1" \
    --dhcp-option=option:dns-server,"$NET.1" --dhcp-authoritative --dhcp-leasefile="$OUT/leases" \
    --log-dhcp --no-ping --user=root --group=root --pid-file= >"$DL" 2>&1 &
DNSM=$!
say "READY: SSID $SSID ($SEC) on channel $CHAN, AP $NET.1, DHCP .10-.50; SIGTERM stops everything"

if [ "$SELFTEST" = 1 ]; then
  i=0; until [ -s /run/softap-station ]; do i=$((i + 1)); [ $i -lt 40 ] || break; sleep 0.25; done
  read -r SPIDNS SIF </run/softap-station || { echo "RESULT station FAIL (no station: RELAY_CMD needs --station)"; RC=1; stop; }
  in_sta() { nsenter -t "$SPIDNS" -n "$@"; }
  res() { if [ "$2" = 0 ]; then echo "RESULT $1 ok $3"; else echo "RESULT $1 FAIL $3"; RC=1; fi; }
  i=0; until in_sta iw dev "$SIF" link | grep -q "Connected to"; do i=$((i + 1)); [ $i -lt 150 ] || break; sleep 0.2; done
  in_sta iw dev "$SIF" link | grep -q "Connected to"; res associate $? ""
  in_sta udhcpc -i "$SIF" -n -q -t 10 -T 2 >"$OUT/udhcpc.log" 2>&1; res lease $? "$(in_sta ip -4 -o addr show dev "$SIF" | awk '{print $4}')"
  in_sta ping -c 5 -i 0.2 -W 2 "$NET.1" >"$OUT/ping.log" 2>&1; res ping-ap $? "$(tail -n 1 "$OUT/ping.log")"
  HOSTN=$(echo "$URL" | sed -e 's|^[a-z]*://||' -e 's|[:/].*||')
  in_sta python3 - "$NET.1" "$HOSTN" >"$OUT/dns.log" 2>&1 <<'EOF'
import socket, struct, sys
q = struct.pack(">HHHHHH", 0x1234, 0x0100, 1, 0, 0, 0) + b"".join(bytes([len(p)]) + p.encode() for p in sys.argv[2].split(".")) + b"\0" + struct.pack(">HH", 1, 1)
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.settimeout(5); s.sendto(q, (sys.argv[1], 53))
r = s.recv(512); rcode, answers = r[3] & 15, struct.unpack(">H", r[6:8])[0]
print("rcode %d, %d answers" % (rcode, answers)); sys.exit(0 if rcode == 0 and answers else 1)
EOF
  res dns $? "$HOSTN: $(cat "$OUT/dns.log" | tail -n 1)"
  in_sta python3 -c "import sys, time, urllib.request as u; t = time.time(); n = len(u.urlopen(sys.argv[1], timeout=20).read()); print('%d bytes in %.2f s' % (n, time.time() - t))" "$URL" >"$OUT/http.log" 2>&1
  res http $? "$URL: $(tail -n 1 "$OUT/http.log")"
  if [ "$SPLICE" = 1 ]; then
    sleep 0.5; grep -q "^splice: .* -> .* up [0-9]* B down [1-9]" "$SPL"; res splice $? "$(grep -c ' -> ' "$SPL") connections through it"
  fi
  stop
fi
if [ -n "$RELAY" ]; then
  while kill -0 "$RELAY" 2>/dev/null; do sleep 1; done
  say "the relay exited on its own"; RELAY=""; RC=1; stop
else
  while ip link show dev "$IFN" >/dev/null 2>&1; do sleep 1; done
  say "the radio went away (the relay outside ended)"; stop
fi
