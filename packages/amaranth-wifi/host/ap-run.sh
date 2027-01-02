#!/bin/sh
# An access point as ONE rootless podman container, no sudo: hostapd, dnsmasq, NAT and the TCP splice around a
# mac80211_hwsim radio whose medium is the relay (wifihost.relay). The radio, its interface, the addresses and the
# NAT rules live in the container's own network namespace and die with it; nothing is created on the host. Clients
# get 192.168.80.x and reach the internet through the container's user-mode network (pasta).
#
#   sh host/ap-run.sh --soft --selftest          no hardware: the software radio with a wpa_supplicant client inside;
#                                                association, WPA2, a lease, a ping, a name, an HTTP download through
#                                                NAT and the splice; RESULT lines, exit 0 / 1
#   sh host/ap-run.sh --soft                     the same access point left running (nothing outside can join it)
#   sh host/ap-run.sh --relay 'CMD ... @NETNS@'  your radio: CMD runs on the host under `podman unshare` (so it may
#                                                enter the container's namespaces), with @NETNS@ replaced by the
#                                                container's network namespace (/proc/PID/ns/net). It opens its
#                                                hwsim socket there (wifihost.hwsim.hwsim_in_netns), creates the
#                                                radio, and runs relay.HwsimRelay on a radio object of yours (radio.py
#                                                says what that is; wifihost.softap --netns is the example).
#                                                SIGTERM must stop it. Its output goes to OUT/relay.log.
#   sh host/ap-run.sh --relay-inside 'CMD ...'   the same with CMD run inside the container (a radio whose device
#                                                is passed in with --podman-args "--device ...")
# Options: --ssid S (amaranth-ap)  --chan N (6)  --open | --psk-file F (~/.config/amaranth-wifi/ap.psk, made on the
#   first run, mode 0600, shown once)  --max-rate N (an AP receiver that decodes up to N Mbit/s: hostapd offers no
#   higher rate)  --cck (the receiver decodes CCK: 1/2/5.5/11 Mbit/s offered too)  --no-splice  --out DIR
#   --url URL (the self test's download)  --net SPEC (podman --network, default pasta)  --podman-args "..."
# Ctrl-C / SIGTERM stops the container (hostapd sends its deauthentications) and then the relay.
#
# Once per boot on the host (the one root item):   sudo modprobe mac80211_hwsim radios=0 support_p2p_device=0
# NAT needs nft_masq loaded on the host as well (it usually is, wherever podman or a firewall runs).
set -eu
HOST=$(cd "$(dirname "$0")" && pwd)
IMAGE=${IMAGE:-localhost/amaranth-wifi-ap}
NAME=${NAME:-amaranth-wifi-ap}
MODE=""; RCMD=""; SELFTEST=0; SSID=amaranth-ap; CHAN=6; OPEN=0; PSKF=$HOME/.config/amaranth-wifi/ap.psk
MAXR=54; CCK=0; SPLICE=1; OUT=""; URL=http://example.com/; NETW=pasta; PARGS=""
while [ $# -gt 0 ]; do case $1 in
  --soft) MODE=soft;; --selftest) SELFTEST=1;; --relay) MODE=outside; RCMD=$2; shift;;
  --relay-inside) MODE=inside; RCMD=$2; shift;; --ssid) SSID=$2; shift;; --chan) CHAN=$2; shift;; --open) OPEN=1;;
  --psk-file) PSKF=$2; shift;; --max-rate) MAXR=$2; shift;; --cck) CCK=1;; --no-splice) SPLICE=0;;
  --out) OUT=$2; shift;; --url) URL=$2; shift;; --net) NETW=$2; shift;; --podman-args) PARGS=$2; shift;;
  -h|--help) sed -n '2,27p' "$0"; exit 0;; *) echo "unknown option $1"; exit 2;; esac; shift; done
[ -n "$MODE" ] || { echo "one of --soft, --relay 'CMD', --relay-inside 'CMD' (see --help)"; exit 2; }
[ $SELFTEST = 0 ] || [ $MODE = soft ] || { echo "--selftest goes with --soft"; exit 2; }
[ -d /sys/module/mac80211_hwsim ] || { echo "mac80211_hwsim is not loaded: sudo modprobe mac80211_hwsim radios=0 support_p2p_device=0"; exit 2; }
[ "$(cat /sys/module/mac80211_hwsim/parameters/radios)" = 0 ] || echo "warning: mac80211_hwsim was loaded with radios != 0"
OUT=${OUT:-$(mktemp -d)}; mkdir -p "$OUT"

# WPA2 passphrase: made once (16 characters from an alphabet without look-alikes, in groups of four), kept 0600
if [ $OPEN = 0 ] && [ ! -s "$PSKF" ]; then
  mkdir -p "$(dirname "$PSKF")"
  ( umask 077; python3 -c 'import secrets; a = "abcdefghjkmnpqrstuvwxyz23456789"
k = "".join(secrets.choice(a) for _ in range(16)); print("-".join(k[i:i + 4] for i in range(0, 16, 4)))' >"$PSKF" )
  echo "WPA2 passphrase for SSID $SSID (made now, shown once; stored 0600 in $PSKF): $(cat "$PSKF")"
fi
if ! podman image exists "$IMAGE"; then
  printf 'FROM docker.io/library/debian:stable-slim\nRUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends hostapd wpasupplicant dnsmasq-base nftables iptables iw iproute2 iputils-ping udhcpc util-linux python3 && rm -rf /var/lib/apt/lists/*\n' \
    | podman build -t "$IMAGE" -f - "$OUT"
fi
INSIDE=""
case $MODE in
  soft) INSIDE="python3 -m wifihost.softap --ifname wlan-ap --chan $CHAN --pcap /out/relay.pcap"
        if [ $SELFTEST = 1 ]; then
          INSIDE="$INSIDE --station --ssid $SSID"; [ $OPEN = 1 ] || INSIDE="$INSIDE --psk-file /psk"
        fi;;
  inside) INSIDE=$RCMD;;
esac
MOUNTS="-v $HOST:/src:ro -v $OUT:/out"
[ $OPEN = 1 ] || MOUNTS="$MOUNTS -v $PSKF:/psk:ro"
CAPS="NET_ADMIN,NET_RAW"; [ $SELFTEST = 0 ] || CAPS="$CAPS,SYS_ADMIN"      # the self test's station namespace
echo "logs in $OUT (a relay pcap holds neighbours' frames too: treat it as private)"
if [ "$(podman inspect -f '{{.State.Running}}' "$NAME" 2>/dev/null)" = true ]; then echo "a container named $NAME is running already"; exit 1; fi
podman rm "$NAME" >/dev/null 2>&1 || true
# shellcheck disable=SC2086
podman run -d --name "$NAME" --network "$NETW" --cap-add "$CAPS" --sysctl net.ipv4.ip_forward=1 $MOUNTS $PARGS \
  -e HOME=/tmp -e SSID="$SSID" -e CHAN="$CHAN" -e OPEN="$OPEN" -e MAX_RATE="$MAXR" -e CCK="$CCK" -e SPLICE="$SPLICE" \
  -e SELFTEST="$SELFTEST" -e URL="$URL" -e RELAY_CMD="$INSIDE" "$IMAGE" sh /src/ap-container.sh >/dev/null
RPID=""
if [ $MODE = outside ]; then
  CPID=$(podman inspect -f '{{.State.Pid}}' "$NAME")
  [ -n "$CPID" ] && [ "$CPID" != 0 ] || { echo "the container did not start"; exit 1; }
  CMD=$(echo "$RCMD" | sed "s|@NETNS@|/proc/$CPID/ns/net|g")
  echo "relay on the host: $CMD"
  # its own process id into a file (sh, then exec): `podman unshare` may or may not pass a signal on
  ( RELAY_CMD=$CMD podman unshare sh -c 'echo $$ >"$0"; exec $RELAY_CMD' "$OUT/relay.pid" >"$OUT/relay.log" 2>&1
    echo "RELAY-EXIT $?" >>"$OUT/relay.log" ) &
  RPID=$!
fi
# until the container ends: its own end (self test, the relay gone) or a signal here. The log follower is a
# background job, because a shell runs a trap only between foreground commands and `wait` can be interrupted.
STOPPING=0
trap 'STOPPING=1; podman stop -t 15 "$NAME" >/dev/null 2>&1 || true' INT TERM
podman logs -f "$NAME" 2>&1 &
LPID=$!
wait $LPID 2>/dev/null || true
[ $STOPPING = 0 ] || wait $LPID 2>/dev/null || true
RC=$(podman wait "$NAME" 2>/dev/null) || RC=1
podman rm -f "$NAME" >/dev/null 2>&1 || true
if [ -n "$RPID" ]; then
  kill -TERM "$(cat "$OUT/relay.pid" 2>/dev/null)" 2>/dev/null || true
  wait "$RPID" 2>/dev/null || true
fi
exit "${RC:-1}"
