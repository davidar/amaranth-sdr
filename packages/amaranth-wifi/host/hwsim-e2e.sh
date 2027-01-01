#!/bin/sh
# Run wifihost.e2e (real hostapd + wpa_supplicant over mac80211_hwsim, the relay on a software radio) in a
# rootless podman container that owns its network namespace. Once per boot on the host:
#     sudo modprobe mac80211_hwsim radios=0 support_p2p_device=0
#     sh host/hwsim-e2e.sh [open|wpa2|lossy|all] [OUTDIR]
set -eu
VARIANT=${1:-all}
OUT=${2:-$(mktemp -d)}
HOST=$(cd "$(dirname "$0")" && pwd)
IMAGE=${IMAGE:-localhost/amaranth-wifi-e2e}
[ -d /sys/module/mac80211_hwsim ] || { echo "mac80211_hwsim is not loaded: sudo modprobe mac80211_hwsim radios=0 support_p2p_device=0"; exit 2; }
if ! podman image exists "$IMAGE"; then
  printf 'FROM docker.io/library/debian:stable-slim\nRUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends hostapd wpasupplicant iw iproute2 iputils-ping util-linux python3 && rm -rf /var/lib/apt/lists/*\n' \
    | podman build -t "$IMAGE" -f - .
fi
mkdir -p "$OUT"
run() {
  name=$1; shift
  podman run --rm --cap-add NET_ADMIN,NET_RAW,SYS_ADMIN -v "$HOST:/src:ro" -v "$OUT:/out" -e PYTHONPATH=/src -e HOME=/tmp \
    "$IMAGE" python3 -m wifihost.e2e --workdir "/out/$name" --out "/out/$name.json" "$@"
}
rc=0
case $VARIANT in open|all) run open || rc=1;; esac
case $VARIANT in wpa2|all) run wpa2 --wpa || rc=1;; esac
case $VARIANT in lossy|all) run lossy --wpa --loss 0.2 || rc=1;; esac
echo "results in $OUT (exit $rc)"
exit $rc
