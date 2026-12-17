#!/usr/bin/env bash
set -euo pipefail

# Linux tc netem WAN impairment helper for teleop-core testing.
# Defaults: 120 ms delay, 30 ms jitter (normal distribution), 5% packet loss.

IFACE="${2:-lo}"
DELAY="${DELAY:-120ms}"
JITTER="${JITTER:-30ms}"
LOSS="${LOSS:-5%}"

usage() {
  cat <<EOF
Usage: sudo $0 <apply|status|clear> [interface]
Environment overrides:
  DELAY=120ms JITTER=30ms LOSS=5%
Example:
  sudo $0 apply lo
  sudo $0 status lo
  sudo $0 clear lo
EOF
}

case "${1:-}" in
  apply)
    tc qdisc replace dev "$IFACE" root netem delay "$DELAY" "$JITTER" distribution normal loss "$LOSS"
    echo "[netem] Applied on $IFACE: delay=$DELAY jitter=$JITTER loss=$LOSS"
    ;;
  status)
    tc qdisc show dev "$IFACE"
    ;;
  clear)
    tc qdisc del dev "$IFACE" root 2>/dev/null || true
    echo "[netem] Cleared root qdisc on $IFACE"
    ;;
  *)
    usage
    exit 1
    ;;
esac
