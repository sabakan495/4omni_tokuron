#!/usr/bin/env bash
set -euo pipefail

SUDO=""
if [ "$(id -u)" -ne 0 ]; then
  SUDO="sudo"
fi

CMD="${1:-up}"
IFACE="${2:-can0}"
BITRATE="${3:-1000000}"  # デフォルト 1Mbps

case "$CMD" in
  up)
    if ! ip link show "$IFACE" >/dev/null 2>&1; then
      echo "Error: '$IFACE' が見つかりません（USB-CANの接続を確認してください）" >&2
      exit 1
    fi
    $SUDO ip link set "$IFACE" down 2>/dev/null || true
    $SUDO ip link set "$IFACE" type can bitrate "$BITRATE"
    $SUDO ip link set "$IFACE" up
    echo "=== $IFACE UP (bitrate: $BITRATE) ==="
    ;;

  down)
    $SUDO ip link set "$IFACE" down
    echo "=== $IFACE DOWN ==="
    ;;

  vcan)
    VCAN="${2:-vcan0}"
    $SUDO modprobe vcan
    if ! ip link show "$VCAN" >/dev/null 2>&1; then
      $SUDO ip link add dev "$VCAN" type vcan
    fi
    $SUDO ip link set up "$VCAN"
    echo "=== $VCAN UP (virtual CAN) ==="
    ;;

  *)
    echo "Usage: $0 [up|down|vcan] [iface=can0] [bitrate=1000000]"
    exit 1
    ;;
esac
