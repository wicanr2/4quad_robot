#!/usr/bin/env bash
# 在容器內執行模擬亮亮的腳本。
# 用法: tools/liangliang-sim.sh usb [--dry-run]            經 USB 序列（不需同網段）
#       tools/liangliang-sim.sh tcp <IP:9001> [--dry-run]  經 Wi-Fi，主機要和四足機器人在同一個網段
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
mode=${1:?usb 或 tcp}
common=(--rm -i --user "$(id -u):$(id -g)" -e HOME=/tmp --memory 256m --cpus 1 --pids-limit 32
        --log-opt max-size=10m --log-opt max-file=3 -v "$ROOT":/work:ro -w /work)
if [[ $mode == usb ]]; then
  PORT=${QUAD_PORT:-/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0}
  DEV=$(readlink -f "$PORT")
  test -c "$DEV" || { echo "找不到序列埠 $PORT" >&2; exit 1; }
  exec timeout 300 docker run "${common[@]}" --network none --group-add "$(stat -c %g "$DEV")" \
    --device "$DEV:/dev/ttyQUAD" quad-mpytool:1.29.0 timeout 280 python -I tools/liangliang_sim.py --usb /dev/ttyQUAD "${@:2}"
else
  test -f "$ROOT/device.env" || { echo "缺少 device.env" >&2; exit 1; }
  exec timeout 300 docker run "${common[@]}" --network host quad-mpytool:1.29.0 \
    timeout 280 python -I tools/liangliang_sim.py --tcp "${2:?IP:9001}" --token-env device.env "${@:3}"
fi
