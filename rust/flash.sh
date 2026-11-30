#!/usr/bin/env bash
# 在容器內把合併映像燒進機器人（位址 0x0）。燒錄會覆寫整個 app 與分割表。
# 用法: rust/flash.sh [image.bin]
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
IMG=${1:-"$ROOT/rust/firmware/target/quad-fw-merged.bin"}
PORT=${QUAD_PORT:-/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0}
DEV=$(readlink -f "$PORT")
test -f "$IMG" && test -c "$DEV"
DIR=$(dirname "$(realpath "$IMG")"); NAME=$(basename "$IMG")
sha256sum "$IMG"
timeout 300 docker run --rm --network none \
  --user "$(id -u):$(id -g)" --group-add "$(stat -c %g "$DEV")" --device "$DEV:/dev/ttyQUAD" \
  -e HOME=/tmp --memory 512m --cpus 1 --pids-limit 64 \
  --log-opt max-size=10m --log-opt max-file=3 \
  -v "$DIR":/img:ro quad-mpytool:1.29.0 \
  timeout 280 esptool --port /dev/ttyQUAD -b 460800 write-flash -z 0x0 "/img/$NAME"
