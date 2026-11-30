#!/usr/bin/env bash
# 在容器內執行 mpremote，連到機器人的 CH340 序列埠。
# 用法: tools/mpy.sh <mpremote 子指令...>，例如 tools/mpy.sh exec "print(1)"
# repo 唯讀掛載在 /work，只有 backup/ 可寫。序列埠可用 QUAD_PORT 覆寫。
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
PORT=${QUAD_PORT:-/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0}
DEV=$(readlink -f "$PORT")
test -c "$DEV" || { echo "找不到序列埠 $PORT" >&2; exit 1; }
mkdir -p "$ROOT/backup"
test -d "$ROOT/backup"
T=${QUAD_TIMEOUT:-120}
# 容器內也套 timeout：板子中途重開時 mpremote 會卡住，只砍外層 docker client 不會停掉容器
exec timeout $((T + 15)) docker run --rm -i --network none \
  --user "$(id -u):$(id -g)" --group-add "$(stat -c %g "$DEV")" --device "$DEV:/dev/ttyQUAD" \
  -e HOME=/tmp --memory 256m --cpus 1 --pids-limit 32 \
  --log-opt max-size=10m --log-opt max-file=3 \
  -v "$ROOT":/work:ro -v "$ROOT/backup":/work/backup -w /work \
  quad-mpytool:1.29.0 timeout "$T" mpremote connect /dev/ttyQUAD "$@"
