#!/usr/bin/env bash
# 控制四足機器人的開機自動來回（autorun）。在容器內執行 tools/scripts/autorun.py。
# 用法:
#   tools/autorun.sh                         跑 10 分鐘（每輪往前、往後各 3 個週期，PWM 20 ms），結束時關掉
#   tools/autorun.sh --minutes 0 --steps 10  一直跑到 Ctrl-C，每輪 10 個週期
#   tools/autorun.sh --pwm-ms 30 --speed 0.5 --keep   設好就離開，autorun 留著跑
#   tools/autorun.sh --off                   關掉 autorun
#   tools/autorun.sh --status                看目前狀態
# 選項說明見 tools/scripts/autorun.py。序列埠日誌寫在 logs/autorun-<時間>.log
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
LINK=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0
DEV=$(readlink -f "$LINK" 2>/dev/null || true)
[ -c "$DEV" ] || { echo "找不到四足機器人的序列埠 $LINK" >&2; exit 1; }
mkdir -p "$ROOT/logs"
test -d "$ROOT/logs" && test -d "$ROOT/tools/scripts"
LOG=autorun-$(date +%Y%m%d-%H%M%S).log

# 外層時間上限：--minutes 加 5 分鐘；0（一直跑）時最多 12 小時
MIN=10
ARGS=("$@")
for ((i = 0; i < ${#ARGS[@]}; i++)); do
  [ "${ARGS[$i]}" = "--minutes" ] && MIN=${ARGS[$((i + 1))]:-10}
done
LIMIT=$(awk -v m="$MIN" 'BEGIN { print (m <= 0) ? 43200 : int(m * 60) + 300 }')

exec timeout "$LIMIT" docker run --rm --init --network none \
  --user "$(id -u):$(id -g)" --group-add "$(stat -c %g "$DEV")" --device "$DEV:/dev/ttyQUAD" \
  -e HOME=/tmp --memory 256m --cpus 1 --pids-limit 32 --log-opt max-size=10m --log-opt max-file=3 \
  -v "$ROOT/tools":/tools:ro -v "$ROOT/logs":/logs \
  quad-mpytool:1.29.0 python -I -u /tools/scripts/autorun.py /dev/ttyQUAD --log "/logs/$LOG" "$@"
