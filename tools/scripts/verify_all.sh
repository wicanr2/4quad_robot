#!/usr/bin/env bash
# 依序跑 verify.py 的架高項目（docs/05），序列埠完整日誌與摘要寫進 <輸出目錄>。
# 用法: tools/scripts/verify_all.sh <輸出目錄> [每段 soak 分鐘] [休息分鐘]
# soak 分 6 段比較三種尖峰電流設定，順序 A B C C B A 抵銷隨時間變化的因素（發熱、電源）。
# soak 判定電源失效（連續 3 次 brownout）時，略過之後所有會動舵機的項目。結束時重置晶片，舵機不出力。
set -uo pipefail
OUT=${1:?輸出目錄}
SOAK_MIN=${2:-20}
REST_MIN=${3:-10}
ROOT=$(cd "$(dirname "$0")/../.." && pwd)
DEV=$(readlink -f /dev/serial/by-id/usb-1a86_USB_Serial-if00-port0)
test -c "$DEV" || { echo "找不到序列埠" >&2; exit 1; }
mkdir -p "$OUT" && test -d "$OUT" && test -d "$ROOT/tools"
SUM="$OUT/summary.txt"

run() {  # run <秒數上限> <項目> [參數]
  local lim=$1; shift
  echo "===== $(date '+%F %T') $*" | tee -a "$SUM"
  timeout $((lim + 60)) docker run --rm --network none --user "$(id -u):$(id -g)" \
    --group-add "$(stat -c %g "$DEV")" --device "$DEV:/dev/ttyQUAD" -e HOME=/tmp -e VERIFY_LOG=/out/serial.log \
    --memory 256m --cpus 1 --pids-limit 32 --log-opt max-size=10m --log-opt max-file=3 \
    -v "$OUT":/out -v "$ROOT/tools":/tools:ro quad-mpytool:1.29.0 \
    timeout "$lim" python -I -u /tools/scripts/verify.py /dev/ttyQUAD "$@" 2>&1 | tee -a "$SUM"
  echo "exit=${PIPESTATUS[0]}" | tee -a "$SUM"
}

power_failed() { tail -n 40 "$SUM" | grep -q '判定電源失效'; }

run 120 protocol
run 150 queue
run 300 speed
run 500 stops
run 150 reboot
run $((10 * 60 + 120)) rest 10
A='{}'
B='{"stagger":true}'
C='{"stagger":true,"max_moving":4}'
n=0
for cfg in "$A" "$B" "$C" "$C" "$B" "$A"; do
  n=$((n + 1))
  run $((SOAK_MIN * 60 + 180)) soak "$SOAK_MIN" "$cfg"
  if power_failed; then echo "電源失效，略過其餘動作項目" | tee -a "$SUM"; break; fi
  [ "$n" -lt 6 ] && run $((REST_MIN * 60 + 120)) rest "$REST_MIN"
done
power_failed || run 300 actions
run 180 rest 1
echo "===== $(date '+%F %T') 全部結束" | tee -a "$SUM"
