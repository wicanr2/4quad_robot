#!/usr/bin/env bash
# 只燒亮亮（xiaozhi-5cm）的 app 分割區，保留 NVS、雲端記憶快取等資料分割區。
# 先核對板上的 bootloader 與分割表和這次建置相同，不同就停止（那時要燒合併映像）。
# 用法: tools/scripts/xz_flash_app.sh <xiaozhi-5cm 目錄> [序列埠]
set -euo pipefail
XZ=${1:?xiaozhi-5cm 目錄}
DEV=${2:-/dev/ttyACM0}
LOG=$(mktemp)
trap 'rm -f "$LOG"' EXIT
W=$(mktemp -d)
trap 'rm -rf "$W" "$LOG"' EXIT
test -f "$XZ/rust/target/xiaoyou-merged.bin" && test -c "$DEV"
APP=$(ls -l "$XZ"/rust/target/riscv32imc-esp-espidf/release/xiaoyou >/dev/null && \
  timeout 60 docker run --rm --network none --user "$(id -u):$(id -g)" --memory 512m --cpus 1 --pids-limit 32 \
    --log-opt max-size=10m --log-opt max-file=3 -v "$XZ/rust/target":/t:ro -v "$W":/o python:3.12-slim python -I -c "
m = open('/t/xiaoyou-merged.bin', 'rb').read()
# app 分割區 0x10000 起；去掉結尾的 0xFF，對齊 4 KB
end = 0x300000
while end > 0x10000 and m[end - 1] == 0xFF:
    end -= 1
end = 0x10000 + ((end - 0x10000 + 0xFFF) // 0x1000) * 0x1000
open('/o/head.bin', 'wb').write(m[:0x9000]); open('/o/app.bin', 'wb').write(m[0x10000:end])
print(end - 0x10000)")
echo "app.bin $APP bytes"
run() { timeout 200 docker run --rm --network none --user "$(id -u):$(id -g)" --group-add "$(stat -c %g "$DEV")" --device "$DEV" \
  --memory 512m --cpus 1 --pids-limit 64 --log-opt max-size=10m --log-opt max-file=3 -v "$W":/w:ro \
  xz5cm-esptool:5.7.0 timeout 180 esptool -p "$DEV" "$@" 2>&1; }
run --after no-reset verify-flash 0x0 /w/head.bin | tee "$LOG" | grep -E 'Verification'
grep -q 'Verification successful' "$LOG" || { echo "bootloader 或分割表不同，改燒合併映像" >&2; exit 1; }
run -b 460800 write-flash -z 0x10000 /w/app.bin | grep -E 'Wrote|Hash|rror'
