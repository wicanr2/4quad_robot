#!/usr/bin/env bash
# 控制四足機器人的開機自動來回（autorun）。在容器內執行 tools/scripts/autorun.py。
# 用法:
#   tools/autorun.sh                         跑 10 分鐘（每輪往前、往後各 3 個週期，PWM 20 ms），結束時關掉
#   tools/autorun.sh --minutes 0 --steps 10  一直跑到 Ctrl-C，每輪 10 個週期
#   tools/autorun.sh --pwm-ms 30 --speed 0.5 --keep   設好就離開，autorun 留著跑
#   tools/autorun.sh --off                   關掉 autorun
#   tools/autorun.sh --status                看目前狀態
# 參數說明與範例：tools/autorun.sh --help。序列埠日誌寫在 logs/autorun-<時間>.log
set -euo pipefail

usage() {
  cat <<'HELP'
tools/autorun.sh：控制四足機器人的開機自動來回（autorun，韌體 0.14.0 起）

autorun 開啟後，機器人開機 3 秒會逐顆接上舵機（每 0.8 秒一顆），接著不斷重複：
往前 N 個週期、往後 N 個週期。設定存在板子的 NVS，brownout 重開後會自己接著跑，
不接電腦也會跑。開發板的 USB 要接電腦，這個腳本才能下指令。

想要快：tools/autorun.sh --fast --minutes 0（原廠快速步態，一直跑到 Ctrl-C）
電源只撐得住約 5 顆時：固定停用 3 顆，例如 tools/autorun.sh --fast --disabled 4,5,1 --minutes 0

用法：tools/autorun.sh [選項]

選項：
  --fast           快速組合：--gait forward --steps 10 --speed 1 --slew 240 --max-moving 8 --pwm-ms 20。
                   另外給的參數優先，例如 --fast --steps 5（韌體 0.12.0 起）
  --gait G         步態，預設 walk：
                     walk     逆運動學爬行，一個週期 4 秒，一次抬一隻腳，穩但慢（約 0.5 cm/秒）
                     forward  原廠 forward、backward，一個週期 0.8 秒，快；四隻腳同時擺動，比較耗電
  --minutes M      跑 M 分鐘後自動關掉 autorun。預設 10。0 表示一直跑到按 Ctrl-C
  --steps N        每一輪往前、往後各走幾個週期，1 到 10。預設 3（--fast 時 10）
                   walk 一個週期 4 秒、機身前進約 2 cm；forward 一個週期 0.8 秒
  --pwm-ms P       舵機 PWM 週期，10 到 40 ms。預設 20（50 Hz，SG90 的標稱值）
                   其他值是實驗用。推測週期越長，舵機每秒被驅動的次數越少，力氣與耗電都變小，尚未量測
  --speed S        動作速度倍率，0.25 到 1。預設 1。0.5 表示每一步花兩倍時間
  --slew D         每顆舵機的轉速上限，30 到 600 度/秒。預設 240。
                   低於 120 時步態跟不上設計的角度，會明顯變慢、變形
  --max-moving K   同一時間最多幾顆舵機在轉，1 到 8。預設 8。少於 8 也會讓步態變慢
  --stagger        8 顆的 PWM 脈衝錯開開始時間（相鄰 2.4 ms），分散舵機同時起動的電流。
                   不給就關閉。電源接近極限時可以試試
  --max-driven K   同一時間最多 K 顆舵機有 PWM（出力），1 到 8。預設 8 表示不啟用（韌體 0.14.0 起）。
                   小於 8 時動態輪流：每 120 ms 挑「還要轉最多、停止出力最久」的 K 顆出力，
                   其餘暫時不出力（會短暫變軟）；每次最多換上 2 顆，停最久的一定會輪到。
                   實測（docs/05 V19 輪流）：電源不足時比不輪流更容易 brownout，
                   因為每次恢復出力的舵機都會全速轉回目標。電源不足時改用 --disabled 固定停用
  --interleave     左側 4 顆（0、2、4、6）與右側 4 顆（1、3、5、7）的脈衝錯開半個 PWM 週期，
                   同一時間只驅動 4 顆（韌體 0.13.0 起）。可搭配 --pwm-ms 40 讓兩組間隔 20 ms。
                   電源只撐得住約 5 顆同時動作時用
  --disabled LIST  停用的舵機 index，逗號分隔，例如 6,7（停用的腳不出力）。
                   none 表示全部啟用；不給就沿用板子上原本的設定
                   index：0 左前水平、1 右前水平、2 左前抬腿、3 右前抬腿、
                          4 左後水平、5 右後水平、6 左後抬腿、7 右後抬腿
  --keep           設定好就結束腳本，autorun 留著繼續跑（之後可以拔掉電腦 USB）
  --off            關掉 autorun
  --status         印出目前狀態（autorun、步數、PWM 週期、開機與 brownout 累計次數等）
  -h, --help       顯示這份說明

範例：
  tools/autorun.sh --fast --minutes 0
      最快：原廠快速步態，往前、往後各 10 個週期輪流，一直跑到按 Ctrl-C
  tools/autorun.sh --fast --keep
      最快，設好就結束腳本，autorun 留著跑；之後拔掉 USB 也會跑
  tools/autorun.sh --fast --disabled 4,5,1 --minutes 0
      電源只撐得住約 5 顆時：固定停用 3 顆（這 3 隻關節不出力），快速步態一直跑到按 Ctrl-C
  tools/autorun.sh --status
      看目前設定與開機、brownout 累計次數
  tools/autorun.sh
      用預設值跑 10 分鐘（往前、往後各 3 個週期），時間到自動關掉並印出統計
  tools/autorun.sh --minutes 30 --steps 10
      跑 30 分鐘，每輪往前、往後各 10 個週期
  tools/autorun.sh --minutes 0 --pwm-ms 30 --speed 0.5
      PWM 週期 30 ms、半速，一直跑到按 Ctrl-C，按下後自動關掉
  tools/autorun.sh --steps 5 --keep
      設成每輪 5 個週期後腳本就結束，autorun 留著跑；之後拔掉 USB 也會跑
  tools/autorun.sh --minutes 2 --disabled 6,7
      停用後腳兩顆抬腿舵機跑 2 分鐘（電源不夠時用來比較）
  tools/autorun.sh --fast --stagger --minutes 2
      快速步態加錯開相位跑 2 分鐘，看 SUMMARY 的 brownouts 有沒有比不加時少
  tools/autorun.sh --fast --interleave --pwm-ms 40 --minutes 2
      快速步態，左右兩組輪流驅動、間隔 20 ms，同一時間只驅動 4 顆
  tools/autorun.sh --off
      關掉 autorun；之後開機機器人不會自己動

輸出：
  跑的時候每 10 秒印一行：完成的動作數、這段期間開機與 brownout 增加的次數、目前動作、接上幾顆舵機。
  結束時印 SUMMARY，包含每分鐘 brownout 次數。序列埠完整日誌在 logs/autorun-<時間>.log。

注意：
  - 步數、PWM 週期等設定存在板子的 NVS；用 rust/flash.sh 燒錄韌體會把 NVS 清掉，回到預設、autorun 關閉。
  - 擴充板要接 5V 3A 以上的電源，否則接上舵機時就會 brownout 重開（docs/05 V19）。
    動作越快、越多顆同時轉，需要的電流越大；電源不夠時快速步態只會重開得更頻繁。
  - 不要同時開兩個這個腳本，序列埠同時間只能給一個程式用。
HELP
}

for arg in "$@"; do
  case "$arg" in
    -h | --help) usage; exit 0 ;;
  esac
done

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
