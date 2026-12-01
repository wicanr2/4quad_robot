# 亮亮轉達指令

四足機器人沒有麥克風，聲控交給 [xiaozhi-5cm](https://github.com/wicanr2/xiaozhi-5cm) 的亮亮。主人對亮亮說「往前走」，亮亮的 Realtime 模型呼叫 `quad_control` 工具，亮亮把參數轉成一行 JSON，經 Wi-Fi 送到四足機器人的指令介面，再把回應當成工具結果回填，模型用語音回覆主人。

兩台要連同一個 Wi-Fi。四足機器人用 `device.env` 的 `WIFI_SSID` 連線；Rust 版 0.5.0 起連上後以 mDNS 廣播 `quad.local` 與服務 `_quad-ctl._tcp`，亮亮用名稱找它，不必知道熱點分配的 IP。

## 指令介面

一行一個 JSON，回應也是一行 JSON。請求帶 `id` 時回應原樣帶回。暫時版（MicroPython，`tools/mpy/quadctl.py`）與之後的 Rust 版用同一套協定。

| 傳輸 | 認證 |
|---|---|
| TCP 9001 | 第一行必須是 `{"cmd":"auth","token":"..."}`，token 是 `device.env` 的 `QUAD_CONTROL_TOKEN`。錯了等 1 秒回 `{"ok":false,"error":"auth"}` 並斷線。沒設 token 就不開 TCP |
| USB 序列（115200） | 不需認證。以 `#` 開頭的行是 log，不是回應 |

| 指令 | 回應 |
|---|---|
| `{"cmd":"ping"}` | `{"ok":true}` |
| `{"cmd":"status"}` | 版本、`busy`、`current`、`queue`、`done`（完成的動作數）、`errors`、`uptime_ms`、`dry_run`，連上 Wi-Fi 時加 `ip`、`rssi` |
| `{"cmd":"action","name":"forward","steps":2}` | 排進佇列後立刻回 `{"ok":true,"queued":...,"position":n}`，不等動作做完。`steps` 1 到 6，預設 2；佇列最多 4 個 |
| `{"cmd":"stop"}` | 清空佇列，正在做的動作在下一個步態週期前停下並回站姿。回 `stopping`（被停下的動作）與 `dropped`（被清掉的佇列） |
| `{"cmd":"servo","index":0,"deg":90}` | 校正用，單顆舵機轉到絕對角度。忙碌時拒絕 |
| `{"cmd":"stance","z":-55,"fwd":0}` | 逆運動學站姿（Rust 版 0.7.0 起），見 docs/04 |
| `{"cmd":"mode","dry_run":true,"speed":0.5,"slew":240,"budget":4000}` | 欄位都可省略。`dry_run`：乾跑模式，照常排隊與計時，不驅動舵機。`speed`：動作速度倍率 0.25 到 1。`slew`：每顆舵機轉速上限，30 到 600 度/秒。`budget`：8 顆轉速總和上限，60 到 4000 度/秒。另有 `stagger`、`max_moving`、`disabled`（見 docs/02「尖峰電流對策」）與 `reset`（回到預設值）。除了 `dry_run` 以外都只有 Rust 版支援 |
| `{"cmd":"mode","autorun":true}` | 開機自動來回（Rust 版 0.10.0 起）：開機 3 秒後逐顆接上舵機，重複 `walk` 3 個週期、`walk_back` 3 個週期。設定存 NVS，brownout 重開後自動接著跑。`stop` 暫停到下次開機（回應帶 `autorun_paused`）；`autorun: false` 才永久關閉。設定還沒寫進 NVS 前不會開始 |
| `{"cmd":"mode","autorun_steps":3,"pwm_ms":20}` | Rust 版 0.11.0 起。`autorun_steps`：autorun 每一輪往前、往後各幾個週期，1 到 10。`pwm_ms`：PWM 週期 10 到 30 ms，預設 20（SG90 標稱值，其他值是實驗用）。都存 NVS。`action` 的 `steps` 上限也從 6 放寬到 10（MicroPython 暫時版仍是 6，亮亮的工具仍限 6） |
| `{"cmd":"mode","autorun_gait":"forward"}` | Rust 版 0.12.0 起。autorun 每一輪用的步態：`walk`（walk、walk_back，週期 4 秒）或 `forward`（原廠 forward、backward，週期 0.8 秒）。存 NVS |
| `{"cmd":"mode","interleave":true,"pwm_ms":40}` | Rust 版 0.13.0 起。`interleave`：左側 4 顆（0、2、4、6）在 PWM 週期開頭、右側 4 顆（1、3、5、7）延後半個週期送脈衝，同一時間只驅動 4 顆，優先於 `stagger`。`pwm_ms` 上限放寬到 40。都存 NVS |
| `{"cmd":"mode","max_driven":5}` | Rust 版 0.14.0 起。同一時間最多幾顆有 PWM，1 到 8，預設 8（不啟用）。小於啟用顆數時動態輪流：每 120 ms 依「還要轉的角度 + 停止出力秒數 × 20」挑出力的舵機，每次最多換上 2 顆。實測在電源不足時比不輪流更容易 brownout（docs/05 V19 輪流）。存 NVS |
| `{"cmd":"mode","clear_counts":true}` | 把 NVS 裡的開機次數與 brownout 次數清零。動作中回 `busy` |
| status 的計數欄位（0.10.0 起） | `boot_count`、`brownout_count`：NVS 累計的開機與 brownout 重開次數，開機時更新，不接電腦跑也能事後讀；`autorun`、`autorun_paused`、`autorun_rounds`（這次開機排了幾輪） |
| mode 的保存（Rust 版 0.9.1 起） | `dry_run` 以外的設定存進 NVS，重開機後保留。回應的 `persist` 為 `pending`（排程器閒置時寫入）、`unchanged` 或 `unavailable`；`status` 的 `persist_pending` 變回 false 表示已寫入 |

動作名稱只收白名單：`walk`、`walk_back`（逆運動學爬行步態，Rust 版 0.8.0 起，見 docs/04）、`hold`（站好不動，每步 4 秒，Rust 版 0.9.2 起）、`forward`、`backward`、`turn_left`、`turn_right`、`dance`、`front_back`、`moonwalk`、`up_down`、`push_up`、`wave_hand`、`hide`、`hello`、`scared`、`home`。其他名稱回 `unknown action` 並附上可用清單。原廠的 `omni_walk` 有單位混用的疑似錯誤（docs/01），沒有收錄。暫時版的動作沿用原廠 `quad.py`，`hello`、`scared`、`home` 不能中途停；Rust 版任何動作都能在下一格（20 ms）停下。

## quad_control 工具

亮亮要註冊給 Realtime 模型的工具，定義在 `tools/liangliang_sim.py` 的 `QUAD_TOOL`：

```json
{
  "type": "function",
  "name": "quad_control",
  "description": "控制四足機器人。主人要它走路、轉彎、跳舞、打招呼、停下來，或問它在做什麼時呼叫。動作是排隊執行的，停下來用 stop。",
  "parameters": {
    "type": "object",
    "properties": {
      "action": {"type": "string", "enum": ["forward", "backward", "turn_left", "turn_right", "dance", "hello", "wave_hand", "push_up", "up_down", "moonwalk", "hide", "scared", "home", "stop", "status"]},
      "steps": {"type": "integer", "minimum": 1, "maximum": 6, "description": "步態週期數，主人沒說就用 2"}
    },
    "required": ["action"]
  }
}
```

轉換規則（`tool_call_to_command`）：`stop` 轉成 `{"cmd":"stop"}`，`status` 轉成 `{"cmd":"status"}`，其餘轉成 `{"cmd":"action","name":<action>,"steps":<steps 或 2>}`。

## 模擬

`tools/liangliang-sim.sh` 用固定劇本代替模型：每句主人的話配一個預期的工具呼叫，照轉換規則送給四足機器人，檢查回應、等動作做完（`done` 加一），並用 `uptime_ms` 偵測板子有沒有重開機。

```
tools/liangliang-sim.sh usb [--dry-run]            經 USB 序列
tools/liangliang-sim.sh tcp <IP:9001> [--dry-run]  經 Wi-Fi，主機要和四足機器人同網段
```

### 2026-11-30 結果

| 模式 | 傳輸 | 結果 |
|---|---|---|
| 韌體 | 模式 | 傳輸 | 結果 |
|---|---|---|---|
| MicroPython 暫時版 | 乾跑 | USB | 10/10 通過，沒有重開機，`done` 從 0 到 6 |
| MicroPython 暫時版 | 實際驅動舵機 | USB | 6 個動作都在開始後 0.4 到 1.3 秒內重開機，沒有一個做完 |
| Rust R1 | 乾跑 | USB | 10/10 通過，沒有重開機 |
| Rust R1 | 實際驅動舵機 | USB | 舵機逐顆接上到第 7 顆時 brownout，動作還沒開始 |
| Rust 0.3.0，擴充板加接電源 | 實際驅動舵機，`--speed 0.5` | USB | 5/10。不動舵機的 5 項通過；hello 在半速 brownout，之後速度回到 1.0，其餘動作都 brownout |
| Rust 0.3.0，左前腳重裝後 | 實際驅動舵機，`--speed 0.5` | USB | 8/10。forward、backward、dance 加 stop、home 完成；hello、turn_right brownout |
| 任一 | 任一 | TCP | 未測。測試時手機熱點掃不到，主機也不在同一個網段 |

實際驅動失敗的原因是供電，見 docs/01「供電」。

乾跑模式的細項：

| 劇本 | 結果 |
|---|---|
| 「跟大家打招呼」→ `hello` | 回應約 100 ms，動作 2.0 秒 |
| 「往前走三步」→ `forward` 3 步 | 2.4 秒 |
| 「跳個舞」→ `dance` 4 步，1.5 秒後「停！」 | `stopping: dance`，停妥 0.7 秒（含模擬回站姿 0.5 秒） |
| 「飛起來」→ `fly` | `unknown action`，附可用清單 |
| 「走一百步」→ `steps: 99` | `steps must be 1..6` |
| 格式錯誤的一行 | `invalid json` |

回應時間 100 ms 是模擬腳本讀序列埠的輪詢間隔，實際回應更快。

## 亮亮端

實作在 xiaozhi-5cm 的 `rust/src/quad.rs`，說明在該 repo 的 `docs/08-quad-relay.md`：

- `quad_control` 工具定義與轉換規則，與本 repo `tools/liangliang_sim.py` 相同。
- 在對話迴圈裡直接處理：每次呼叫開一條 TCP 連線，auth 後送一行指令、讀一行回應。連線逾時 2.5 秒、讀寫逾時 2 秒。不排進亮亮的常駐網路執行緒，因為畫動畫時那條執行緒會忙 20 到 30 秒。
- `quad.local` 由 lwIP 的 mDNS 查詢解析（ESP-IDF 預設開啟 `LWIP_DNS_SUPPORT_MDNS_QUERIES`），解析結果記下來重用。
- 亮亮 `device.env` 的 `QUAD_HOST`（預設 `quad.local`）與 `QUAD_TOKEN`（等於本 repo 的 `QUAD_CONTROL_TOKEN`）。

| 驗證 | 結果 |
|---|---|
| `quad.rs` 主機單元測試，假的四足機器人伺服器 | 3 項通過 |
| 亮亮燒錄（只寫 app 分割區，保留 NVS） | 開機正常，等待熱點 |
| 實機語音轉達 | 通過，見下節 |

### 端對端語音測試（2026-11-30）

`tools/scripts/e2e_relay.py` 用筆電喇叭播合成語音給亮亮聽（容器 `tools/audio/Dockerfile`，經主機 PulseAudio），同時讀兩台的序列埠並加上同一個時鐘的時間戳。喚醒詞用 xiaozhi-5cm 的合成正樣本，問句由 gpt-audio-1.5 產生。時間都從問句播完起算：

| 問句 | 亮亮轉錄 | 工具參數 | 轉錄 | 呼叫工具 | 四足機器人收到 | 來回 |
|---|---|---|---|---|---|---|
| 叫四足機器人往前走兩步 | 叫四組機器人往前走兩步 | forward 2 | 3.0 秒 | 6.5 秒 | 7.7 秒 | 1789 ms |
| 叫四足機器人跳舞，跳六次 | 跳自走機器人，跳舞，跳六次 | dance 6 | 1.5 秒 | 6.1 秒 | 6.2 秒 | 114 ms |
| 叫四足機器人停下來 | 報記者下來 | stop | 1.4 秒 | 4.2 秒 | 4.7 秒 | 1078 ms |
| 四足機器人現在在做什麼 | 社主機器人現在在做什麼 | status | 2.8 秒 | 7.2 秒 | 7.8 秒 | 1174 ms |

- 4 句都轉達成功。轉錄常把「四足」聽錯，模型仍選對工具與參數。主人說「往前走十步」時，模型自己拆成 6 步加 4 步（使用者實測）。
- 延遲大部分在「模型先說一句話才呼叫工具」：4 句都是先說話（`spoke_first`）。
- 來回 114 到 1789 ms 不穩定，四足機器人接受連線本身就晚了 0.1 到 1.2 秒，推測是 Wi-Fi 省電模式，尚未驗證。
- stop 送到時 12 秒的舞已經跳完約 2 秒，回 `stopping: null`。
- 第一次跑這個測試時亮亮當機（task watchdog），原因與修正見 xiaozhi-5cm 的 docs/08。
