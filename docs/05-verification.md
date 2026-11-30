# 驗證計畫

依 AGENTS.md 的順序往上驗：主機單元測試、單顆舵機、機身架高跑全部舵機、落地。架高的項目由 `tools/scripts/verify.py` 自動跑，經 USB 指令介面，每項最後印一行 `RESULT <項目> PASS|FAIL <摘要>`。

驗證期間停用左後水平舵機（index 4），原因見 docs/01「左後水平舵機（index 4）異常」。

## 項目

| 編號 | 層級 | 內容 | 方法 | 通過條件 |
|---|---|---|---|---|
| V1 | 主機 | 協定解析、排程器、轉速限制、運動學、步態、設定編碼 | `quad-core` 的 `cargo test` | 全部通過 |
| V2 | 架高 | 指令與錯誤訊息 | `verify.py protocol` | 11 項回應符合 docs/03 |
| V3 | 架高 | mode 設定存進 NVS | `verify.py persist`，用 CH340 的 RTS 重置晶片 | 重置後設定保留；動作中改設定，等動作結束才寫入；`reset` 後回到預設 |
| V4 | 架高 | 16 個動作都做得完 | `verify.py actions`，各跑 1 個週期 | 無 brownout；耗時在理論值到理論值加 0.8 秒之間 |
| V5 | 架高 | stop 反應 | `verify.py stop 6`，跳舞途中隨機時間送 stop | 回應帶 `stopping: dance`；0.8 秒內回到閒置 |
| V6 | 架高 | 長時間連續動作 | `verify.py soak 20`，輪流跑 8 種動作 | 無 brownout；`errors` 0；heap 末段平均不低於首段 2 KB 以上；每 10 秒 diag 的最長單格 ≤ 5 ms（略過開機後 15 秒內的窗格） |
| V7 | 架高 | TCP 指令介面 | 主機連上同一個熱點，送 auth、錯誤 token、閒置斷線、第二個連線 | 行為符合 docs/03 |
| V8 | 單顆 | 新的左後水平舵機 | 換上後慢慢轉 90 → 110 度，使用者看腳尖方向 | 腳尖往後，符合 `kinematics::MEASURED` 的假設 −1 |
| V9 | 架高 | 8 顆全開的供電 | `power_sweep.py`，往前走與左轉各 4 次 | 全部完成，無 brownout |
| V10 | 落地 | 站立 | `stance` z 從 −55 到 −45 mm 再回來 | 機身平穩升降，不倒 |
| V11 | 落地 | 爬行 | `walk` 3 個週期、`walk_back` 3 個週期，量機身移動距離與偏向 | 往正確方向移動；距離接近每週期 20 mm |
| V12 | 落地 | 原廠步態 | `forward`、`turn_left` 各 3 個週期 | 往正確方向移動或轉向，無 brownout |

V7 需要主機連上手機熱點。目前只透過亮亮轉達間接驗證過（docs/03「端對端語音測試」）。V8 到 V12 要先換掉 index 4。

## 結果

2026-11-30，韌體 0.9.1，機身架高，index 4 停用：

| 編號 | 結果 | 摘要 |
|---|---|---|
| V1 | 通過 | 43 項 |
| V2 | 通過 | 11 項 |
| V3 | 通過 | 設定在重置後保留；動作中改 `max_moving`，忙碌時一直待存，結束後寫入，重置後為 7；`reset` 後回到預設 |
| V4 | 通過 | 16 個動作都做完，耗時比理論值多 0.10 到 0.21 秒，差值是腳本每 0.1 秒輪詢一次 status 的間隔 |
| V5 | 通過 | 6 次：回應 50 ms，回到閒置 601 到 602 ms（`STOP_MS` 500 ms 加輪詢） |
| V6 | 不通過 | 20 分鐘 285 個動作，9 次 brownout（3.2%），見下節 |
| V7 到 V12 | 未做 | |

### V6 第一次長時間測試

index 4 停用、其他設定為預設，連續 20 分鐘輪流跑 walk、walk_back、forward、backward、turn_left、turn_right、dance（各 2 個週期）與 home：

| 項目 | 結果 |
|---|---|
| 動作數 | 285，完成 276 |
| brownout | 9 次，發生在第 189、390、569、726、771、869、1011、1091、1136 秒；動作分別是 turn_left、backward、dance、forward、dance、turn_right、walk、forward、dance |
| errors | 0 |
| free_heap | 每 8 個動作取樣，穩定在 175.6 到 175.9 KB；另有 3 筆約 190.3 KB，都在 brownout 重開之後 |

- brownout 的判定依據是 status 的 uptime 變小，或序列埠出現 `Brownout`、`rst:` 行。這一輪沒有存序列埠完整日誌，沒有逐筆核對 reset 原因。
- 前 570 秒 3 次、後 600 秒 6 次，看起來越跑越頻繁，可能和舵機或電源發熱有關，尚未驗證。
- 停用 index 4 之後 brownout 從幾乎每次降到約 3%，但沒有消失。docs/01 的「停用 index 4，10/10」樣本太小。
- heap 以上表的取樣為準。腳本這一輪的 heap 判定（取樣沒有執行）與 diag 最長單格（含重開機時 Wi-Fi 初始化的窗格，最高 92 ms）不採用，verify.py 已修正。

### V3 的寫入停頓

V3 第一次在 0.9.0 跑時，量到寫 NVS 會讓控制迴圈停頓約 22 ms，0.9.1 改成閒置時才寫，見 docs/02「設定保存」。

## 執行方式

在 repo 根目錄：

```sh
DEV=$(readlink -f /dev/serial/by-id/usb-1a86_USB_Serial-if00-port0)
timeout 1500 docker run --rm --network none --user $(id -u):$(id -g) \
  --group-add $(stat -c %g $DEV) --device $DEV:/dev/ttyQUAD -e HOME=/tmp \
  --memory 256m --cpus 1 --pids-limit 32 --log-opt max-size=10m --log-opt max-file=3 \
  -v "$PWD/tools":/tools:ro quad-mpytool:1.29.0 \
  timeout 1450 python -I -u /tools/scripts/verify.py /dev/ttyQUAD actions
```

`persist` 跑完會把設定存回「停用 index 4」。換好舵機後用 `{"cmd":"mode","disabled":[]}` 解除。
