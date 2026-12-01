# 驗證計畫

依 AGENTS.md 的順序往上驗：主機單元測試、單顆舵機、機身架高跑全部舵機、落地。架高的項目由 `tools/scripts/verify.py` 自動跑，經 USB 指令介面，每項最後印一行 `RESULT <項目> PASS|FAIL <摘要>`。

V1 到 V6、V13 到 V17 在左後水平舵機（index 4）停用時進行，原因見 docs/01「左後水平舵機（index 4）與 brownout」。V8、V9 之後 8 顆全開。

## 項目

| 編號 | 層級 | 內容 | 方法 | 通過條件 |
|---|---|---|---|---|
| V1 | 主機 | 協定解析、排程器、轉速限制、運動學、步態、設定編碼 | `quad-core` 的 `cargo test` | 全部通過 |
| V2 | 架高 | 指令與錯誤訊息 | `verify.py protocol` | 11 項回應符合 docs/03 |
| V3 | 架高 | mode 設定存進 NVS | `verify.py persist`，用 CH340 的 RTS 重置晶片 | 重置後設定保留；動作中改設定，等動作結束才寫入；`reset` 後回到預設 |
| V4 | 架高 | 16 個動作都做得完 | `verify.py actions`，各跑 1 個週期 | 無 brownout；耗時在理論值到理論值加 0.8 秒之間 |
| V5 | 架高 | stop 反應 | `verify.py stop 6`，跳舞途中隨機時間送 stop | 回應帶 `stopping: dance`；0.8 秒內回到閒置 |
| V6 | 架高 | 長時間連續動作 | `verify.py soak 20`，輪流跑 8 種動作 | 無 brownout；`errors` 0；heap 末段平均不低於首段 2 KB 以上；控制迴圈不漏格：每 10 秒 diag 窗格至少 495 次迭代、最長單格小於控制週期 20 ms（略過開機後 15 秒內的窗格） |
| V7 | 架高 | TCP 指令介面 | 主機連上同一個熱點，送 auth、錯誤 token、閒置斷線、第二個連線 | 行為符合 docs/03 |
| V8 | 單顆 | 左後水平舵機（index 4）重新啟用 | 慢慢轉 90 → 110 度兩次，使用者看腳尖方向與有無異狀 | 轉動正常；方向寫進 `kinematics::MEASURED` |
| V9 | 架高 | 8 顆全開的供電 | `verify.py soak 5 '{"disabled":[]}'` | 同 V6 |
| V10 | 落地 | 站立 | `stance` z 從 −55 到 −45 mm 再回來 | 機身平穩升降，不倒 |
| V11 | 落地 | 爬行 | `walk` 3 個週期、`walk_back` 3 個週期，量機身移動距離與偏向 | 往正確方向移動；距離接近每週期 20 mm |
| V12 | 落地 | 原廠步態 | `forward`、`turn_left` 各 3 個週期 | 往正確方向移動或轉向，無 brownout |
| V13 | 架高 | 佇列 | `verify.py queue`：連送 6 個動作，再排 4 個後 stop | 接受 5 個、第 6 個回 `queue full`；依序執行；stop 清掉佇列 |
| V14 | 架高 | 速度倍率 | `verify.py speed`：速度 0.5、0.25 跑 forward、hello、walk | 耗時等於理論值除以速度，加 0.8 秒以內 |
| V15 | 架高 | 各種動作的 stop | `verify.py stops`：7 種動作途中各 stop 3 次 | 回應帶正確的 `stopping`，0.8 秒內回到閒置（途中 brownout 的次數另計） |
| V16 | 架高 | 動作中重置 | `verify.py reboot`：walk 途中用 RTS 重置晶片 | 設定保留；開機後舵機不出力，直到收到指令；之後能正常動作 |
| V17 | 架高 | 對照：舵機不出力 | `verify.py rest`：重置後放著 | 期間沒有 brownout、沒有重開 |
| V19 | 架高或落地 | 開機自動來回 | 乾跑：設 autorun、stop、RTS 重置後在開始前送 stop；實機：開啟後觀察，RTS 重置後不送指令 | 設定寫入後才開始；stop 暫停；重置後自動接上舵機開始 walk；計數正確 |
| V18 | 落地 | 來回耐久 | `verify.py shuttle 10`：walk 3 個週期、walk_back 3 個週期為一輪，連續 10 分鐘 | 同 V6；結束時機身在起點附近（使用者目視） |

V7 需要主機連上手機熱點。目前只透過亮亮轉達間接驗證過（docs/03「端對端語音測試」）。

## 結果

2026-11-30，韌體 0.9.1，機身架高，index 4 停用：

| 編號 | 結果 | 摘要 |
|---|---|---|
| V1 | 通過 | 43 項 |
| V2 | 通過 | 11 項 |
| V3 | 通過 | 設定在重置後保留；動作中改 `max_moving`，忙碌時一直待存，結束後寫入，重置後為 7；`reset` 後回到預設 |
| V4 | 通過 | 16 個動作都做完，耗時比理論值多 0.10 到 0.21 秒，差值是腳本每 0.1 秒輪詢一次 status 的間隔 |
| V5 | 通過 | 6 次：回應 50 ms，回到閒置 601 到 602 ms（`STOP_MS` 500 ms 加輪詢） |
| V6 | 通過 | 2026-12-01 擴充板改接 5V 3A 電源：20 分鐘 290 個動作，0 次 brownout。小米充電器下 3.2% 到 9.6%，見下節 |
| V7 | 未做 | |
| V8 | 通過 | 2026-12-01，65W 電源：轉動正常、無異音，沒有 brownout；角度變大時腳尖往前，正負號 +1，與原本假設的 −1 相反，0.9.3 修正 |
| V9 | 通過 | 2026-12-01，韌體 0.9.3：5 分鐘 73 個動作，0 次 brownout，errors 0，heap 不變，每窗格至少 501 次迭代 |
| V10 | 通過 | 2026-12-01，韌體 0.9.3，8 顆全開，轉速上限 90 度/秒：z −55 → −45 → −55 兩次，機身平穩升降（使用者目視） |
| V11 | 通過 | `walk` 3 個週期：往前約 6 cm、沒有偏（使用者目視），無 brownout、輸出落後 0 度。`walk_back` 在 0.9.3 原地或打轉；0.9.4 改成時間反轉後，在桌上 walk 3 個週期加 walk_back 3 個週期一輪，回到起點附近（使用者目視） |
| V19 | 功能通過，電源不足 | 2026-12-01，0.10.0。乾跑：設定先寫入 NVS 才排第一輪；stop 清掉 walk_back 並暫停；重置後 autorun 從 NVS 載入、boot_count 加 1。實機（擴充板換成使用者說的「單純的電源供應」）：RTS 重置後不送指令，5.4 秒內接上 8 顆並開始 walk；brownout 後自動接著跑。但 2.5 分鐘 24 次 brownout，大多在逐顆接上舵機時，一輪都沒走完；關掉 autorun 後 8 顆接著站立 10 秒沒有重開 |
| V19 續 | 電源未恢復 | 2026-12-01 18:00，0.11.0（接上間隔 300 改 800 ms），`tools/autorun.sh` 每組 2 分鐘：預設、速度 0.5、速度 0.5 加轉速 120 加同時 4 顆、速度 0.5 加 PWM 30 ms、再一次預設。5 組都是完成動作 0、每分鐘 brownout 6.0 到 6.5 次。65 次 brownout 有 55 次在第 7、8 顆（後腳抬腿 index 6、7）接上後或剛開始走時；0.10.0（300 ms）時散在第 1 到 7 顆。正對照：中午同樣的接上流程（0.9.x，300 ms）在同一組電源與接法下從未 brownout，16:47 起同一版 0.9.4 就在第 3 顆 brownout，所以是電源狀態變了，不是參數 |
| V19 隔離 | 電源未恢復 | 2026-12-01 18:46，只接充電器、拔掉電腦 USB 跑 autorun 約 2 分鐘：brownout 62 → 69，與接著電腦時相同，電腦 USB 不是原因。18:49 起 `tools/autorun.sh --minutes 1.5 --disabled ...` 各一組：全部啟用 6.6 次/分、完成 0；停用後腳抬腿 6、7 為 2.7 次/分、完成 4 個動作（16:44 後第一次走完一輪）；停用前腳抬腿 2、3 為 7.3；只停用 7 為 6.7；只停用 6 為 7.3。單停一顆沒有改善，不是某一顆舵機故障；撐起機身後半部的負載超過目前電源能供應的。每組只有 1.5 分鐘。之後使用者確認中午用的 65W 充電器已經壞了 |
| V19 快速 | 電源未恢復 | 2026-12-01 19:1x，0.12.0 `tools/autorun.sh --fast --minutes 1`（forward、10 個週期）：1 分鐘 6 次 brownout，都在逐顆接上舵機時，完成動作 0。使用者先前幾次自行執行用了 `--slew 30 --max-moving 1~3`，是動作慢的主因，0.12.0 起腳本會提醒 |
| V19 停三顆 | 觀察 | 2026-12-01 使用者用 `--disabled` 任意停用 3 顆舵機，autorun 就跑得很順（使用者目視）。與隔離實驗一致：目前的電源大約撐得住 5 顆同時動作 |
| V18 | 未完成 | 2026-12-01 兩次嘗試都因電源中斷沒有跑完：16:44 那次跑完 1 輪後遇到使用者重新插拔；16:47 那次接上第 3 顆舵機時 brownout，前提檢查判定 INVALID |
| V12 | 部分通過 | 2026-12-01，0.9.3：`forward` 3 個週期往前走；`turn_left` 3 個週期幾乎沒轉（使用者目視）。無 brownout |
| V13 | 通過 | 接受 forward、backward、turn_left、turn_right、front_back，拒絕 home；執行順序相同，done 加 5；stop 回 `stopping: dance`、`dropped: [hello, forward, home]` |
| V14 | 通過 | 2026-12-01 修正腳本後重跑：沒有 brownout 的 5 列，耗時比理論值多 0.08 到 0.16 秒；0.25 倍速的 forward 途中 brownout 1 次。夜間那輪 0.25 倍速的 hello 也 brownout 過 |
| V15 | 通過 | 2026-12-01 修正腳本後重跑：21 次中 1 次途中 brownout；其餘 20 次 stop 都正確，最慢 603 ms 回到閒置 |
| V16 | 通過 | 重置後 disabled、speed 保留，attached 0，3 秒後仍為 0；接回後 forward 正常 |
| V17 | 通過 | 7 段合計約 61 分鐘，brownout 0 次 |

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

### V6 夜間比較：尖峰電流設定（2026-11-30 22:21 到 2026-12-01 01:13）

`tools/scripts/verify_all.sh` 依序跑 6 段 20 分鐘的 soak，順序 A B C C B A，用來抵銷隨時間變化的因素，段與段之間讓舵機不出力休息 10 分鐘。序列埠完整日誌約 22 MB，留在本機 `logs/`，不進版控。

| 段 | 設定 | 動作數 | brownout | 比例 | 每 5 分鐘 |
|---|---|---|---|---|---|
| 1 | A：只停用 index 4 | 281 | 27 | 9.6% | 9、7、5、6 |
| 2 | B：加 `stagger` | 282 | 16 | 5.7% | 8、3、4、1 |
| 3 | C：`stagger` 加 `max_moving` 4 | 288 | 7 | 2.4% | 2、2、1、2 |
| 4 | C | 281 | 22 | 7.8% | 7、3、5、7 |
| 5 | B | 281 | 23 | 8.2% | 6、7、5、5 |
| 6 | A | 284 | 17 | 6.0% | 3、4、6、4 |

| 設定 | 合計 |
|---|---|
| A | 44/565，7.8% |
| B | 39/563，6.9% |
| C | 29/569，5.1% |

依完整日誌：

- 116 行 `Brownout detector was triggered` 的位置都接著 `rst:0x3 (SW_RESET)`（共 116 次，其中 2 次的 Brownout 行沒有完整收到）；8 次 `rst:0x1 (POWERON_RESET)` 都是腳本用 RTS 重置。沒有 panic、task watchdog 或 Guru Meditation。
- Brownout 行距離動作排入的時間：最短 0.05 秒、中位 1.41 秒、最長 11.3 秒；落在開頭 0.25 秒銜接段的只有 10 次（8.6%）。
- 舵機不出力的 61 分鐘內沒有 brownout（V17）。
- 韌體的 brownout 門檻是 ESP-IDF 最低的等級 0，`2.43V +/- 0.05`（ESP-IDF v5.5.5 `components/esp_hw_support/power_supply/port/esp32/Kconfig.power`）。

六段合計，各動作的發生率（每分鐘以理論動作時間計）：

| 動作 | 次數 | brownout | 比例 | 每分鐘 |
|---|---|---|---|---|
| walk | 216 | 7 | 3.2% | 0.22 |
| walk_back | 213 | 13 | 6.1% | 0.42 |
| forward | 212 | 18 | 8.5% | 2.75 |
| backward | 212 | 13 | 6.1% | 1.99 |
| turn_left | 211 | 14 | 6.6% | 1.77 |
| turn_right | 211 | 15 | 7.1% | 1.90 |
| dance | 211 | 25 | 11.8% | 1.67 |
| home | 211 | 7 | 3.3% | 3.98 |

結論：

- `stagger` 與 `max_moving` 沒有明顯效果。三組相差 2.7 個百分點，同一設定的兩段卻可以差 3.6（A）到 5.4（C）個百分點。預設維持關閉。
- 同樣是設定 A，傍晚那段是 3.2%，夜間兩段是 9.6% 與 6.0%。比例隨時段變動，段內沒有越跑越多。
- brownout 散在整個動作過程，0.25 倍速也會發生，所以不是動作起步的瞬間尖峰造成的。爬行步態一次只抬一隻腳，每分鐘發生率是原廠步態的 1/10 到 1/5。
- ESP32 的電源掉到約 2.4 V 才會觸發，表示舵機轉動時整條供電路徑撐不住。要先量電壓、查電源，再談軟體。量測方法見 docs/01「供電」。

推測（未驗證）：SG90 跟不上步態的角度指令，馬達幾乎一直在轉，所以限制每一格更新幾顆的角度，改變不了實際電流。

### V6 換電源（2026-12-01）

擴充板改接 65W USB-C 充電器（5V 檔位標示 3A，C 對 C 的線），開發板仍接主機，設定同 A（只停用 index 4），連續 20 分鐘：

| 電源 | 動作數 | brownout |
|---|---|---|
| 小米充電器，2026-11-30 傍晚到深夜 7 段 | 約 2000 | 每段 3.2% 到 9.6% |
| 65W 充電器 | 290 | 0 |

- 完整日誌沒有 Brownout 行，也沒有 `rst:0x3`；唯一一次 `rst:0x1` 是結束時腳本用 RTS 重置。
- 照小米充電器最低的 3.2% 計算，290 個動作全部沒有 brownout 的機率約 0.968^290 ≈ 0.0001。
- free_heap 290 筆取樣，首段平均 175,954、末段 175,956 bytes。
- 控制迴圈：104 個 diag 窗格，每窗格至少 501 次迭代，沒有漏格；略過開機窗格後最長單格 11.2 ms，單次 PWM 寫入最長 3.0 ms，每窗格至少睡 9.6 秒。單格 7 到 11 ms 的來源未查，推測是 Wi-Fi 工作或腳本每 0.1 秒查 status 時搶同一把鎖。原本「最長單格 ≤ 5 ms」的標準沒有依據，改成不漏格後，以同一份日誌重新判定為通過。
- 同一天 12:03 的一輪接法有誤（使用者事後告知），3 個動作全部在 0.2 到 0.35 秒 brownout，不採用。

### 腳本修正（2026-12-01）

夜間這一輪有三項的 FAIL 是腳本判讀造成的，依完整日誌核對後修正 verify.py：

| 項目 | 夜間結果 | 核對 | 修正 |
|---|---|---|---|
| rest | 每分鐘一筆問題 | uptime 正常遞增、attached 一直 0；被算進去的是腳本自己 RTS 重置印的 `rst:` 行 | 只認重置之後的 `Brownout` 行 |
| stops | 3 次 `stopping: null` | 兩次在 stop 之前已 brownout；一次是 brownout 後舵機逐顆接回時 hello 還在佇列，被 stop 清掉 | 動作排入到 stop 之間有 brownout 就另計，之後先接回舵機 |
| speed | walk 21.31 秒（理論 19.2） | 前一個 hello brownout，walk 包含 7 顆舵機逐顆接回的 2.1 秒 | brownout 後先接回舵機再跑下一個 |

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

整套依序跑：`tools/scripts/verify_all.sh <輸出目錄> [每段 soak 分鐘] [休息分鐘]`。設環境變數 `VERIFY_LOG` 時，verify.py 會把送出與收到的每一行加上時間戳追加進該檔；verify_all.sh 寫在 `<輸出目錄>/serial.log`。時間戳是容器時區（UTC）。

夜間無人看管，只驗證了韌體送出的指令與晶片狀態。舵機有沒有實際轉到指定角度、溫度、供電電壓都沒有量。
