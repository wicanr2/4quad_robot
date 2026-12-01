# Rust 版韌體規劃

用 Rust 重寫四足機器人的韌體，取代板上的 Arduino 韌體。做法參考同作者的 [xiaozhi-5cm](https://github.com/wicanr2/xiaozhi-5cm)：std 加 `esp-idf-svc`、鎖版 Docker 工具鏈、分關推進、TCP 一行一個 JSON 的指令介面。

## 目標

| 項目 | 內容 |
|---|---|
| 動作排程 | 指令不阻塞，動作可隨時中斷與排隊，有 stop，可連續給速度與方向 |
| 單腳逆運動學 | 用腳尖位置下指令，步長、抬腿高度、週期可調 |
| 校正 | 逐顆舵機確認腳位，trim 存進 NVS |
| 控制介面 | 網頁（Wi-Fi）、USB 序列指令、ROS 2、遊戲手把 |

## 技術選擇

| 項目 | 選擇 | 依據 |
|---|---|---|
| 執行環境 | std，`esp-idf-svc`，target `xtensa-esp32-espidf` | esp-idf-template README 列出 ESP32 的 target；xiaozhi-5cm 在 C3 上用同一套 |
| 工具鏈 | Rust for Xtensa（[esp-rs/rust-build](https://github.com/esp-rs/rust-build)），以 `espup` 安裝，包成鎖版 Docker 映像 | ESP32 是 Xtensa 架構，stock Rust 不支援，要用 Espressif 的分支。2026-11-30 查到 rust-build 最新 `v1.100.0.0`、espup 最新 `v0.19.0` |
| ESP-IDF 版本 | v5.5.5 | esp-idf-svc CI 對 `xtensa-esp32-espidf` 測 v5.3.6 到 v6.1；選 v5 系列，避開 v6 的 picolibc 設定 |
| 舵機 PWM | LEDC，8 個通道，50 Hz | ESP32 的 LEDC 有硬體 PWM，8 顆舵機不佔 CPU |
| 燒錄 | espflash，在容器內執行 | xiaozhi-5cm 用 espflash 4.7.0 |

## 架構

```
rust/firmware/     ESP32 韌體（esp-idf-svc）
  servo.rs         LEDC 50 Hz、14 位元，8 個通道；duty 0 時舵機不出力
  control.rs       共用狀態、指令處理、50 Hz 控制迴圈；舵機逐顆接上
  console.rs       USB 指令介面（UART0）
  net.rs           Wi-Fi STA（一直重試到連上）、TCP 9001 指令介面、mDNS 廣播 quad.local
rust/quad-core/    不依賴硬體的純 Rust，主機上跑單元測試
  servo.rs         角度轉脈寬、trim、限幅
  gait.rs          原廠步態參數：正弦振盪與關鍵影格
  motion.rs        動作排程：佇列、stop、平滑過渡
  protocol.rs      指令介面 JSON 解析，錯誤訊息與暫時版相同
規劃中             單腳逆運動學（R3）、控制頁與 WebSocket（R4）、主機端 ROS 2 bridge（R5）
```

控制迴圈每 20 ms 跑一次，與舵機 PWM 週期相同。所有介面只把指令丟進佇列，由控制迴圈取用，所以指令都不阻塞，stop 在下一格就生效。

遊戲手把有兩條路：控制頁用瀏覽器的 Gamepad API 讀手把，或在主機端讀手把再轉發。前者不用多寫程式，R4 先試。

## 分關計畫

每一關都有過關條件，沒過就停下來重新評估。

| 關卡 | 內容 | 過關條件 |
|---|---|---|
| R0 工具鏈 | 鎖版 Docker 映像，編出 ESP32 的 hello world，燒錄、讀 log | 映像可重現，hello world 開機正常 |
| R1 舵機與校正 | LEDC 驅動 8 顆舵機；USB 序列指令可單獨設定一顆舵機的角度；逐顆擺動，記錄 index 與腳位；trim 存 NVS | 8 個 index 的腳位都記錄在 docs/01；8 顆都能回到 90 度 |
| R2 控制迴圈與動作排程 | quad-core 的動作排程；移植原廠步態（forward、backward、turn）；stop | 主機單元測試通過；機身架高時步態正常，stop 在 20 ms 內生效 |
| R3 逆運動學 | 量測腳的尺寸，寫單腳 IK，步長、抬腿高度可調 | 主機單元測試：IK 與正運動學來回誤差小於 1 mm；落地行走不倒 |
| R4 網路介面 | Wi-Fi、TCP 指令介面（token 認證、指令白名單）、控制頁加 WebSocket、Gamepad API | 從主機用腳本控制；手機頁面可連續控制 |
| R5 ROS 2 | 主機端 bridge node，`cmd_vel` 轉成速度指令 | `ros2 topic pub /cmd_vel` 可讓機器人走動 |

R2 起舵機要長時間出力，先解決供電（見 docs/01「供電」），否則會持續 brownout 重開機。

## 進度

### R0 工具鏈（2026-11-30 通過）

- 映像 `quad-rust:esp1.100-idf5.5.5`（`rust/Dockerfile`）：`espressif/idf:v5.5.5` 加 espup 0.19.0 安裝的 Xtensa 工具鏈 `rustc 1.100.0-nightly (1.100.0.0)`、esp-clang 22.1.4、`ldproxy 0.3.5`、`espflash 4.7.0`。
- espup 的環境檔寫到 `/opt/export-esp.sh`，`LIBCLANG_PATH` 指向 `/opt/rustup/...`，非 root 使用者讀得到。
- hello world：app 386,032 bytes（3 MB 分割區的 12%），開機正常，free heap 292,900 bytes。第一次完整編譯 2 分 45 秒。
- `quad-core` 在同一映像用 stable 工具鏈跑主機單元測試，22 項通過。

### R1 舵機與校正（進行中）

已完成：

- `servo.rs`：LEDC timer0 50 Hz、14 位元（`max_duty` 16384），8 個低速通道。
- `control.rs`：20 ms 控制迴圈，執行 quad-core 的動作排程；收到第一個動作或單顆舵機指令後，舵機每 300 ms 接上一顆，全部接上才開始動作。實測一格最長 1.5 ms。
- `console.rs`：USB 指令介面。`uart_driver_install` 加 `uart_vfs_dev_use_driver(0)` 讓 stdin 阻塞讀行。
- `net.rs`：Wi-Fi 掃描到目標才連，掃不到每 5 秒重掃；連上後開 TCP 9001。
- app 1,135,792 bytes（36%），free heap 約 196 KB。
- `tools/liangliang-sim.sh usb --dry-run` 對 Rust 韌體 10/10 通過（docs/03）。

未完成，卡在供電：只接 USB 時接到第 7 顆就 brownout；擴充板加接電源後，靜止保持與單顆轉動穩定，多顆同時轉動仍會 brownout（docs/01）。腳位依原廠接線圖，並經逐顆擺動佐證（docs/01「接腳對照」）。trim 存 NVS 還沒做。

#### LEDC 寫入造成 task watchdog（0.2.0，已修正）

8 顆舵機全部接上後，USB 指令介面不再回應，每 5 秒觸發一次 task watchdog（`IDLE0 (CPU 0)` 沒餵狗）。backtrace 用 `xtensa-esp32-elf-addr2line` 解出停在 `ledc_set_duty_and_update`（`esp_driver_ledc/src/ledc.c:1608`）。控制迴圈加量測後：

| 量測（每 2 秒） | 修正前 | 修正後 |
|---|---|---|
| 迭代次數 | 50（每次約 40 ms） | 101（每次 20 ms） |
| 單次寫 PWM 最長 | 20 到 91 ms | 0.44 ms |
| 實際睡眠 | 0 ms | 約 2000 ms |

原因：ESP32 的 LEDC 在寫新 duty 前，會在 critical section 裡空轉等上一次更新完成（ESP-IDF v5.5.5 `hal/esp32/include/hal/ledc_ll.h:486-487`，`while (conf1.duty_start)`，註解寫明只有 ESP32 需要）。更新在 PWM 週期邊界生效，50 Hz 下最多約 40 ms。控制迴圈每 20 ms 重寫 8 個通道，每次都卡在空轉，迴圈睡不到，CPU 0 上的 IDLE 與 USB 指令介面都跑不到。

修正（`servo.rs`）：duty 沒變就不寫；同一通道兩次寫入至少間隔 40 ms，舵機更新率 25 Hz（原廠 MicroPython 約 33 Hz）。排程器仍每 20 ms 推進，stop 反應時間不變。

#### 減少電流尖峰（0.3.0）

- 速度倍率：`{"cmd":"mode","speed":0.25..1}`，排程器以「真實時間 × 倍率」推進，改速度時姿勢不跳。0.9.1 起存進 NVS（見下方「設定保存」）。
- 轉速上限：每顆每秒 240 度（0.4.0 起為 `DEFAULT_SLEW_DEG_PER_S`，可用 `mode` 的 `slew` 調整）。振盪類步態最快的關節約 190 度/秒（front_back：30 度振幅、1 秒週期），不受影響。hello 的關鍵影格在 200 ms 內轉 60 度（300 度/秒），會被放慢，實測輸出最多落後目標 42 度。
- 逐顆接上的間隔由 150 ms 改為 300 ms。剛接上的舵機從垂下的角度全速轉到目標，這一步無法限速。

#### 轉速總量上限（0.4.0）

- `quad_core::motion::slew_budget`：先限每顆的轉速，再限 8 顆轉速的總和；總和超過時全部等比例縮小，關節之間的相對動作不變。
- `{"cmd":"mode","slew":30..600,"budget":60..4000}` 即時調整，單位度/秒，預設 240 與 4000（4000 等於不限制）。
- `status` 加 `slew`、`budget`、`max_lag_deg`（上次讀 status 以來，輸出落後排程目標的最大角度）。
- `tools/scripts/power_sweep.py` 掃描 budget，記錄每次動作是否 brownout、耗時與落後角度。

第一次掃描（擴充板 USB-C 接小米 USB 充電器（插座供電），速度 1.0，每格 2 次）：

| budget（度/秒） | hello | hello 落後 | turn_right | turn_right 落後 |
|---|---|---|---|---|
| 4000 | 2/2 | 41 到 42 度 | 2/2 | 0 |
| 1200 | 2/2 | 42 度 | 2/2 | 0 |
| 800 | 2/2 | 48 到 67 度 | 2/2 | 0 |
| 500 | 2/2 | 69 到 86 度 | 2/2 | 0.4 度 |
| 300 | 2/2 | 74 到 95 度 | 2/2 | 14 到 15 度 |

20 次全部完成，包含不限制的一組，這次沒辦法比較 budget 的效果。budget 為 1200 時 hello 與 turn_right 的落後角度和不限制時相同，300 到 800 才開始壓縮步態。目前沒有證據顯示降低 budget 能減少 brownout，預設維持 4000。供電狀態的影響見 docs/01「充電器停止輸出」。

#### 尖峰電流對策（0.6.0）

| 指令欄位 | 做法 | 預設 |
|---|---|---|
| `stagger` | LEDC hpoint 錯開：第 j 個通道的脈衝延後 j × 2.4 ms 開始。SG90 在收到脈衝後驅動馬達，8 個同時開始時電流疊在一起 | 關 |
| `max_moving` | `quad_core::motion::limit_moving`：每格只讓離目標最遠的 N 顆前進，其餘維持原位 | 8 |
| `disabled` | 停用的關節不輸出 PWM（duty 0），也不佔同時轉動的名額；重新啟用時照逐顆接上的流程接回 | 無 |

#### 設定保存（0.9.1）

`mode` 設過的 `speed`、`slew`、`budget`、`stagger`、`max_moving`、`disabled` 編成 9 bytes（`quad_core::settings`），存在 NVS namespace `quad`、key `mode`。開機時載入；解不出來（版本、長度、範圍不對）就用預設值。`dry_run` 不存。`{"cmd":"mode","reset":true}` 回到預設並存回。

寫 flash 會讓控制迴圈停頓。0.9.0 量測（每 10 秒一個 diag 窗格的最長單格）：

| 窗格 | max_iter_us |
|---|---|
| 沒有寫入 | 172 到 215 |
| 6 秒內寫入 12 次 | 22,129 |
| 開機（Wi-Fi 初始化，舵機尚未接上） | 91,344 |

22 ms 大約一格，動作途中寫入會讓軌跡停一格。0.9.1 起 `mode` 只標記待存並立刻回應，由控制迴圈在排程器閒置（機器人靜止，PWM 由 LEDC 硬體持續輸出）時寫入。

對照結果見 docs/01「左後水平舵機（index 4）與 brownout」：停用故障的那顆最有效。夜間每種設定約 570 個動作的比較（docs/05「V6 夜間比較」），`stagger` 與 `max_moving` 4 沒有明顯效果，預設維持關閉。

注意：`espflash save-image` 合併映像時用它內建的 2nd stage bootloader（開機 log 顯示 ESP-IDF v6.1），app 是 v5.5.5。目前開機正常，之後改用 ESP-IDF 自己編出的 bootloader。

切換 `build.sh` 的掛載路徑後，esp-idf-sys 的 CMake 建置目錄還記著舊路徑，報 `Failed to list cmake-file-api reply directory`；`cargo clean -p esp-idf-sys --release` 後正常。

## 聲控

板上沒有麥克風。可行的做法：

| 做法 | 需要的硬體 | 說明 |
|---|---|---|
| 由亮亮轉達 | 無 | xiaozhi-5cm 的亮亮已有喚醒詞與語音對話。加一個工具，讓模型把「往前走」轉成 TCP 指令送給四足機器人 |
| 加裝 I2S 麥克風 | INMP441 之類的模組，佔 3 個 GPIO | 在 ESP32 上跑關鍵詞辨識，做法同 xiaozhi-5cm 的喚醒詞。ESP32 沒有 PSRAM，記憶體夠不夠要實測 |
| 手機瀏覽器語音辨識 | 無 | 控制頁用 Web Speech API。瀏覽器通常只在 HTTPS 下開放麥克風，裝置的 HTTP 頁面能否使用要實測 |

## 待確認

- 腳的尺寸（R3 前量測）。
- 電池規格與接法。
- 擴充板舵機電源的來源。
