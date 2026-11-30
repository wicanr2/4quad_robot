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
  net.rs           Wi-Fi STA（一直重試到連上）與 TCP 9001 指令介面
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
- `control.rs`：20 ms 控制迴圈，執行 quad-core 的動作排程；收到第一個動作或單顆舵機指令後，舵機每 150 ms 接上一顆，全部接上才開始動作。實測一格最長 1.5 ms。
- `console.rs`：USB 指令介面。`uart_driver_install` 加 `uart_vfs_dev_use_driver(0)` 讓 stdin 阻塞讀行。
- `net.rs`：Wi-Fi 掃描到目標才連，掃不到每 5 秒重掃；連上後開 TCP 9001。
- app 1,135,792 bytes（36%），free heap 約 196 KB。
- `tools/liangliang-sim.sh usb --dry-run` 對 Rust 韌體 10/10 通過（docs/03）。

未完成，卡在供電：實際驅動時接到第 7 顆就 brownout（docs/01）。index 與腳位的對應、trim 存 NVS 都要等供電解決。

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
