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
| ESP-IDF 版本 | R0 決定 | xiaozhi-5cm 在 C3 用 v6.1，Xtensa 上能否用同版要在 R0 驗證 |
| 舵機 PWM | LEDC，8 個通道，50 Hz | ESP32 的 LEDC 有硬體 PWM，8 顆舵機不佔 CPU |
| 燒錄 | espflash，在容器內執行 | xiaozhi-5cm 用 espflash 4.7.0 |

## 架構

```
firmware/        ESP32 韌體（esp-idf-svc）
  servo          LEDC 驅動，角度限幅後轉脈寬
  control        50 Hz 控制迴圈，執行 quad-core 算出的關節角度
  ctl            TCP 指令介面、USB 序列指令
  web            控制頁與 WebSocket
  wifi           AP 與 STA
quad-core/       不依賴硬體的純 Rust，主機上可跑單元測試
  joint          index、腳、關節、校正值（trim、方向、角度上下限）
  kinematics     單腳逆運動學
  gait           步態產生器：時間 → 8 個關節角度
  motion         動作排程：指令佇列、中斷、平滑過渡
host/            主機端工具，都在 Docker 內執行
  ctl            指令介面客戶端
  ros2           ROS 2 bridge node，轉發 topic 與指令介面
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
