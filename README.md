# 4quad_robot

ESP32 加 8 顆 SG90 舵機的小型四足機器人。本 repo 用 Rust 重寫韌體，目標是動作可隨時中斷、腳的位置可用逆運動學控制，並可從網頁、USB 序列、ROS 2 與遊戲手把操控。

硬體是市售的四足機器人套件：ESP32 開發板插在舵機擴充板上，每隻腳兩顆舵機，一顆在機身旁水平擺動，一顆在外側抬腿。套件附有 MicroPython 與 Arduino 範例（[AniPython/quad-mpy](https://github.com/AniPython/quad-mpy)、[AniPython/quad-arduino-wifi](https://github.com/AniPython/quad-arduino-wifi)）。MicroPython 範例執行動作時會卡住整支程式，中途停不下來。

## 進度

| 關卡 | 內容 | 狀態 |
|---|---|---|
| 盤點 | 晶片、flash、出廠韌體、供電、接腳 | 完成，見 [docs/01](docs/01-device-recon.md) |
| 亮亮轉達 | 指令介面協定、亮亮的 `quad_control` 工具（xiaozhi-5cm）、mDNS `quad.local` | 實機語音轉達通過，使用者說話與喇叭播合成語音都成功；延遲多在模型先說話，見 [docs/03](docs/03-liangliang-relay.md) |
| R0 | 鎖版 Rust 工具鏈，hello world | 完成 |
| R1 | 舵機驅動、控制迴圈、USB 與 TCP 指令介面、校正 | 完成。腳位依接線圖、機械歸零完成；mode 設定存 NVS；擴充板需接 5V 3A 以上電源；校正 trim 存 NVS 未做 |
| R2 | 控制迴圈與動作排程 | 完成：原廠步態移植、佇列、stop、速度與轉速限制、尖峰電流對策；機身架高時實機跑過 |
| R3 | 單腳逆運動學 | 模型、主機單元測試、架高上機驗證完成；爬行步態 `walk`、`walk_back` 架高驗證通過；落地 `walk` 3 個週期往前約 6 cm、走直線 |
| R4 | Wi-Fi 指令介面、控制頁、遊戲手把 | TCP 9001 指令介面完成；控制頁與遊戲手把未開始 |
| R5 | ROS 2 bridge | 未開始 |

各關內容與過關條件見 [docs/02](docs/02-rust-plan.md)，驗證項目與結果見 [docs/05](docs/05-verification.md)。

## 腳部尺寸

單腳逆運動學（R3）用。量一隻腳，四隻腳是同一套零件。長度都從轉軸中心量起，8 顆舵機在 90 度、機器人站在桌上時量。

| 代號 | 意義 | 數值 | 來源 |
|---|---|---|---|
| L1 | 水平擺動軸 → 抬腿軸 | 4 cm | 使用者量測，2026-11-30 |
| L2 | 抬腿軸 → 腳尖 | 5.5 cm | 使用者量測，2026-11-30 |
| H | 抬腿軸離桌面的高度 | 約 5.8 cm | 使用者估計為 L2 + 0.3 cm，未實測 |
| W | 左前與右前兩個水平擺動軸的距離 | 8 cm | 使用者量測，2026-11-30 |
| D | 左前與左後兩個水平擺動軸的距離 | 7 cm | 使用者量測，2026-11-30 |

抬腿時腳尖在前後方向的平面內擺動（2026-11-30 實驗）。運動學模型與各舵機正負號見 [docs/04](docs/04-kinematics.md)。

## 目錄

```
docs/                  盤點、規劃、亮亮轉達、運動學、驗證
rust/Dockerfile        鎖版 Rust for Xtensa 工具鏈（ESP-IDF v5.5.5）
rust/build.sh          在容器內編譯韌體，輸出合併映像
rust/flash.sh          在容器內燒錄
rust/firmware/         ESP32 韌體：舵機、控制迴圈、USB 與 TCP 指令介面
rust/quad-core/        步態、動作排程、指令協定，主機上跑單元測試
tools/mpytool/         鎖版 mpremote、esptool 映像
tools/mpy.sh           在容器內執行 mpremote
tools/mpy/             板上程式：暫時版指令伺服器、舵機與 PWM 測試
tools/liangliang-sim.sh  模擬亮亮送指令
tools/scripts/         序列埠錄製與判讀、Wi-Fi 設定寫入
```

所有建置、燒錄與分析都在 Docker 內執行，規則見 [AGENTS.md](AGENTS.md)。

## 授權

MIT，見 [LICENSE](LICENSE)。
