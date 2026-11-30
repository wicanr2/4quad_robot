# 4quad_robot

ESP32 加 8 顆 SG90 舵機的小型四足機器人。本 repo 用 Rust 重寫韌體，目標是動作可隨時中斷、腳的位置可用逆運動學控制，並可從網頁、USB 序列、ROS 2 與遊戲手把操控。

硬體是市售的四足機器人套件：ESP32 開發板插在舵機擴充板上，每隻腳兩顆舵機，一顆在機身旁水平擺動，一顆在外側抬腿。套件附有 MicroPython 與 Arduino 範例（[AniPython/quad-mpy](https://github.com/AniPython/quad-mpy)、[AniPython/quad-arduino-wifi](https://github.com/AniPython/quad-arduino-wifi)）。MicroPython 範例執行動作時會卡住整支程式，中途停不下來。

## 進度

| 關卡 | 內容 | 狀態 |
|---|---|---|
| 盤點 | 晶片、flash、出廠韌體、供電、接腳 | 完成，見 [docs/01](docs/01-device-recon.md) |
| R0 | 鎖版 Rust 工具鏈，hello world | 未開始 |
| R1 | 舵機驅動與校正 | 未開始 |
| R2 | 控制迴圈與動作排程 | 未開始 |
| R3 | 單腳逆運動學 | 未開始 |
| R4 | Wi-Fi 指令介面、控制頁、遊戲手把 | 未開始 |
| R5 | ROS 2 bridge | 未開始 |

各關內容與過關條件見 [docs/02](docs/02-rust-plan.md)。

## 目錄

```
docs/                盤點與規劃
tools/mpytool/       鎖版 mpremote、esptool 映像
tools/mpy.sh         在容器內執行 mpremote
tools/scripts/       序列埠錄製與判讀
```

所有建置、燒錄與分析都在 Docker 內執行，規則見 [AGENTS.md](AGENTS.md)。

## 授權

MIT，見 [LICENSE](LICENSE)。
