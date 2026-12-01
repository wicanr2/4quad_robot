# AGENTS.md

給在本 repo 工作的 AI agent（Claude Code、Codex 等）與協作者的工作守則。

## 專案目標

ESP32 加 8 顆 SG90 舵機的四足機器人，用 Rust 重寫韌體，做出不阻塞的動作排程、單腳逆運動學與校正工具，並提供網頁、USB 序列、ROS 2、遊戲手把四種控制方式。規劃見 `docs/02-rust-plan.md`。

## 已知硬體事實

| 項目 | 值 |
|---|---|
| 晶片 | ESP32-D0WD-V3 rev v3.1，4 MB flash，沒有 PSRAM |
| USB 轉序列 | CH340（`1a86:7523`），`/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0` |
| 舵機 | SG90 × 8，每腳 2 顆：H 在內側水平擺動，L 在外側抬腿 |
| 舵機 GPIO | index 0 到 7 依序為 12、16、25、18、13、17、26、19 |
| 出廠韌體 | Arduino-ESP32，序列埠 9600 鮑率，AP 模式加 HTTP `POST /control`。已備份後清除 |
| 目前韌體 | Rust R1（`rust/firmware`）。協定見 docs/03；MicroPython 暫時版 `tools/mpy/quadctl.py` 協定相同，可用官方 v1.24.1 韌體換回 |
| 感測器 | 沒有麥克風、IMU 或測距元件 |

量測方法、來源與接腳細節見 `docs/01-device-recon.md`。

- 腳位以原廠接線圖為準（使用者確認）：index 0、2 是左前的水平與抬腿關節，1、3 右前，4、6 左後，5、7 右後。名稱用 `quad-core` 的 `JOINT_NAMES`。原廠程式的 FRH、FLH 等名稱左右相反，不沿用。
- 擴充板要接 5V 3A 以上的電源。小米 USB 充電器（規格未記錄）下連續動作有 3% 到 10% brownout，65W 充電器（5V 3A，C 對 C）下 0/290（docs/05「V6 換電源」），這個充電器 2026-12-01 傍晚壞了。擴充板會供電給開發板，舵機與 ESP32 共用同一條 5V。
- 左後水平舵機（index 4）2026-11-30 在小米充電器下曾被懷疑耗電異常而停用；換成 5V 3A 電源後重新啟用，8 顆全開 5 分鐘 0 次 brownout，轉動正常（docs/05 V8、V9）。NVS 目前存的設定是 8 顆全開。
- SG90 沒有位置回授，韌體讀不到實際角度。轉動方向、有沒有轉到位只能靠人看。
- `rust/flash.sh` 燒的是 4 MB 合併映像，NVS 區段（0x9000 到 0xF000）是 0xFF，每次燒錄都會清掉 NVS：mode 設定、autorun、開機與 brownout 計數都回到預設。
- 開機自動來回用 `tools/autorun.sh` 控制（`--minutes`、`--steps`、`--pwm-ms`、`--speed`、`--keep`、`--off`、`--status`），說明在 `tools/scripts/autorun.py` 開頭；`--disabled 6,7` 可停用部分舵機。
- 燒錄途中拔線會讓 app 不完整，開機程式載入時不斷 `rst:0x3` 重開，重新燒錄即可（2026-12-01）。
- GPIO12 是 strapping pin，開機時被拉高會把 flash 電壓設成 1.8 V。目前實測 flash 電壓為 3.3 V。
- 只接 USB 供電時，舵機一起動就可能 brownout 重開機（docs/01）。沒有足夠電源前，測指令路徑用乾跑模式（`{"cmd":"mode","dry_run":true}`）。
- [HARD] 鋰電池與 USB、充電器不同時接，直到量測確認擴充板電池接頭與 5V 線路是隔開的（docs/01「電池」）。擴充板推測沒有充電管理，充電用原廠的獨立充電模組。
- ESP32 的 LEDC 每個通道在上一次 duty 更新生效前（50 Hz 下最多約 40 ms）重寫，會在 critical section 裡空轉。同一通道的寫入間隔不能短於 `servo.rs` 的 `MIN_WRITE_GAP`，否則 CPU 0 觸發 task watchdog（docs/02）。
- 板上程式重開時 mpremote 會卡住，`tools/mpy.sh` 在容器內也套 `timeout`。手打 `docker run` 存取序列埠時照做，否則容器會一直佔著序列埠。

## 原廠素材

repo 根目錄的教學影片、說明文件（docx）、`quad-mpy-master/`、`quad-mpy-master.zip`、MicroPython 韌體 `.bin` 都是原廠或第三方的檔案，列在 `.gitignore`，不進版控、不修改。原廠 MicroPython 程式的公開來源是 [AniPython/quad-mpy](https://github.com/AniPython/quad-mpy)。

## 執行環境

- 建置、燒錄、序列埠監看、分析一律在 Docker 內執行。主機只做 docker、git 控制與檔案編輯。
- 一次性容器用 `docker run --rm`，帶 `--user $(id -u):$(id -g)`、`--memory`、`--cpus`、`--pids-limit`、`--log-opt max-size=10m --log-opt max-file=3` 與外層 `timeout`。預設 `--network none`，需要網路才開。
- 序列埠以 `--device` 傳入，並 `--group-add` 裝置檔的 GID。`tools/mpy.sh` 是範例。
- 容器內工具鎖版本，映像的 Dockerfile 放 `tools/`。不在主機 Python 直接 `pip install`。
- 不碰本機共用的 docker 資源：禁止任何 `prune`、`docker rmi`、刪除別人的 container。

## 燒錄與裝置安全

- 出廠 flash 已完整備份在 `backup/factory-flash-4MB.bin`（SHA-256 見 docs/01）。`backup/` 不進版控。
- 不對 eFuse 做任何寫入（`espefuse burn_*`）。這類操作不可逆。
- 動到舵機的程式依序驗證：主機單元測試、單顆舵機、機身架高跑全部舵機、落地。
- 舵機角度進 PWM 前一律限幅。

## 機密

- Wi-Fi 密碼、控制 token 只放 `device.env`，不進版控，不寫進文件與 commit message。
- 原廠韌體的 AP 帳密不寫進 repo。
- push 前掃描暫存區，確認沒有密碼、flash 映像、原廠素材。

## Git

- 作者信箱一律 `wicanr2@gmail.com`，用 repo-local 設定。
- commit message 用繁體中文，不放 `Claude-Session:` 連結。
- push、改 repo 可見性等對外動作先回報再執行。

## 文件

- 規劃、設計、量測結果寫成 markdown 放 `docs/`，檔名加編號。
- 只記錄已驗證的事實並附來源（指令輸出、datasheet、上游 repo 路徑）。未驗證的推測標明為推測。
