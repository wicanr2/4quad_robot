# 實機盤點

2026-11-30 以 USB 接上本機後的量測與觀察。指令都在 Docker 內執行（`tools/mpytool/Dockerfile`，mpremote 1.29.0、esptool 5.7.0、pyserial 3.5）。

## 晶片與連線

| 項目 | 值 | 來源 |
|---|---|---|
| 晶片 | ESP32-D0WD-V3，revision v3.1，雙核 240 MHz | `esptool flash-id` |
| 晶振 | 40 MHz | `esptool flash-id` |
| Flash | 4 MB，manufacturer `0x20`，device `0x4016` | `esptool flash-id` |
| Flash 電壓 | 3.3 V（由 strapping pin 決定） | `esptool flash-id` |
| PSRAM | 沒有（D0WD 晶片本身不含，板上也沒看到） | 晶片型號、照片 |
| USB 轉序列 | CH340，`1a86:7523`，`/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0` | `lsusb`、`udevadm info` |
| 開發板 | 30 pin，USB-C，EN 與 BOOT 按鍵，PWR 與 D2（GPIO2）指示燈 | 照片 |

`/dev/ttyUSB0` 屬 `dialout` 群組（GID 20）。容器用 `--device` 傳入序列埠並 `--group-add` 該 GID，見 `tools/mpy.sh`。

## 板上現有韌體

板子出貨時跑的是 Arduino 韌體，不是 MicroPython。用 mpremote 連線時回 `could not enter raw repl`，115200 鮑率只讀得到 ROM bootloader 的訊息，後面接一串 `0x00`。改用 9600 鮑率才讀到應用程式的輸出。

| 項目 | 觀察 | 來源 |
|---|---|---|
| 框架 | Arduino-ESP32，lib-builder 版本字串 `v3.3.5-1-g85c43024c` | flash 字串 |
| 序列埠 | 應用程式 9600 鮑率，ROM bootloader 115200 | `tools/scripts/serial_raw.py` |
| Wi-Fi | 開機進 AP 模式，WPA2-PSK，靜態 IP `192.168.20.192` | 序列埠輸出 |
| 控制介面 | HTTP `POST /control`，JSON `{"command": ...}` | flash 字串 |
| 指令 | `forward`、`backward`、`turn_L`、`turn_R`、`hello`、`moonwalk_L`、`dance` | flash 字串 |

指令都是整套動作，沒有控制單顆舵機的介面。

分割表（`0x8000`）：

| 名稱 | 類型 | 位址 | 大小 |
|---|---|---|---|
| otadata | data/ota | `0x00e000` | `0x002000` |
| app0 | app/ota_0 | `0x010000` | `0x140000` |
| app1 | app/ota_1 | `0x150000` | `0x140000` |
| spiffs | data/spiffs | `0x290000` | `0x170000` |

### 備份

`esptool read-flash 0 0x400000` 完整讀出 4 MB，存成 `backup/factory-flash-4MB.bin`，SHA-256 `625051343938ff81224bf7c1e031a9932b78cb4b8a61087380e02834f36a971c`。`backup/` 不進版控。要還原時，在容器內對同一序列埠執行 `esptool write-flash 0 backup/factory-flash-4MB.bin`。

## 供電

照片中只接開發板的 USB-C，擴充板的 USB-C 與 DC 插孔都空著，沒有電池。

用 9600 鮑率錄 20 秒序列埠：

| 時間（秒） | 事件 |
|---|---|
| 0.6 | 開機，啟動 AP |
| 1.8 | HTTP 伺服器啟動，緊接著 `Brownout detector was triggered`，重開機 |
| 2.2 | 第二次開機 |
| 3.4 | HTTP 伺服器啟動 |
| 3.4 到 20 | 沒有再重開 |

另一次用 115200 鮑率錄 5 秒，看到三次開機，重置原因依序是 `POWERON_RESET`、`TG1WDT_SYS_RESET`、`SW_CPU_RESET`。

Brownout 是晶片偵測到電壓過低而自行重置。推測是開機時 8 顆舵機同時動作，USB 供電撐不住，原廠教學影片 4 的主題也是供電問題。擴充板上舵機電源（V 腳）從哪裡取電還沒量。舵機要在地上走之前，先接電池。

## 改燒 MicroPython 做舵機測試

出廠韌體沒有單顆舵機的介面，所以先改燒 MicroPython，用 mpremote 直接控制 PWM。

1. 燒錄前逐區核對備份：板上 flash 各分割區的雜湊由晶片計算，除了 NVS 之外全部與備份相符。NVS 存開機時寫入的 Wi-Fi 狀態，本來就會變。以 921600 與 460800 鮑率重讀整片 flash 時，各有一次傳輸中斷，所以改用晶片端雜湊核對。
2. `ESP32_GENERIC-20241129-v1.24.1.bin` 與 micropython.org 下載的同名檔 SHA-256 相同（`21d61b52...f048`）。
3. `esptool erase-flash`，再 `write-flash -z 0x1000`。開機後 `MicroPython v1.24.1`，可用 heap 約 165 KB。

Wi-Fi：`tools/scripts/push_wifi.py` 把 `device.env` 的帳密寫成板上的 `wifi.json`，`tools/mpy/wifi_connect.py` 以 STA 模式連上手機熱點，RSSI -16 dBm。

### 逐顆擺動（`tools/mpy/servo_identify.py`）

一次只驅動一顆，第 i 顆從 90 度往 +25 度擺 i+1 次。機身架高，四腳離地，只接 USB 供電。

| 次 | 條件 | 結果 |
|---|---|---|
| 1 | 直接跳到目標角度，Wi-Fi 開著 | index 0 到 2 完成，index 3 擺動中重開機 |
| 2 | 每 15 ms 轉 1 度，Wi-Fi 關閉，擺完保持 90 度 | index 0 擺動中重開機 |

兩次的開機訊息都是 `rst:0xc (SW_CPU_RESET)`，序列埠沒有 brownout 或 panic 訊息。

### 重開機原因

| 實驗 | 結果 |
|---|---|
| 同樣的 PWM 時序輸出到沒接舵機的 GPIO（`pwm_control_test.py`） | 第 1 次 index 0 就重開；之後重跑 2 次（含建構方式不同的 `_b` 版）都完整跑完 |
| 沒接舵機的 GPIO 以 50 Hz 連續改 300 次 duty（`pwm_stress_ns.py`、`pwm_stress_u16.py`） | 都跑完 |
| mpremote 執行只印時間的迴圈 40 秒（`idle_tick.py`） | 跑完 |
| 不連 mpremote，被動錄序列埠 40 秒 | 沒有重開 |
| 指令伺服器實際驅動舵機（docs/03） | 6 個動作都在舵機起動後 0.4 到 1.3 秒內重開 |

`machine.reset_cause()` 的對應（MicroPython v1.24.1 `ports/esp32/modmachine.c`）：soft reset 後一律回 5；`ESP_RST_POWERON` 與 `ESP_RST_BROWNOUT` 都回 1。mpremote 執行前會先 soft reset，所以用 mpremote 讀到的 5 不能當證據。指令伺服器開機時自己讀，舵機觸發的重開之後讀到 1，而 ROM 印的是 `rst:0xc` 不是上電，推斷是 brownout。一次重開之後另有一次 `Guru Meditation Error: Core 0 panic'ed (StoreProhibited)`，沒有再追。

Rust 韌體（R1）確認了這個推斷：舵機以 150 ms 間隔逐顆接上、停在 90 度，機身架高，Wi-Fi 在背景每 5 秒掃描一次。接到第 7 顆（index 6）時序列埠印出 `E BOD: Brownout detector was triggered`，重開後 `esp_reset_reason()` 為 `ESP_RST_BROWNOUT`。

結論：只接 USB 時，舵機一出力就 brownout。

### 擴充板 USB-C 加接電源後（2026-11-30）

使用者在擴充板的 USB-C 另接一路電源，開發板的 USB-C 仍接主機。電源規格尚未確認。Rust 韌體 0.3.0 實測：

| 情況 | 結果 |
|---|---|
| 8 顆以 300 ms 間隔逐顆接上，停在 90 度 | 多次成功，也有一次在接上階段 brownout |
| 8 顆保持出力，一次轉 1 顆 ±20 度，連續 9 次 | 穩定 |
| 速度 0.5，forward 2 步 | 完成 |
| 速度 0.5，hello | 8 顆接上後、動作開始時 brownout |
| 速度 1.0，forward、turn_right、backward、dance | 動作開始後 0.2 到 4 秒內 brownout |

靜止保持與單顆轉動撐得住，多顆同時轉動撐不住。

左前腳重裝後再跑一次 `tools/liangliang-sim.sh usb --speed 0.5`（擴充板 USB-C 接小米 USB 充電器（插座供電），開發板 USB 接主機）：

| 動作 | 速度 | 結果 |
|---|---|---|
| hello | 0.5 | brownout |
| forward 3 步 | 0.5 | 完成，5.2 秒 |
| turn_right 2 步 | 0.5 | brownout |
| backward 1 步 | 1.0（重開後回到預設） | 完成 |
| dance，1.5 秒後 stop | 1.0 | 停妥 |
| home | 1.0 | 完成 |

同一種動作有時完成、有時 brownout，與速度沒有一致的關係。電源到底送進多少電流還沒量。對照組第 1 次的重開，發生在舵機測試重開之後不久，當時舵機訊號腳浮接，舵機可能在抖動。`tools/mpy/boot.py` 開機就把 8 個訊號腳拉低。

### 充電器停止輸出（2026-11-30）

擴充板 USB-C 接的是插座供電的小米 USB 充電器。同一套接法下，舵機的表現分成兩種狀態：

| 狀態 | 進入時機 | 結果 |
|---|---|---|
| 正常 | 充電器線重新插拔之後 | 24 個動作 23 個完成，hello 偶爾 brownout 一次，下一個動作照常 |
| 失效 | 接上電池之後（拔掉電池後仍持續） | 不論靜止與否，12 個動作全部在開始後約 0.7 秒 brownout |

`tools/scripts/power_sweep.py` 的紀錄（速度 1.0，budget 4000）：

| 時間 | 條件 | 結果 |
|---|---|---|
| 19:09 | 失效狀態，每次動作前靜止 120 秒 | 0/6 |
| 19:22 | 失效狀態，不靜止 | 0/6 |
| 19:29 | 使用者重新插拔充電器線，不靜止 | 6/6 |
| 19:30 | 每次動作前靜止 120 秒 | 3/3 |
| 19:36 | 不靜止連續 15 個 | 14/15 |

- 靜止不會讓充電器停止輸出；單次 brownout 也不會。
- 失效狀態要插拔充電器線才恢復。觸發條件只對到一次「接上電池」，推測是電池瞬間從 5V 線抽大電流，觸發充電器的過電流保護，尚未證實。
- 舵機一起動就 brownout、而且每次都在約 0.7 秒時，可當作「充電器沒在供電」的判斷依據。

### 左後水平舵機（index 4）與 brownout（2026-11-30）

| 時間點 | 觀察 |
|---|---|
| 語音轉達測試時 | 使用者發現左後腳幾乎不動 |
| 單獨擺動 index 4 兩次 | 完全沒動、沒聲音；韌體回報 `errors: 0`，PWM 有輸出 |
| 使用者檢查 D13 插座（插對、方向對），斷電重新上電 | index 4 會動了 |
| 之後所有多顆同時轉動的動作 | 幾乎都 brownout，壓低轉速總量到每秒 300 度也一樣 |

韌體 0.6.0 加了 `disabled`（停用的關節不輸出 PWM，舵機不出力）、`stagger`（8 個 PWM 錯開相位）、`max_moving`（同時轉動上限），用 `tools/scripts/power_sweep.py` 對照，每格往前走與左轉：

| 條件 | 結果 |
|---|---|
| 全部關閉 | 0/4 |
| 錯開相位 | 2/4 |
| 同時最多 4 顆 | 1/4 |
| 同時最多 2 顆 | 0/4 |
| 錯開相位加最多 2 顆 | 3/4 |
| 停用 index 4 | 4/4 |
| 交錯三輪：停用 index 4 | 6/6 |
| 交錯三輪：全部關閉 | 1/6 |

當時的結論是 index 4 耗電不正常。2026-12-01 換成 5V 3A 電源後重新啟用它，8 顆全開 5 分鐘 0 次 brownout、轉動正常（docs/05 V8、V9）。它在供電不足時讓 brownout 變多，但沒有證據顯示它本身故障，不需要更換。

在小米充電器下停用它之後，連續動作仍有 3% 到 10% 的動作 brownout，錯開相位與限制同時轉動數都沒有明顯效果（docs/05「V6 夜間比較」）。brownout 門檻是 2.43 V，供電路徑本身撐不住舵機的電流。

2026-12-01 擴充板改接 65W 充電器（5V 3A，C 對 C 的線），開發板仍接主機，20 分鐘 290 個動作 0 次 brownout（docs/05「V6 換電源」）。brownout 的主因是小米充電器供電不足。同一天使用者只接充電器、不接主機時，擴充板與開發板的燈都亮，擴充板會供電給開發板。

同一天傍晚這個 65W 充電器壞了（使用者確認）。16:44 之後同一版韌體、同一套接法開始在接上舵機時 brownout（docs/05 V19），時間點吻合。

同一天 17:2x 使用者把擴充板的線換成「單純的電源供應」（規格未記錄）：8 顆舵機靜止站立不會 brownout，但逐顆接上舵機或開始走路時約每 6 秒 brownout 一次（docs/05 V19）。舵機接上那一刻會從目前位置全速轉到目標角度（SG90 沒有回授，韌體無法先讀位置再慢慢轉），是瞬間電流最大的時候。

之後若要量電壓，機身架高、跑 `dance`（brownout 最多的動作）時量：

| 量測點 | 看什麼 |
|---|---|
| 擴充板舵機排針的 V 與 G | 動作時最低電壓；SG90 的 5V 線路掉到多少 |
| 開發板 3V3 與 GND | 是否和舵機電壓一起掉 |
| 擴充板 V 腳與開發板 5V 是否導通（斷電量） | 舵機和 ESP32 是否共用同一條 5V |

另外記下小米充電器的型號與標示輸出電流，以及擴充板 USB-C 那條線。換一個標示 3 A 以上的 5V 電源，或換條短而粗的線，各跑一段 20 分鐘的 soak 比較。腳卡住讓舵機一直全力出力，也會有同樣的結果，換之前先斷電用手輕轉這隻腳，確認轉得動。

另外試過用筆電麥克風聽各顆舵機轉動的聲音，8 顆擺動時音量只比底噪高 -0.6 到 +1.4 dB，分辨不出哪顆沒動，這個方法不可行。

### 電池（2026-11-30）

使用者手邊是單顆 3.7V 鋰電池，接在擴充板的電池接頭（紅 VCC、黑 GND）。

- 原廠說明文件：「电池充电时，充电模块与电池请务必远离易燃物，充满(蓝灯亮起)应及时切断电源」。原廠影片 4 結尾另外拿出一片 USB-C 小板，推測就是這個充電模組。
- 使用者照片中，擴充板有 USB-C、DC 插孔（標示 DC6.5-16V）與紅色 RPW 電源燈，看不到充電狀態燈或充電晶片。推測擴充板沒有充電管理電路，尚未確認。
- 如果電池接頭直接接在 5V 線路上，USB 或充電器的 5V 會不受控制地灌進鋰電池。沒有量測前，電池與 USB、充電器不同時接。量測方法：拔掉電池、接著 USB，用電錶量電池接頭兩腳；約 5V 表示兩者不能同時接。
- 接電池期間只跑了一次靜止實驗：靜止 120 秒中 brownout 一次，之後 hello 在 1.1 秒 brownout。電源條件中途改變，這筆不列入分析。使用者隨後拔掉電池。

### 原廠影片 4 的供電數字

影片中說明文字檔的內容：USB 2.0 輸出 500 mA、USB 3.0 輸出 900 mA；ESP32 開 Wi-Fi 收發時 150 到 260 mA；SG90 待機 5 到 10 mA、帶負載運轉 200 到 250 mA、卡住時 500 到 700 mA；整台以每顆 250 mA 估，約需 250 × 9 = 2250 mA。原廠的接法是機身底下裝一顆鋰電池接到擴充板的電池接頭，另配一片 USB-C 充電模組。

## 感測器

照片中開發板與擴充板上都沒有麥克風、IMU 或測距元件。

## 接腳對照

| index | 關節名稱（`quad-core` 的 `JOINT_NAMES`） | GPIO | 原廠接線圖位置（圖上方為「前」） | 原廠程式名 |
|---|---|---|---|---|
| 0 | `front_left_hip` | 12 | 左前，內側 | FRH |
| 1 | `front_right_hip` | 16 | 右前，內側 | FLH |
| 2 | `front_left_leg` | 25 | 左前，外側 | FRL |
| 3 | `front_right_leg` | 18 | 右前，外側 | FLL |
| 4 | `rear_left_hip` | 13 | 左後，內側 | BRH |
| 5 | `rear_right_hip` | 17 | 右後，內側 | BLH |
| 6 | `rear_left_leg` | 26 | 左後，外側 | BRL |
| 7 | `rear_right_leg` | 19 | 右後，外側 | BLL |

來源：原廠 MicroPython 程式 `main.py` 的 `robot.init(12, 16, 25, 18, 13, 17, 26, 19)`、`quad.py` 的 `Quad.init` 參數順序、原廠說明文件的接線圖。

- 內側是 H（hip），在機身旁做水平擺動。外側是 L（leg），負責抬腿。原廠 `quad.py` 對 H 用 `x_amp`、對 L 用 `z_amp`。
- 實機依原廠接線圖接線，腳位以接線圖為準：左上、右上、左下、右下依序是左前、右前、左後、右後（使用者 2026-11-30 確認）。原廠程式名（FRH 等）的左右與接線圖相反，不沿用。
- 實機佐證：`tools/scripts/servo_identify.py` 依 index 0 到 7 逐顆擺動，使用者從上方看、USB 口朝下，看到的順序是左上、右上、左下、右下，與接線圖相符。這次測試中 index 1 與 3 擺動時各發生 brownout，只用來確認前後與左右，沒有記錄各關節的轉動方向。
- 機械歸零（2026-11-30）：8 顆在 90 度保持出力時，左前腳約往內側偏 15 到 30 度。使用者鬆開舵盤、對準齒紋重裝 index 0 與 2 後，四隻腳在 90 度左右對稱，下足都在 90 度，trim 全為 0。
- 照片中開發板的 USB 口朝機尾，與原廠 `main.py` 開頭的註解相符。

## 原廠 MicroPython 程式

上游是 [AniPython/quad-mpy](https://github.com/AniPython/quad-mpy)（Apache-2.0），衍生自 OttoDIY。`oscillator.py` 檔頭註明振盪器演算法源自 Juan Gonzalez-Gomez 的 `Oscillator.pde`（GPL）。板上沒有跑這份程式，但步態參數可以參考。下表行號對應本機下載的 `quad-mpy-master.zip`（目錄時間 2025-03-25）。

| 檔案 | 角色 |
|---|---|
| `oscillator.py` | `Servo`：50 Hz PWM，角度轉 10-bit duty。`Oscillator`：正弦振盪 `A·sin(phase+phase0)+O`，再加 90 與 trim |
| `quad.py` | `Quad`：8 個 Oscillator。`_moveServos` 做線性插值，`_execute` 跑振盪步態，另有 15 個動作函式 |
| `robot_wifi.py` | STA 或 AP 連線，port 80 單執行緒 HTTP 伺服器 |
| `index.html` | 控制頁，按鈕 id 就是 `Quad` 的方法名 |

| 行為 | 位置 | 說明 |
|---|---|---|
| PWM 對應 | `oscillator.py:37` | duty 26 到 128（1024 為滿），脈寬約 0.51 到 2.50 ms。`test_servo180.py:27` 用 25 到 125，兩處不一致 |
| 振盪取樣週期 | `oscillator.py:73,140` | 30 ms，約 33 Hz |
| 動作全部阻塞 | `quad.py:84-89,115-118` | busy-wait 迴圈，執行中無法中斷，沒有 stop |
| HTTP 等動作跑完才回應 | `robot_wifi.py:50-61,96-100` | 動作期間不接受新請求 |
| 指令沒有白名單 | `robot_wifi.py:55` | `getattr(robot, command)` 可呼叫任何方法，網路上沒有認證 |
| 時間比較 | `quad.py:84,88,115,233` | 直接比較 `ticks_ms()`，沒用 `ticks_diff`，計數器回繞時出錯 |
| `omni_walk` 單位混用 | `quad.py:345-346` | `side=False` 時把弧度的 `_phase` 加進角度值，疑似錯誤 |
| 角度處理 | `oscillator.py:32-36` | 先 `% 360` 再截到 180，例如 -10 度會變成 180 度 |
