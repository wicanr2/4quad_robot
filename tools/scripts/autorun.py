"""控制四足機器人的開機自動來回（autorun，韌體 0.11.0 起）。由 tools/autorun.sh 在容器內執行。

autorun：開機 3 秒後逐顆接上舵機，重複往前 N 個週期、往後 N 個週期；設定存 NVS，brownout 重開後自動接著跑。
步態 walk（爬行，週期 4 秒）或 forward（原廠 forward、backward，週期 0.8 秒，韌體 0.12.0 起）。

用法: autorun.py <序列埠> [選項]
  --minutes M      跑 M 分鐘後關掉 autorun（預設 10）；0 表示一直跑到按 Ctrl-C
  --gait G         walk 或 forward（預設 walk）
  --fast           快速組合：forward、10 個週期、速度 1、轉速 240、8 顆、PWM 20 ms；另外給的參數優先
  --steps N        每一輪往前、往後各幾個週期，1 到 10（預設 3）
  --pwm-ms P       PWM 週期 10 到 40 ms（預設 20，SG90 標稱值；其他值是實驗用）
  --speed S        動作速度倍率 0.25 到 1（預設 1）
  --slew D         每顆舵機轉速上限 30 到 600 度/秒（預設 240）
  --max-moving K   同時轉動的舵機上限 1 到 8（預設 8）
  --stagger        8 顆的 PWM 脈衝錯開開始時間（相鄰 2.4 ms），分散舵機同時起動的電流
  --max-driven K    同一時間最多 K 顆有 PWM，1 到 8（預設 8 表示不啟用）。小於 8 時動態輪流：
                   每 120 ms 挑「還要轉最多、停最久」的 K 顆出力，其餘暫時不出力（韌體 0.14.0 起）
  --interleave     左右兩組各 4 顆，脈衝錯開半個 PWM 週期，同一時間只驅動 4 顆（韌體 0.13.0 起）
  --disabled LIST  停用的舵機 index，逗號分隔，例如 6,7；寫 none 表示全部啟用；不給就沿用 NVS 裡的設定
  --keep           設定好就離開，autorun 留著繼續跑（不接電腦也會跑）
  --off            關掉 autorun 後離開
  --status         只印目前狀態
  --log FILE       送出與收到的每一行加時間戳追加到 FILE

監看時每 10 秒印一行；結束時印 `SUMMARY {...}`：完成的動作數、期間開機與 brownout 次數（NVS 計數的差）。
"""
import argparse
import json
import sys
import time

import serial

p = argparse.ArgumentParser()
p.add_argument("port")
p.add_argument("--minutes", type=float, default=10)
p.add_argument("--gait", choices=["walk", "forward"])
p.add_argument("--fast", action="store_true")
p.add_argument("--steps", type=int)
p.add_argument("--pwm-ms", type=int)
p.add_argument("--speed", type=float)
p.add_argument("--slew", type=float)
p.add_argument("--max-moving", type=int)
p.add_argument("--stagger", action="store_true")
p.add_argument("--interleave", action="store_true")
p.add_argument("--max-driven", type=int, default=8)
p.add_argument("--disabled")
p.add_argument("--keep", action="store_true")
p.add_argument("--off", action="store_true")
p.add_argument("--status", action="store_true")
p.add_argument("--log")
a = p.parse_args()
# 沒給的參數用預設值；--fast 換成快速組合
defaults = {"gait": "walk", "steps": 3, "pwm_ms": 20, "speed": 1.0, "slew": 240.0, "max_moving": 8}
if a.fast:
    defaults.update(gait="forward", steps=10)
for k, v in defaults.items():
    if getattr(a, k) is None:
        setattr(a, k, v)

if not 1 <= a.steps <= 10 or not 10 <= a.pwm_ms <= 40:
    sys.exit("--steps 要 1 到 10，--pwm-ms 要 10 到 40")

s = serial.Serial(a.port, 115200, timeout=0.02)
log = open(a.log, "a", encoding="utf-8") if a.log else None
T0 = time.time()
seq = [0]


def note(direction, line):
    if log:
        log.write("%s %8.2f %s %s\n" % (time.strftime("%H:%M:%S"), time.time() - T0, direction, line))
        log.flush()


def req(obj, wait=1.0):
    seq[0] += 1
    obj = dict(obj, id=seq[0])
    note(">", json.dumps(obj))
    s.write((json.dumps(obj) + "\n").encode())
    end = time.time() + wait
    buf = b""
    while time.time() < end:
        buf += s.read(4096)
        *lines, buf = buf.split(b"\n")
        for raw in lines:
            line = raw.decode("utf-8", "replace").strip()
            if not line:
                continue
            note("<", line)
            if line.startswith("{"):
                try:
                    r = json.loads(line)
                except ValueError:
                    continue
                if r.get("id") == seq[0]:
                    return r
    return None


def status():
    # brownout 重開時要 1 到 2 秒才回應
    for _ in range(8):
        r = req({"cmd": "status"}, 0.5)
        if r:
            return r
    return None


def turn_off():
    for _ in range(30):
        req({"cmd": "stop"}, 0.3)
        req({"cmd": "mode", "autorun": False}, 0.3)
        st = status()
        if st and st["autorun"] is False and not st["persist_pending"]:
            return st
    return None


t_start = time.time()
base = None
done_total, last_done, last_up = 0, 0, 0

FIELDS = ("autorun", "autorun_gait", "autorun_steps", "max_driven", "pwm_ms", "speed", "slew", "max_moving", "attached", "current",
          "uptime_ms", "boot_count", "brownout_count", "reset_reason", "fw")

try:
    st0 = status()
    if st0 is None:
        sys.exit("讀不到狀態，確認板子有電、序列埠正確")
    if "max_driven" not in st0:
        sys.exit("韌體 %s 沒有 max_driven，要 0.14.0 以上（rust/flash.sh 燒錄）" % st0.get("fw"))
    if a.status:
        print(json.dumps({k: st0.get(k) for k in FIELDS}, ensure_ascii=False))
        sys.exit(0)
    if a.off:
        st = turn_off()
        print("autorun 已關閉" if st else "30 次內沒有關掉，再試一次")
        sys.exit(0 if st else 1)

    mode = {"cmd": "mode", "dry_run": False, "autorun": True, "autorun_gait": a.gait, "autorun_steps": a.steps,
            "pwm_ms": a.pwm_ms, "speed": a.speed, "slew": a.slew, "max_moving": a.max_moving, "stagger": a.stagger,
            "interleave": a.interleave, "max_driven": a.max_driven}
    if a.disabled is not None:
        mode["disabled"] = [] if a.disabled == "none" else [int(x) for x in a.disabled.split(",") if x.strip()]
    r = req(mode)
    if not r or not r.get("ok"):
        sys.exit("設定被拒絕：%s" % r)
    print("autorun 開啟：步態 %s，每輪往前、往後各 %d 個週期，PWM %d ms，速度 %.2f，轉速上限 %.0f 度/秒，同時最多 %d 顆，錯開相位 %s，左右交錯 %s，同時出力最多 %d 顆，停用 %s"
          % (a.gait, a.steps, a.pwm_ms, a.speed, a.slew, a.max_moving, "開" if a.stagger else "關",
             "開" if a.interleave else "關", a.max_driven, r.get("disabled")), flush=True)
    if a.slew < 120 or a.max_moving < 8:
        print("提醒：轉速上限低於 120 或同時轉動少於 8 顆時，步態跟不上設計的角度，會明顯變慢、變形", flush=True)
    # 等設定寫進 NVS（韌體在寫入前不會開始，避免第一輪中途重開就沒存到）
    for _ in range(40):
        st = status()
        if st and not st["persist_pending"]:
            break
        time.sleep(0.25)
    if a.keep:
        print("--keep：autorun 留著繼續跑。關掉用 tools/autorun.sh --off")
        sys.exit(0)

    base = st or st0
    boots0, bo0 = base["boot_count"], base["brownout_count"]
    last_done, last_up = base["done"], base["uptime_ms"]
    t_end = None if a.minutes <= 0 else time.time() + a.minutes * 60
    t_start = time.time()
    next_print = t_start
    while t_end is None or time.time() < t_end:
        st = status()
        if st:
            if st["uptime_ms"] < last_up:  # 重開過，上一段的 done 計入
                done_total += last_done
                last_done = 0
            last_done, last_up = st["done"], st["uptime_ms"]
            if time.time() >= next_print:
                print("%6.0f 秒 完成動作 %d，開機 +%d，brownout +%d，目前 %s，舵機 %d 顆" % (
                    time.time() - t_start, done_total + last_done, st["boot_count"] - boots0,
                    st["brownout_count"] - bo0, st["current"], st["attached"]), flush=True)
                next_print += 10
        time.sleep(0.5)
except KeyboardInterrupt:
    print("\n收到 Ctrl-C", flush=True)
except serial.SerialException as e:
    sys.exit("序列埠中斷：%s" % e)

minutes = (time.time() - t_start) / 60
end = turn_off()
if end is None:
    sys.exit("autorun 沒有關掉，請再執行 tools/autorun.sh --off")
if base is None:
    sys.exit("autorun 已關閉（還沒開始監看就中止）")
# 關掉時沒有再重開，就用最後讀到的 done；重開過則上一段已計入
total = done_total + (end["done"] if end["uptime_ms"] >= last_up else last_done)
boots0, bo0 = base["boot_count"], base["brownout_count"]
summary = {"minutes": round(minutes, 2), "max_driven": a.max_driven, "gait": a.gait, "stagger": a.stagger, "interleave": a.interleave, "disabled": end.get("disabled"), "steps": a.steps, "pwm_ms": a.pwm_ms, "speed": a.speed, "slew": a.slew,
           "max_moving": a.max_moving, "actions_done": total, "boots": end["boot_count"] - boots0,
           "brownouts": end["brownout_count"] - bo0}
summary["brownouts_per_min"] = round(summary["brownouts"] / minutes, 2) if minutes > 0 else None
print("autorun 已關閉")
print("SUMMARY " + json.dumps(summary, ensure_ascii=False))
