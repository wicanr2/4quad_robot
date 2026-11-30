"""逐顆擺動舵機，讓旁觀者記下每個 index 對應的腳位與方向（Rust 韌體的指令介面）。

8 顆先在 90 度保持，第 i 顆往 90+swing 擺 i+1 次，每顆之間停 2 秒，一次只轉一顆。
擺動分成小步慢慢轉以降低電流尖峰。每顆開始前確認 8 顆都已接上；擺動中板子重開機，
就等重新接上後把這一顆從頭再擺一次。

用法: servo_identify.py <port> [swing_deg] [index 清單，例如 1,2,3]"""
import json, sys, time, serial

port = sys.argv[1]
swing = int(sys.argv[2]) if len(sys.argv) > 2 else 20
indices = [int(x) for x in sys.argv[3].split(",")] if len(sys.argv) > 3 else list(range(8))
STEP_DEG, STEP_S = 4, 0.06
s = serial.Serial(port, 115200, timeout=0.05)
t0 = time.time()
rebooted = False


def now():
    return "%6.1f" % (time.time() - t0)


def pump(wait):
    global rebooted
    end = time.time() + wait
    buf = b""
    while time.time() < end:
        buf += s.read(4096)
    out = []
    for line in buf.decode("utf-8", "replace").splitlines():
        if "Brownout" in line or "task_wdt" in line:
            print(now(), "!!", line.strip(), flush=True)
            rebooted = True
        if line.startswith("{"):
            try:
                out.append(json.loads(line))
            except ValueError:
                pass
    return out


def send(obj, wait):
    s.write((json.dumps(obj) + "\n").encode())
    return pump(wait)


def engage():
    send({"cmd": "mode", "dry_run": False, "speed": 1.0}, 0.3)
    for _ in range(5):
        send({"cmd": "servo", "index": 0, "deg": 90}, 3.0)
        st = [r for r in send({"cmd": "status"}, 0.4) if "attached" in r]
        if st and st[-1]["attached"] == 8:
            return
    raise SystemExit("舵機接不上")


def move(i, a, b):
    d = STEP_DEG if b > a else -STEP_DEG
    for deg in list(range(a + d, b, d)) + [b]:
        send({"cmd": "servo", "index": i, "deg": deg}, STEP_S)


print(now(), "8 顆接上並停在 90 度", flush=True)
engage()
for i in indices:
    for attempt in range(3):
        rebooted = False
        print(now(), "index %d：擺 %d 次%s" % (i, i + 1, "（重擺）" if attempt else ""), flush=True)
        for _ in range(i + 1):
            move(i, 90, 90 + swing)
            pump(0.3)
            move(i, 90 + swing, 90)
            pump(0.3)
        if not rebooted:
            break
        print(now(), "index %d 擺動中重開機，重新接上後重擺" % i, flush=True)
        pump(1.0)
        engage()
    pump(2.0)
st = [r for r in send({"cmd": "status"}, 0.4) if "attached" in r]
if st:
    print(now(), "結束：attached=%s reset_reason=%s uptime_ms=%s" % (
        st[-1]["attached"], st[-1]["reset_reason"], st[-1]["uptime_ms"]), flush=True)
