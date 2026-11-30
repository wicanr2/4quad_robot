"""掃描轉速總量上限（budget），量測各動作會不會 brownout（Rust 韌體 0.4.0 以上）。

每組 budget 下，每個動作跑 trials 次，速度 1.0。每次記錄：完成或 brownout、耗時、
輸出落後排程目標的最大角度（status 的 max_lag_deg，數值越大代表步態被壓縮越多）。
板子重開後設定回到預設，下一次試驗前會重新送 mode 並等 8 顆舵機接上。

idle 秒數不為 0 時，每次試驗前讓舵機在 90 度保持不動這麼久，用來觀察外接電源在輕負載下會不會休眠。

extra 是合併進 mode 指令的 JSON，例如 '{"stagger":true,"max_moving":4}'（韌體 0.6.0 起）。

用法: power_sweep.py <port> <budget,...> [action,...] [trials] [slew] [idle 秒數] [extra JSON]"""
import json, sys, time, serial

port = sys.argv[1]
budgets = [float(x) for x in sys.argv[2].split(",")]
actions = sys.argv[3].split(",") if len(sys.argv) > 3 else ["hello", "turn_right"]
trials = int(sys.argv[4]) if len(sys.argv) > 4 else 2
slew = float(sys.argv[5]) if len(sys.argv) > 5 else 240.0
idle = float(sys.argv[6]) if len(sys.argv) > 6 else 0.0
extra = json.loads(sys.argv[7]) if len(sys.argv) > 7 else {}
EXPECTED = 8 - len(extra.get("disabled", []))
s = serial.Serial(port, 115200, timeout=0.05)
t0 = time.time()
browned = False


def pump(wait):
    global browned
    end = time.time() + wait
    buf = b""
    while time.time() < end:
        buf += s.read(4096)
    out = []
    for line in buf.decode("utf-8", "replace").splitlines():
        if "Brownout" in line:
            browned = True
        if line.startswith("{"):
            try:
                out.append(json.loads(line))
            except ValueError:
                pass
    return out


def status():
    s.write(b'{"cmd":"status","id":"st"}\n')
    for _ in range(10):
        for r in pump(0.1):
            if r.get("id") == "st":
                return r
    return None


def send(obj):
    s.write((json.dumps(obj) + "\n").encode())
    pump(0.15)


def engage(budget):
    """送 mode 並確保 8 顆接上；回傳接上過程是否 brownout。"""
    global browned
    browned = False
    send({"cmd": "mode", "dry_run": False, "speed": 1.0, "slew": slew, "budget": budget, **extra})
    st = status()
    if st and st["attached"] >= EXPECTED:
        return False
    send({"cmd": "servo", "index": 0, "deg": 90})
    end = time.time() + 6
    while time.time() < end:
        st = status()
        if st and st["attached"] >= EXPECTED:
            break
    pump(0.5)
    hit = browned
    if hit:
        # 接上途中重開：再送一次設定並等接上
        browned = False
        send({"cmd": "mode", "dry_run": False, "speed": 1.0, "slew": slew, "budget": budget, **extra})
        send({"cmd": "servo", "index": 0, "deg": 90})
        end = time.time() + 6
        while time.time() < end:
            st = status()
            if st and st["attached"] >= EXPECTED:
                break
    send({"cmd": "mode", "dry_run": False, "speed": 1.0, "slew": slew, "budget": budget, **extra})
    for i in range(8):
        send({"cmd": "servo", "index": i, "deg": 90})
    pump(1.0)
    status()  # 清掉 max_lag_deg
    return hit


def trial(action):
    global browned
    browned = False
    st0 = status()
    send({"cmd": "action", "name": action, "steps": 2})
    t = time.time()
    lag = 0.0
    while time.time() - t < 20:
        st = status()
        if browned or (st and st0 and st["uptime_ms"] < st0["uptime_ms"]):
            return "brownout", time.time() - t, lag
        if st:
            lag = max(lag, st.get("max_lag_deg", 0.0))
            if not st["busy"] and not st["queue"]:
                return "ok", time.time() - t, lag
        time.sleep(0.1)
    return "timeout", time.time() - t, lag


print("slew %.0f 度/秒，速度 1.0，每格 %d 次，試驗前靜止 %.0f 秒，其他設定 %s" % (slew, trials, idle, json.dumps(extra)), flush=True)
print("%7s  %-11s %-3s %-9s %6s %8s %s" % ("budget", "action", "#", "結果", "秒", "落後度", "接上時brownout"), flush=True)
summary = {}
for b in budgets:
    for a in actions:
        for n in range(trials):
            hit = engage(b)
            if idle:
                print("%7.0f  靜止 %.0f 秒後執行 %s" % (time.time() - t0, idle, a), flush=True)
                pump(idle)
                hit = hit or browned
            res, dur, lag = trial(a)
            summary.setdefault((b, a), []).append(res)
            print("%7.0f  %-11s %-3d %-9s %6.1f %8.1f %s" % (b, a, n + 1, res, dur, lag, "是" if hit else ""), flush=True)
            pump(1.0)
print("--- 彙整（完成/總數）", flush=True)
for (b, a), rs in summary.items():
    print("%7.0f  %-11s %d/%d" % (b, a, rs.count("ok"), len(rs)), flush=True)
print("總耗時 %.0f 秒" % (time.time() - t0), flush=True)
