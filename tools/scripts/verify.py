"""四足機器人自動驗證（docs/05-verification.md）。走 USB 指令介面，機身架高時執行。

用法（容器內）: verify.py <序列埠> <項目> [參數]
  protocol          各指令與錯誤訊息
  actions           16 個動作各跑 1 步：做完、不 brownout、耗時在理論值到理論值 +0.8 秒
  stop [次數]       跳舞途中送 stop：立刻回應、0.8 秒內回到閒置
  persist           mode 設定寫進 NVS，RTS 重置後仍在；動作中改設定要等動作結束才寫；reset 後回到預設
  soak <分鐘> [JSON]  連續輪流跑步態（JSON 是額外的 mode 欄位，例如 '{"stagger":true}'）：無 brownout、errors 0、heap 不持續下降、控制迴圈不漏格
  speed             速度 0.5、0.25 時 forward、hello、walk 的耗時等於理論值除以速度
  stops             forward、turn_left、push_up、hello、scared、walk、walk_back 途中各 stop 3 次
  queue             佇列順序、上限 4、stop 清掉佇列
  reboot            walk 途中重置晶片：設定保留、開機不自行出力、之後能正常動作
  rest [分鐘]       重置晶片讓舵機不出力、降溫；期間每分鐘確認沒有自己重開或接上舵機
  shuttle <分鐘> [輪數上限] [JSON]  walk 3 個週期、walk_back 3 個週期為一輪，來回跑到時間或輪數上限；
                    判定同 soak。walk 與 walk_back 對稱時機身應停在原地附近，位置要人看
每一項最後印一行 `RESULT <項目> PASS|FAIL|INVALID <摘要 JSON>`。INVALID 表示前提沒成立（舵機沒接上、乾跑），結果不能用。
環境變數 VERIFY_LOG 指定檔案時，送出與收到的每一行都附時間戳追加進去。
驗證期間停用 index 4（docs/01，耗電異常）。"""
import json, os, random, re, sys, time

import serial

PORT, ITEM = sys.argv[1], sys.argv[2]
ARGS = sys.argv[3:]
s = serial.Serial(PORT, 115200, timeout=0.05)
T0 = time.time()
logs = []
seq = [0]
RAW = open(os.environ["VERIFY_LOG"], "a", encoding="utf-8") if os.environ.get("VERIFY_LOG") else None


def raw_log(direction, line):
    if RAW:
        RAW.write("%s %8.2f %s %s\n" % (time.strftime("%H:%M:%S"), now(), direction, line))
        RAW.flush()


# 動作理論耗時（ms），speed 1、steps 1：振盪步態 = 接續 250 + 週期；爬行 = 接續 800 + 4000；關鍵影格 = 總和
EXPECTED_MS = {
    "forward": 1050, "backward": 1050, "turn_left": 1250, "turn_right": 1250, "dance": 2250,
    "front_back": 1250, "moonwalk": 2250, "up_down": 2250, "push_up": 2250, "wave_hand": 2250,
    "hide": 2250, "hello": 2000, "scared": 2600, "home": 500, "walk": 4800, "walk_back": 4800,
}
# 驗證的基準設定：每項開始時全部寫明，避免上一項改過的 stagger、max_moving 等留下來
SETUP = {"cmd": "mode", "dry_run": False, "disabled": [4], "speed": 1.0, "stagger": False, "max_moving": 8, "slew": 240, "budget": 4000}


def _io(fn, *a):
    """序列埠讀寫；USB 斷線時把這一項記為 INVALID，不當成實驗結果"""
    try:
        return fn(*a)
    except serial.SerialException as e:
        invalid("序列埠中斷：%s" % e)


def now():
    return time.time() - T0


def pump(wait):
    end = time.time() + wait
    buf = b""
    while time.time() < end:
        buf += _io(s.read, 4096)
    out = []
    for line in buf.decode("utf-8", "replace").splitlines():
        raw_log("<", line)
        if line.startswith("{"):
            try:
                out.append(json.loads(line))
                continue
            except ValueError:
                pass
        if line.strip():
            logs.append((now(), line.strip()))
    return out


def req(obj, timeout=1.0):
    """送一行，等帶同一個 id 的回應"""
    seq[0] += 1
    obj = dict(obj, id=seq[0])
    raw_log(">", json.dumps(obj))
    _io(s.write, (json.dumps(obj) + "\n").encode())
    end = time.time() + timeout
    while time.time() < end:
        for r in pump(0.05):
            if r.get("id") == seq[0]:
                return r
    return None


def raw(line, timeout=1.0):
    raw_log(">", line[:200])
    _io(s.write, line.encode() + b"\n")
    end = time.time() + timeout
    while time.time() < end:
        r = pump(0.05)
        if r:
            return r[-1]
    return None


def status():
    for _ in range(10):
        r = req({"cmd": "status"}, 0.5)
        if r:
            return r
    return None


def brownouts(since):
    return [l for t, l in logs if t >= since and ("Brownout" in l or "rst:0x" in l or "Guru" in l)]


def result(ok, summary):
    print("RESULT %s %s %s" % (ITEM, "PASS" if ok else "FAIL", json.dumps(summary, ensure_ascii=False)), flush=True)
    sys.exit(0 if ok else 1)


def invalid(reason):
    print("RESULT %s INVALID %s" % (ITEM, json.dumps({"reason": reason}, ensure_ascii=False)), flush=True)
    sys.exit(2)


def engage(extra=None):
    cfg = dict(SETUP, **(extra or {}))
    need = 8 - len(cfg["disabled"])
    req(cfg)
    st = status()
    if st["attached"] < need:
        req({"cmd": "servo", "index": 0, "deg": 90})
        end = time.time() + 6
        while time.time() < end and status()["attached"] < need:
            time.sleep(0.2)
    req({"cmd": "stance", "z": -55, "fwd": 0})
    time.sleep(1.0)
    # 前提閘門：舵機真的接上、不是乾跑，否則之後的「沒有 brownout」不能當成結果
    st = status()
    if st is None or st["dry_run"] or st["attached"] < need or st["disabled"] != cfg["disabled"]:
        invalid("前提不成立：%s" % (st and {k: st[k] for k in ("dry_run", "attached", "disabled")}))


def run_action(name, steps=1, limit=30):
    """排一個動作並等它做完。回傳 (結果, 耗時秒)"""
    st0 = status()
    t = time.time()
    r = req({"cmd": "action", "name": name, "steps": steps})
    if not r or not r.get("ok"):
        return "rejected", 0.0
    while time.time() - t < limit:
        st = status()
        if st is None:
            return "no_reply", time.time() - t
        if any("Brownout" in l for tl, l in logs if tl >= t - T0):
            return "brownout", time.time() - t
        if st["uptime_ms"] < st0["uptime_ms"] or brownouts(t - T0):
            # 重開但沒有 Brownout 行：依 reset_reason 分類，例如斷電重新上電是 poweron
            return "reset_%s" % st.get("reset_reason"), time.time() - t
        if not st["busy"] and not st["queue"]:
            return "ok", time.time() - t
        time.sleep(0.1)
    return "timeout", time.time() - t


def wait_saved(limit=3.0):
    end = time.time() + limit
    while time.time() < end:
        st = status()
        if st and not st.get("persist_pending"):
            return True
        time.sleep(0.1)
    return False


def diag_windows(since):
    """韌體每 10 秒印的 diag 行裡，since 之後各窗格的（迭代數, max_iter_us）。
    略過開機後 15 秒內的窗格：Wi-Fi 初始化會讓那一窗格到 90 ms，當時舵機還沒接上（docs/02「設定保存」）"""
    out = []
    for t, l in logs:
        m = re.search(r"\((\d+)\) [^ ]+: diag iters=(\d+) max_iter_us=(\d+)", l)
        if m and t >= since and int(m.group(1)) >= 15000:
            out.append((int(m.group(2)), int(m.group(3))))
    return out


def diag_max_iter(since):
    return [us for _, us in diag_windows(since)]


def reset_board():
    """經 CH340 的 RTS 拉 EN 重置晶片"""
    s.dtr = False
    s.rts = True
    time.sleep(0.15)
    s.rts = False
    time.sleep(3.0)
    pump(0.5)


if ITEM == "protocol":
    checks = []

    def check(name, got, cond):
        checks.append((name, bool(cond), got))

    r = req({"cmd": "ping"})
    check("ping", r, r and r.get("ok") and r.get("id") == seq[0])
    r = req({"cmd": "status"})
    check("status 欄位", r, r and all(k in r for k in ("fw", "busy", "done", "attached", "uptime_ms", "disabled", "speed")))
    r = raw("this is not json")
    check("invalid json", r, r and r.get("error") == "invalid json")
    r = req({"cmd": "action", "name": "fly"})
    check("unknown action", r, r and r.get("error") == "unknown action" and "walk" in r.get("actions", []))
    r = req({"cmd": "action", "name": "forward", "steps": 99})
    check("steps 範圍", r, r and r.get("error") == "steps must be 1..10")
    r = req({"cmd": "servo", "index": 8, "deg": 90})
    check("servo index", r, r and r.get("error") == "need index 0..7 and integer deg")
    r = req({"cmd": "stance", "z": -70})
    check("stance z 範圍", r, r and r.get("error") == "z must be -55..-20")
    r = req({"cmd": "mode", "speed": 2})
    check("speed 範圍", r, r and r.get("error") == "speed must be 0.25..1")
    r = req({"cmd": "jump"})
    check("unknown cmd", r, r and r.get("error") == "unknown cmd")
    r = raw("x" * 1100)
    check("line too long", r, r and r.get("error") == "line too long")
    r = req({"cmd": "stop"})
    check("閒置時 stop", r, r and r.get("ok") and r.get("stopping") is None)
    failed = [c[0] for c in checks if not c[1]]
    for name, ok, got in checks:
        print("  %s %-14s %s" % ("PASS" if ok else "FAIL", name, json.dumps(got, ensure_ascii=False)[:120]), flush=True)
    result(not failed, {"checks": len(checks), "failed": failed})

elif ITEM == "actions":
    engage()
    rows = []
    for name, exp in EXPECTED_MS.items():
        res, dur = run_action(name)
        within = exp / 1000 <= dur + 0.15 and dur <= exp / 1000 + 0.8
        rows.append({"action": name, "result": res, "sec": round(dur, 2), "expected": exp / 1000, "within": within})
        print("  %-11s %-9s %5.2f 秒（理論 %.2f）%s" % (name, res, dur, exp / 1000, "" if within else " 耗時超出"), flush=True)
        if res == "brownout":
            engage()
        time.sleep(0.5)
    bad = [r["action"] for r in rows if r["result"] != "ok" or not r["within"]]
    result(not bad, {"actions": len(rows), "bad": bad})

elif ITEM == "stop":
    n = int(ARGS[0]) if ARGS else 5
    engage()
    rows = []
    for i in range(n):
        req({"cmd": "action", "name": "dance", "steps": 4})
        time.sleep(random.uniform(0.8, 6.0))
        t = time.time()
        r = req({"cmd": "stop"})
        t_reply = time.time() - t
        while time.time() - t < 3:
            st = status()
            if st and not st["busy"]:
                break
            time.sleep(0.05)
        t_idle = time.time() - t
        ok = bool(r and r.get("stopping") == "dance") and t_idle <= 0.8 and not brownouts(t - T0)
        rows.append({"reply_ms": round(t_reply * 1000), "idle_ms": round(t_idle * 1000), "stopping": r and r.get("stopping"), "ok": ok})
        print("  第 %d 次：回應 %d ms，回到閒置 %d ms，stopping=%s" % (i + 1, t_reply * 1000, t_idle * 1000, r and r.get("stopping")), flush=True)
        time.sleep(1.0)
    result(all(r["ok"] for r in rows), {"trials": n, "max_idle_ms": max(r["idle_ms"] for r in rows), "rows": rows})

elif ITEM == "persist":
    want = {"disabled": [4], "stagger": True, "max_moving": 6, "slew": 200.0, "budget": 1500.0, "speed": 0.75}
    r = req(dict({"cmd": "mode"}, **want))
    print("  設定：persist=%s" % (r and r.get("persist")), flush=True)
    pending_ok = bool(r and r.get("persist") == "pending") and wait_saved()
    reset_board()
    st = status()
    got = {k: st.get(k) for k in want}
    same = all(got[k] == want[k] for k in want)
    print("  重置後（reset_reason %s、uptime %d ms）：%s" % (st.get("reset_reason"), st.get("uptime_ms"), json.dumps(got)), flush=True)
    # 動作中改設定：排程器忙碌時只標待存，動作結束才寫（乾跑，舵機不動）
    req({"cmd": "mode", "dry_run": True})
    req({"cmd": "action", "name": "dance", "steps": 1})
    time.sleep(0.3)
    r = req({"cmd": "mode", "max_moving": 7})
    busy_pending = []
    while True:
        st = status()
        busy_pending.append((st["busy"], st["persist_pending"]))
        if not st["busy"] and not st["queue"]:
            break
        time.sleep(0.2)
    time.sleep(0.2)
    after = status()["persist_pending"]
    deferred = r.get("persist") == "pending" and all(p for b, p in busy_pending if b) and not after
    print("  動作中改 max_moving：persist=%s，忙碌時一直待存=%s，結束後已寫入=%s" % (r.get("persist"), all(p for b, p in busy_pending if b), not after), flush=True)
    reset_board()
    mm = status()["max_moving"]
    print("  重置後 max_moving=%s" % mm, flush=True)
    deferred = deferred and mm == 7
    r = req({"cmd": "mode", "reset": True})
    wait_saved()
    reset_board()
    st2 = status()
    defaults = {"disabled": [], "stagger": False, "max_moving": 8, "slew": 240.0, "budget": 4000.0, "speed": 1.0}
    got2 = {k: st2.get(k) for k in defaults}
    back = all(got2[k] == defaults[k] for k in defaults)
    print("  reset 再重置後：%s" % json.dumps(got2), flush=True)
    req(SETUP)  # 回到驗證用的設定（停用 index 4，會存進 NVS）
    wait_saved()
    result(pending_ok and same and deferred and back, {"pending_reply": pending_ok, "persisted": same, "deferred_while_busy": deferred, "reset_to_default": back})

elif ITEM == "soak":
    minutes = float(ARGS[0]) if ARGS else 10
    extra = json.loads(ARGS[1]) if len(ARGS) > 1 else {}
    engage(extra)
    cycle = ["walk", "walk_back", "forward", "backward", "turn_left", "turn_right", "dance", "home"]
    t_end = time.time() + minutes * 60
    t_start = now()
    heaps, loops, counts, bad = [], [], {}, []
    i = 0
    streak = 0
    per_action = {}
    while time.time() < t_end:
        name = cycle[i % len(cycle)]
        i += 1
        res, dur = run_action(name, steps=2 if name not in ("home",) else 1)
        counts[res] = counts.get(res, 0) + 1
        per_action.setdefault(name, {}).setdefault(res, 0)
        per_action[name][res] += 1
        st = status()
        if res != "ok":
            bad.append({"t": round(now()), "action": name, "result": res, "sec": round(dur, 2),
                        "reset_reason": st and st.get("reset_reason")})
            print("  %6.0f 秒 %s %s" % (now(), name, res), flush=True)
            streak = streak + 1 if res == "brownout" else 0
            if streak >= 3:
                print("  連續 3 次 brownout，判定電源失效，中止", flush=True)
                break
            engage(extra)
            continue
        streak = 0
        heaps.append(st["free_heap"])
        if i % 8 == 0:
            w = diag_max_iter(t_start)
            print("  %6.0f 秒 已跑 %d 個動作，free_heap %d，diag 最長單格 %s us，errors %d" % (now(), i, st["free_heap"], max(w) if w else "-", st["errors"]), flush=True)
    pump(10.5)  # 收最後一個 diag 窗格
    windows = diag_windows(t_start)
    loops = [us for _, us in windows]
    st = status()
    q = max(1, len(heaps) // 4)
    first, last = sum(heaps[:q]) / q, sum(heaps[-q:]) / q
    summary = {"minutes": minutes, "extra": extra, "actions": i, "results": counts, "per_action": per_action, "errors": st["errors"],
               "heap_first_quarter": round(first), "heap_last_quarter": round(last), "diag_windows": len(loops), "max_iter_us": max(loops) if loops else None,
               "min_iters": min(n for n, _ in windows) if windows else None,
               "bad": bad[:60]}
    # 沒有資料的維度不能算通過：heap 樣本至少 8 筆、diag 窗格至少 3 個。
    # 迴圈不漏格：控制週期 20 ms，10 秒窗格應有 500 次迭代，最長單格小於一個週期
    no_overrun = len(windows) >= 3 and min(n for n, _ in windows) >= 495 and max(loops) < 20000
    ok = not bad and st["errors"] == 0 and len(heaps) >= 8 and last >= first - 2048 and no_overrun
    summary["heap_samples"] = len(heaps)
    result(ok, summary)

elif ITEM == "speed":
    engage()
    rows = []
    for sp in (0.5, 0.25):
        r = req({"cmd": "mode", "speed": sp})
        for name in ("forward", "hello", "walk"):
            exp = EXPECTED_MS[name] / 1000 / sp
            res, dur = run_action(name, limit=exp + 10)
            within = exp <= dur + 0.15 and dur <= exp + 0.8
            rows.append({"speed": sp, "action": name, "result": res, "sec": round(dur, 2), "expected": round(exp, 2), "within": within})
            print("  speed %.2f %-8s %-8s %6.2f 秒（理論 %.2f）%s" % (sp, name, res, dur, exp, "" if within else " 耗時超出"), flush=True)
            if res == "brownout":
                engage({"speed": sp})
            time.sleep(0.5)
    req({"cmd": "mode", "speed": 1.0})
    wait_saved()
    # brownout 是供電問題，由 soak 統計；這一項只判斷沒有 brownout 的列，耗時是否符合速度倍率
    bad = [r for r in rows if r["result"] not in ("ok", "brownout") or (r["result"] == "ok" and not r["within"])]
    browned = [r for r in rows if r["result"] == "brownout"]
    result(not bad and len(browned) < len(rows), {"rows": len(rows), "brownout": len(browned), "bad": bad})

elif ITEM == "stops":
    engage()
    rows = []
    for name in ("forward", "turn_left", "push_up", "hello", "scared", "walk", "walk_back"):
        for k in range(3):
            steps = 3 if name not in ("hello", "scared") else 1
            t_q = time.time()
            req({"cmd": "action", "name": name, "steps": steps})
            span = EXPECTED_MS[name] / 1000 * (steps if name not in ("hello", "scared") else 1)
            time.sleep(random.uniform(0.3, max(0.5, span - 0.5)))
            t = time.time()
            r = req({"cmd": "stop"})
            t_reply = time.time() - t
            while time.time() - t < 3:
                st = status()
                if st and not st["busy"]:
                    break
                time.sleep(0.05)
            t_idle = time.time() - t
            browned = bool(brownouts(t_q - T0))
            ok = bool(r and r.get("stopping") == name) and t_idle <= 0.8
            rows.append({"action": name, "reply_ms": round(t_reply * 1000), "idle_ms": round(t_idle * 1000),
                         "stopping": r and r.get("stopping"), "ok": ok, "brownout": browned})
            print("  %-9s 第 %d 次：回應 %d ms，回到閒置 %d ms，stopping=%s%s" % (
                name, k + 1, t_reply * 1000, t_idle * 1000, r and r.get("stopping"), "（期間 brownout）" if browned else ""), flush=True)
            if browned:
                engage()
            time.sleep(0.8)
    valid = [r for r in rows if not r["brownout"]]
    bad = [r for r in valid if not r["ok"]]
    result(not bad and len(valid) >= len(rows) // 2, {"trials": len(rows), "brownout": len(rows) - len(valid),
           "max_idle_ms": max((r["idle_ms"] for r in valid), default=None), "bad": bad})

elif ITEM == "queue":
    engage()
    # 1. 連送 6 個：第一個馬上開始做，佇列放得下 4 個，第 6 個要被拒絕
    names = ["forward", "backward", "turn_left", "turn_right", "front_back", "home"]
    d0 = status()["done"]
    replies = [req({"cmd": "action", "name": n, "steps": 1}) for n in names]
    accepted = [n for n, r in zip(names, replies) if r and r.get("ok")]
    full = [n for n, r in zip(names, replies) if r and r.get("error") == "queue full"]
    seen = []
    t = time.time()
    while time.time() - t < 20:
        st = status()
        if st["current"] and (not seen or seen[-1] != st["current"]):
            seen.append(st["current"])
        if not st["busy"] and not st["queue"]:
            break
        time.sleep(0.05)
    done1 = status()["done"] - d0
    order_ok = seen == accepted
    print("  送出 %s → 接受 %s，拒絕 %s" % (names, accepted, full), flush=True)
    print("  實際執行順序 %s，done 增加 %d" % (seen, done1), flush=True)
    # 2. stop 清掉佇列
    req({"cmd": "action", "name": "dance", "steps": 2})
    for n in ("hello", "forward", "home"):
        req({"cmd": "action", "name": n, "steps": 1})
    time.sleep(0.5)
    d1 = status()["done"]
    r = req({"cmd": "stop"})
    time.sleep(1.0)
    st = status()
    stop_ok = r and r.get("stopping") == "dance" and r.get("dropped") == ["hello", "forward", "home"] and not st["busy"] and not st["queue"] and st["done"] - d1 == 1
    print("  stop：%s；之後 busy=%s queue=%s，done 增加 %d" % (json.dumps(r, ensure_ascii=False), st["busy"], st["queue"], st["done"] - d1), flush=True)
    ok = len(accepted) == 5 and full == ["home"] and order_ok and done1 == 5 and stop_ok
    result(ok, {"accepted": accepted, "rejected": full, "order": seen, "done": done1, "stop_clears_queue": bool(stop_ok)})

elif ITEM == "reboot":
    engage()
    req({"cmd": "action", "name": "walk", "steps": 3})
    time.sleep(2.5)
    before = status()
    reset_board()
    st = status()
    rebooted = st is not None and st["uptime_ms"] < 10000
    kept = st is not None and st["disabled"] == [4] and st["speed"] == 1.0
    limp = st is not None and st["attached"] == 0 and not st["busy"]
    time.sleep(3.0)
    still = status()
    limp = limp and still["attached"] == 0
    print("  重置前 busy=%s current=%s；重置後 uptime %s ms，reset_reason %s，disabled %s，attached %s，3 秒後 attached %s" % (
        before["busy"], before["current"], st and st["uptime_ms"], st and st["reset_reason"], st and st["disabled"], st and st["attached"], still["attached"]), flush=True)
    engage()
    res, dur = run_action("forward")
    print("  重新接上後 forward：%s %.2f 秒" % (res, dur), flush=True)
    result(rebooted and kept and limp and res == "ok", {"rebooted": rebooted, "settings_kept": kept, "no_output_until_command": limp, "after": res})

elif ITEM == "shuttle":
    minutes = float(ARGS[0]) if ARGS else 10
    max_rounds = int(ARGS[1]) if len(ARGS) > 1 else 10 ** 6
    extra = json.loads(ARGS[2]) if len(ARGS) > 2 else {"disabled": []}
    engage(extra)
    t_start = now()
    t_end = time.time() + minutes * 60
    rounds, heaps, bad, streak = 0, [], [], 0
    while time.time() < t_end and rounds < max_rounds:
        rounds += 1
        for name in ("walk", "walk_back"):
            res, dur = run_action(name, steps=3)
            st = status()
            if res != "ok":
                bad.append({"t": round(now()), "round": rounds, "action": name, "result": res, "sec": round(dur, 2)})
                print("  %6.0f 秒 第 %d 輪 %s %s" % (now(), rounds, name, res), flush=True)
                streak = streak + 1 if res == "brownout" else 0
                if streak >= 3:
                    break
                engage(extra)
                continue
            streak = 0
            heaps.append(st["free_heap"])
        if streak >= 3:
            print("  連續 3 次 brownout，判定電源失效，中止", flush=True)
            break
        print("  %6.0f 秒 第 %d 輪完成，free_heap %d，errors %d" % (now(), rounds, st["free_heap"], st["errors"]), flush=True)
    pump(10.5)
    windows = diag_windows(t_start)
    loops = [us for _, us in windows]
    st = status()
    q = max(1, len(heaps) // 4)
    first = sum(heaps[:q]) / q if heaps else 0
    last = sum(heaps[-q:]) / q if heaps else 0
    no_overrun = len(windows) >= 3 and min(n for n, _ in windows) >= 495 and max(loops) < 20000
    summary = {"minutes": minutes, "rounds": rounds, "extra": extra, "errors": st["errors"], "heap_first_quarter": round(first),
               "heap_last_quarter": round(last), "diag_windows": len(windows), "max_iter_us": max(loops) if loops else None,
               "min_iters": min(n for n, _ in windows) if windows else None, "bad": bad[:60]}
    ok = not bad and st["errors"] == 0 and len(heaps) >= 2 and last >= first - 2048 and (no_overrun or minutes * 60 < 40)
    result(ok, summary)

elif ITEM == "rest":
    minutes = float(ARGS[0]) if ARGS else 10
    reset_board()
    st0 = status()
    t_rest = now()
    t_end = time.time() + minutes * 60
    up, problems = st0["uptime_ms"], []
    while time.time() < t_end:
        pump(min(60.0, max(0.0, t_end - time.time())))
        st = status()
        if st is None or st["uptime_ms"] < up or st["attached"] != 0 or any("Brownout" in l for t, l in logs if t >= t_rest):
            problems.append({"t": round(now()), "status": st and {k: st[k] for k in ("uptime_ms", "attached", "reset_reason")}})
        up = st["uptime_ms"] if st else up
    print("  休息 %.0f 分鐘，舵機一直未接上，問題 %d 筆" % (minutes, len(problems)), flush=True)
    result(st0 is not None and st0["attached"] == 0 and not problems, {"minutes": minutes, "problems": problems[:5]})

else:
    sys.exit("未知項目 " + ITEM)
