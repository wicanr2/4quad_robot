"""端對端測試亮亮轉達：用筆電喇叭說話給亮亮聽，同時讀亮亮與四足機器人的序列埠，量各段時間。

一輪對話：喚醒詞 → 等連上 OpenAI → 依序播 q_*.pcm（每句等亮亮回覆完才播下一句）→ 道別。
每句記錄（時間都從「問句播完」起算，兩台的 log 用同一個時鐘加時間戳）：
  轉錄：亮亮印出 `>> 文字`；工具：亮亮印出 `工具 quad_control`；收到：四足機器人印出 `tcp: client`；
  來回：亮亮 quad.rs 記錄的往返毫秒；先說話：呼叫工具前亮亮是否先講了一句。

音檔：wake_*.wav（16 kHz wav）、q_*.pcm 與 bye.pcm（24 kHz 16-bit 單聲道 raw PCM）。
用法（容器內，需 PulseAudio socket 與兩個序列埠）:
  e2e_relay.py <亮亮序列埠> <四足機器人序列埠> <音檔目錄> <log 輸出檔>"""
import glob, json, os, re, subprocess, sys, threading, time

import serial

XZ_PORT, QUAD_PORT, CLIPS, LOG = sys.argv[1:5]
T0 = time.time()
events = []          # (時間, 來源, 行)
lock = threading.Lock()
stop = False
logf = open(LOG, "w", encoding="utf-8")


def reader(name, port, c3):
    s = serial.Serial(port, 115200, timeout=0.1)
    if c3:
        # ESP32-C3 USB Serial/JTAG：先放 RTS 再放 DTR，避免開埠時重置（xiaozhi-5cm tools/scripts/serial_monitor.py）
        s.rts = False
        s.dtr = False
    buf = b""
    while not stop:
        buf += s.read(4096)
        while b"\n" in buf:
            raw, buf = buf.split(b"\n", 1)
            line = raw.decode("utf-8", "replace").rstrip()
            if not line:
                continue
            t = time.time()
            with lock:
                events.append((t, name, line))
                logf.write("%9.3f %-4s %s\n" % (t - T0, name, line))
                logf.flush()


def say(msg):
    print("[%6.1fs] %s" % (time.time() - T0, msg), flush=True)


def wait(src, pattern, timeout, since):
    """等 since 之後 src 出現 pattern，回傳 (時間, 行) 或 None。"""
    rx = re.compile(pattern)
    end = time.time() + timeout
    while time.time() < end:
        with lock:
            for t, n, line in events:
                if t >= since and n == src and rx.search(line):
                    return t, line
        time.sleep(0.05)
    return None


def fatal_since(since):
    with lock:
        return [(n, l) for t, n, l in events if t >= since and re.search(r"Brownout|Guru|panic|abort\(\)|rst:0x|task_wdt: Task watchdog", l)]


def play(path):
    if path.endswith(".wav"):
        cmd = ["paplay", "--volume=65536", path]
    else:
        cmd = ["paplay", "--raw", "--format=s16le", "--rate=24000", "--channels=1", "--volume=65536", path]
    subprocess.run(cmd, check=False)


threading.Thread(target=reader, args=("xz", XZ_PORT, True), daemon=True).start()
threading.Thread(target=reader, args=("quad", QUAD_PORT, False), daemon=True).start()
time.sleep(1.0)

wakes = sorted(glob.glob(os.path.join(CLIPS, "wake_*.wav")))
questions = sorted(glob.glob(os.path.join(CLIPS, "q_*.pcm")))
rows = []
start = time.time()
woke = False
for w in wakes:
    say("播放喚醒詞 " + os.path.basename(w))
    t = time.time()
    play(w)
    if wait("xz", r"喚醒詞「", 5, t):
        woke = True
        break
if not woke:
    say("喚醒失敗")
    sys.exit(1)
if not wait("xz", r"OpenAI 就緒", 25, start):
    say("連線逾時")
    sys.exit(1)
say("亮亮已連上 OpenAI")
# 喚醒後亮亮先播回應音，播放期間麥克風不上傳；太早說話第一句會被截掉（實測被聽成「小四」）
time.sleep(3.5)

for q in questions:
    name = os.path.basename(q)
    say("播放 " + name)
    play(q)
    t_end = time.time()
    tr = wait("xz", r">> ", 15, t_end - 3)
    tool = wait("xz", r"工具 quad_control", 25, t_end)
    row = {"clip": name, "transcript": tr[1].split(">> ", 1)[1] if tr else None,
           "t_transcript": round(tr[0] - t_end, 2) if tr else None}
    if tool:
        row["t_tool"] = round(tool[0] - t_end, 2)
        row["args"] = tool[1].split("quad_control", 1)[1].strip()
        with lock:
            row["spoke_first"] = any(n == "xz" and "<< " in l and t_end <= t <= tool[0] for t, n, l in events)
        acc = wait("quad", r"tcp: client", 5, tool[0] - 0.5)
        row["t_quad_accept"] = round(acc[0] - t_end, 2) if acc else None
        resp = wait("xz", r"xiaoyou::quad: 四足機器人 \{", 6, tool[0])
        if resp:
            m = re.search(r"→ (\{.*\})，(\d+) ms", resp[1])
            row["rtt_ms"] = int(m.group(2)) if m else None
            row["quad_reply"] = m.group(1) if m else resp[1]
        else:
            err = wait("xz", r"四足機器人沒有回應", 1, tool[0])
            row["quad_reply"] = err[1] if err else None
    done = wait("xz", r"\[heap\] 回覆完成", 45, t_end)
    if done:
        row["heap"] = done[1].split("回覆完成:", 1)[1].strip()
    rows.append(row)
    say(json.dumps(row, ensure_ascii=False))
    bad = fatal_since(start)
    if bad:
        say("裝置異常，中止：" + json.dumps(bad[:3], ensure_ascii=False))
        stop = True
        print("RESULT " + json.dumps(rows, ensure_ascii=False), flush=True)
        sys.exit(2)
    time.sleep(1.0)

say("播放道別")
t = time.time()
play(os.path.join(CLIPS, "bye.pcm"))
ended = wait("xz", r"對話結束", 40, t)
say("對話結束" if ended else "沒有等到對話結束")
time.sleep(2.0)
bad = fatal_since(start)
say("期間異常：" + (json.dumps(bad, ensure_ascii=False) if bad else "無"))
stop = True
print("RESULT " + json.dumps(rows, ensure_ascii=False), flush=True)
