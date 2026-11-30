"""模擬亮亮（xiaozhi-5cm）透過 quad_control 工具指揮四足機器人。

亮亮的模型聽到主人說話後產生工具呼叫，裝置把它轉成指令介面的一行 JSON 送給四足機器人，
再把回應當成工具結果回填。本腳本用固定的「話 → 工具呼叫」劇本代替模型，其餘流程照做：
轉換規則 tool_call_to_command() 與之後要寫進亮亮的版本相同。

用法（在容器內執行，見 tools/liangliang-sim.sh）:
  liangliang_sim.py --usb /dev/ttyQUAD
  liangliang_sim.py --tcp 10.0.0.5:9001 --token-env device.env
"""
import argparse
import json
import socket
import sys
import time

# 亮亮要註冊給 OpenAI Realtime 的工具定義
QUAD_TOOL = {
    "type": "function",
    "name": "quad_control",
    "description": "控制四足機器人。主人要它走路、轉彎、跳舞、打招呼、停下來，或問它在做什麼時呼叫。"
                   "動作是排隊執行的，停下來用 stop。",
    "parameters": {
        "type": "object",
        "properties": {
            "action": {
                "type": "string",
                "enum": ["forward", "backward", "turn_left", "turn_right", "dance", "hello",
                         "wave_hand", "push_up", "up_down", "moonwalk", "hide", "scared",
                         "home", "stop", "status"],
            },
            "steps": {"type": "integer", "minimum": 1, "maximum": 6,
                      "description": "步態週期數，主人沒說就用 2"},
        },
        "required": ["action"],
    },
}

# 劇本：(主人說的話, 模型產生的工具呼叫參數, 預期 ok, 是否等動作做完)
SCRIPT = [
    ("四足機器人現在在做什麼？", {"action": "status"}, True, False),
    ("跟大家打招呼", {"action": "hello"}, True, True),
    ("往前走三步", {"action": "forward", "steps": 3}, True, True),
    ("向右轉", {"action": "turn_right"}, True, True),
    ("往後退一步", {"action": "backward", "steps": 1}, True, True),
    ("跳個舞", {"action": "dance", "steps": 4}, True, "stop_after_1.5s"),
    ("站好", {"action": "home"}, True, True),
    # 模型產生不合法參數時，四足機器人要拒絕，亮亮把錯誤回填給模型
    ("飛起來", {"action": "fly"}, False, False),
    ("走一百步", {"action": "forward", "steps": 99}, False, False),
]


def tool_call_to_command(args):
    """亮亮端的轉換規則：quad_control 工具參數 → 指令介面的一行 JSON。"""
    action = args.get("action")
    if action == "stop":
        return {"cmd": "stop"}
    if action == "status":
        return {"cmd": "status"}
    return {"cmd": "action", "name": action, "steps": args.get("steps", 2)}


class UsbLink:
    def __init__(self, port):
        import serial
        # 與 mpremote 相同，用 pyserial 預設的 DTR/RTS，不觸發自動重置
        self.s = serial.Serial(port, 115200, timeout=0.1)
        self.buf = b""
        self.logs = []

    def _lines(self):
        self.buf += self.s.read(4096)
        while b"\n" in self.buf:
            line, self.buf = self.buf.split(b"\n", 1)
            yield line.decode("utf-8", "replace").strip()

    def request(self, obj, timeout=5.0):
        self.s.write((json.dumps(obj) + "\n").encode())
        end = time.time() + timeout
        while time.time() < end:
            for line in self._lines():
                if line.startswith("{"):
                    try:
                        r = json.loads(line)
                    except ValueError:
                        continue
                    if r.get("id") == obj.get("id"):
                        return r
                elif line:
                    self.logs.append((time.time(), line))
        return None

    def send_raw(self, text, timeout=3.0):
        self.s.write(text.encode() + b"\n")
        end = time.time() + timeout
        while time.time() < end:
            for line in self._lines():
                if line.startswith("{"):
                    return json.loads(line)
                if line:
                    self.logs.append((time.time(), line))
        return None


class TcpLink:
    def __init__(self, addr, token):
        host, port = addr.rsplit(":", 1)
        self.sock = socket.create_connection((host, int(port)), timeout=10)
        self.f = self.sock.makefile("rwb")
        self.logs = []
        r = self._rt({"cmd": "auth", "token": token})
        if not r or not r.get("ok"):
            raise SystemExit("認證失敗: %r" % r)

    def _rt(self, obj):
        self.f.write((json.dumps(obj) + "\n").encode())
        self.f.flush()
        line = self.f.readline()
        return json.loads(line) if line else None

    def request(self, obj, timeout=5.0):
        self.sock.settimeout(timeout)
        return self._rt(obj)

    def send_raw(self, text, timeout=3.0):
        self.f.write(text.encode() + b"\n")
        self.f.flush()
        line = self.f.readline()
        return json.loads(line) if line else None


def load_token(path):
    for line in open(path, encoding="utf-8"):
        if line.startswith("QUAD_CONTROL_TOKEN="):
            return line.split("=", 1)[1].strip().strip('"')
    raise SystemExit("device.env 沒有 QUAD_CONTROL_TOKEN")


def main():
    ap = argparse.ArgumentParser()
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--usb")
    g.add_argument("--tcp")
    ap.add_argument("--token-env", default="device.env")
    ap.add_argument("--dry-run", action="store_true", help="四足機器人只計時不驅動舵機")
    ap.add_argument("--speed", type=float, help="動作速度倍率 0.25 到 1（Rust 韌體）")
    a = ap.parse_args()

    link = UsbLink(a.usb) if a.usb else TcpLink(a.tcp, load_token(a.token_env))
    seq = [0]

    def req(obj, timeout=5.0):
        seq[0] += 1
        obj = dict(obj, id=seq[0])
        t = time.time()
        r = link.request(obj, timeout)
        return r, (time.time() - t) * 1000

    # 等四足機器人就緒（開機時會先連 Wi-Fi，最多約 20 秒）
    t0 = time.time()
    while time.time() - t0 < 40:
        r, _ = req({"cmd": "ping"}, 1.0)
        if r and r.get("ok"):
            break
    else:
        raise SystemExit("四足機器人沒有回應")
    mode = {"cmd": "mode", "dry_run": a.dry_run}
    if a.speed is not None:
        mode["speed"] = a.speed
    m, _ = req(mode)
    st, _ = req({"cmd": "status"})
    print("就緒 %.1f 秒，%s" % (time.time() - t0, json.dumps(st, ensure_ascii=False)))
    last = {"uptime": st["uptime_ms"], "done": st["done"]}

    def wait_idle(limit=60):
        """等到不忙且佇列空。回傳 (秒數, 狀態, 是否重開機)。uptime 變小代表板子重開過。"""
        t = time.time()
        while time.time() - t < limit:
            s, _ = req({"cmd": "status"}, 2.0)
            if s is None:
                time.sleep(0.3)
                continue
            rebooted = s["uptime_ms"] < last["uptime"]
            last["uptime"] = s["uptime_ms"]
            if rebooted:
                # 重開機後板子的 done 從 0 重新計數
                last["done"] = s["done"]
                return time.time() - t, s, True
            if not s.get("busy") and not s.get("queue"):
                return time.time() - t, s, False
            time.sleep(0.2)
        return None, None, False

    def finished_one(s):
        """動作確實做完：done 加一。"""
        ok = s is not None and s["done"] == last["done"] + 1
        if s is not None:
            last["done"] = s["done"]
        return ok

    results = []
    print("工具定義:", json.dumps(QUAD_TOOL["parameters"]["properties"]["action"]["enum"]))
    for said, args, expect_ok, wait in SCRIPT:
        cmd = tool_call_to_command(args)
        r, ms = req(cmd)
        ok = bool(r and r.get("ok")) == expect_ok
        line = "主人：「%s」→ quad_control(%s) → %s，%.0f ms" % (
            said, json.dumps(args, ensure_ascii=False), json.dumps(r, ensure_ascii=False), ms)
        extra = ""
        if r and r.get("ok") and wait == "stop_after_1.5s":
            time.sleep(1.5)
            r2, ms2 = req(tool_call_to_command({"action": "stop"}))
            dur, s, rebooted = wait_idle()
            stopped = bool(r2 and r2.get("ok") and r2.get("stopping") == args["action"])
            extra = "；1.5 秒後主人：「停！」→ %s，%.0f ms；停妥 %s 秒" % (
                json.dumps(r2, ensure_ascii=False), ms2, "%.1f" % dur if dur is not None else "逾時")
            if rebooted:
                extra += "；板子重開機"
            ok = ok and stopped and dur is not None and not rebooted and finished_one(s)
        elif r and r.get("ok") and wait:
            dur, s, rebooted = wait_idle()
            if rebooted:
                extra = "；板子重開機，動作沒做完"
            elif dur is None:
                extra = "；等待逾時"
            else:
                extra = "；動作完成 %.1f 秒" % dur
            ok = ok and dur is not None and not rebooted and finished_one(s)
        print(("PASS " if ok else "FAIL ") + line + extra)
        results.append(ok)

    r = link.send_raw("this is not json")
    ok = bool(r) and r.get("error") == "invalid json"
    print(("PASS " if ok else "FAIL ") + "格式錯誤的一行 → %s" % json.dumps(r, ensure_ascii=False))
    results.append(ok)

    st, _ = req({"cmd": "status"})
    print("結束狀態:", json.dumps(st, ensure_ascii=False))
    print("模式:", "乾跑（不驅動舵機）" if st.get("dry_run") else "實際驅動舵機")
    # MicroPython 暫時版開機印 reset_cause，Rust 版印 boot, reset_reason=
    resets = [l for _, l in link.logs if "reset_cause" in l or "boot, reset_reason=" in l]
    print("期間板子重開機次數:", len(resets))
    for t, l in link.logs:
        print("  log %.1f %s" % (t - t0, l))
    print("結果: %d/%d 通過" % (sum(results), len(results)))
    sys.exit(0 if all(results) and not resets else 1)


if __name__ == "__main__":
    main()
