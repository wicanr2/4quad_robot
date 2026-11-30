# 暫時版指令伺服器（MicroPython），Rust 韌體完成前使用。協定見 docs/03-liangliang-relay.md：一行一個 JSON。
# USB 序列：讀寫 stdin/stdout，不需認證。Wi-Fi：TCP 9001，第一行必須是 {"cmd":"auth","token":...}。
# 動作沿用原廠 quad.py（AniPython/quad-mpy，Apache-2.0），由背景執行緒一個步態週期一個週期地跑，
# 每個週期之間檢查 stop。
import json
import sys
import time
import _thread
import machine
import network
import socket

import quad as vendor_quad

FW = "mpy-interim-0.1"
PINS = (12, 16, 25, 18, 13, 17, 26, 19)  # index 0..7
PORT = 9001
MAX_STEPS = 6
QUEUE_MAX = 4
HOSTNAME = "quad"

# 乾跑模式下每個動作的模擬時間（ms），取原廠 quad.py 的預設週期。
# 有 steps 的是每步時間；hello、scared、home 是整個動作的時間
DRY_MS = {
    "forward": 800, "backward": 800, "turn_left": 1000, "turn_right": 1000,
    "omni_walk": 1000, "dance": 2000, "front_back": 1000, "moonwalk": 2000,
    "up_down": 2000, "push_up": 2000, "wave_hand": 2000, "hide": 2000,
    "hello": 2000, "scared": 2600, "home": 500,
}

# 指令名 -> (原廠方法名, 是否接受 steps)
ACTIONS = {
    "forward": ("forward", True),
    "backward": ("backward", True),
    "turn_left": ("turn_L", True),
    "turn_right": ("turn_R", True),
    "omni_walk": ("omni_walk", True),
    "dance": ("dance", True),
    "front_back": ("front_back", True),
    "moonwalk": ("moonwalk_L", True),
    "up_down": ("up_down", True),
    "push_up": ("push_up", True),
    "wave_hand": ("wave_hand", True),
    "hide": ("hide", True),
    "hello": ("hello", False),
    "scared": ("scared", False),
    "home": ("home", False),
}


class _DryDone(Exception):
    pass


def log(*args):
    print("#", *args)


class Robot:
    def __init__(self):
        self.q = vendor_quad.Quad()
        self.q._servo_pins = list(PINS)
        self.lock = _thread.allocate_lock()
        self.queue = []
        self.current = None
        self.stop_flag = False
        self.done = 0
        self.errors = 0
        self.t0 = time.ticks_ms()
        self.wlan = None
        self.dry_run = False

    def attach_staggered(self):
        # USB 供電下避免 8 顆舵機同時起動：未接上的逐顆接上，間隔 150 ms
        for i, s in enumerate(self.q._servo):
            if not s._servo.attached():
                s.attach(PINS[i])
                time.sleep_ms(150)
        self.q.setRestState(False)

    def worker(self):
        while True:
            job = None
            with self.lock:
                if self.queue:
                    job = self.queue.pop(0)
                    self.current = job[0]
                    self.stop_flag = False
            if job is None:
                time.sleep_ms(20)
                continue
            name, steps = job
            meth, has_steps = ACTIONS[name]
            log("start", name, steps, "dry" if self.dry_run else "")
            t = time.ticks_ms()
            try:
                if self.dry_run:
                    self.dry_motion(name, steps if has_steps else 1)
                    raise _DryDone
                fn = getattr(self.q, meth)
                if has_steps:
                    for _ in range(steps):
                        if self.stop_flag:
                            break
                        fn(steps=1)
                else:
                    fn()
                if self.stop_flag:
                    self.q.home()
            except _DryDone:
                pass
            except Exception as e:
                self.errors += 1
                log("error", name, repr(e))
            log("end", name, time.ticks_diff(time.ticks_ms(), t), "ms")
            with self.lock:
                self.current = None
                self.done += 1

    def dry_motion(self, name, steps):
        # 不驅動舵機，只依 DRY_MS 計時；每 20 ms 檢查 stop，停下時模擬回站姿的 500 ms
        for _ in range(steps):
            end = time.ticks_add(time.ticks_ms(), DRY_MS[name])
            while time.ticks_diff(end, time.ticks_ms()) > 0:
                if self.stop_flag:
                    time.sleep_ms(500)
                    return
                time.sleep_ms(20)

    def status(self):
        s = {
            "ok": True,
            "fw": FW,
            "busy": self.current is not None,
            "current": self.current,
            "queue": [j[0] for j in self.queue],
            "done": self.done,
            "errors": self.errors,
            "uptime_ms": time.ticks_diff(time.ticks_ms(), self.t0),
            "dry_run": self.dry_run,
        }
        if self.wlan and self.wlan.isconnected():
            s["ip"] = self.wlan.ifconfig()[0]
            s["rssi"] = self.wlan.status("rssi")
        return s

    def handle(self, obj):
        cmd = obj.get("cmd")
        if cmd == "ping":
            return {"ok": True}
        if cmd == "status":
            return self.status()
        if cmd == "action":
            name = obj.get("name")
            if name not in ACTIONS:
                return {"ok": False, "error": "unknown action", "actions": sorted(ACTIONS)}
            steps = obj.get("steps", 2)
            if not isinstance(steps, int) or not 1 <= steps <= MAX_STEPS:
                return {"ok": False, "error": "steps must be 1..%d" % MAX_STEPS}
            with self.lock:
                if len(self.queue) >= QUEUE_MAX:
                    return {"ok": False, "error": "queue full"}
                self.queue.append((name, steps))
                pos = len(self.queue)
            return {"ok": True, "queued": name, "steps": steps, "position": pos}
        if cmd == "stop":
            with self.lock:
                dropped = [j[0] for j in self.queue]
                self.queue = []
                running = self.current
                if running:
                    self.stop_flag = True
            return {"ok": True, "stopping": running, "dropped": dropped}
        if cmd == "mode":
            if "dry_run" in obj:
                if self.current is not None:
                    return {"ok": False, "error": "busy"}
                self.dry_run = bool(obj["dry_run"])
            return {"ok": True, "dry_run": self.dry_run}
        if cmd == "servo":
            # 校正用：單顆舵機轉到絕對角度。忙碌時拒絕
            i, deg = obj.get("index"), obj.get("deg")
            if not isinstance(i, int) or not 0 <= i < 8 or not isinstance(deg, int):
                return {"ok": False, "error": "need index 0..7 and integer deg"}
            if self.current is not None:
                return {"ok": False, "error": "busy"}
            if self.dry_run:
                return {"ok": True, "index": i, "deg": max(0, min(180, deg)), "dry_run": True}
            deg = max(0, min(180, deg))
            s = self.q._servo[i]
            if not s._servo.attached():
                s.attach(PINS[i])
            s.SetPosition(deg)
            return {"ok": True, "index": i, "deg": deg}
        return {"ok": False, "error": "unknown cmd"}

    def handle_line(self, line):
        try:
            obj = json.loads(line)
            if not isinstance(obj, dict):
                raise ValueError
        except Exception:
            return {"ok": False, "error": "invalid json"}
        r = self.handle(obj)
        if "id" in obj:
            r["id"] = obj["id"]
        return r

    def serve_tcp(self, token):
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("0.0.0.0", PORT))
        srv.listen(1)
        log("tcp listening", PORT)
        while True:
            c, addr = srv.accept()
            log("tcp client", addr[0])
            try:
                self.serve_client(c, token)
            except Exception as e:
                log("tcp error", repr(e))
            c.close()

    def serve_client(self, c, token):
        c.settimeout(120)
        first = c.readline()
        try:
            auth = json.loads(first)
        except Exception:
            auth = {}
        if auth.get("cmd") != "auth" or auth.get("token") != token:
            time.sleep(1)
            c.write(b'{"ok": false, "error": "auth"}\n')
            return
        c.write(b'{"ok": true, "auth": true}\n')
        while True:
            line = c.readline()
            if not line:
                return
            if len(line) > 1024:
                c.write(b'{"ok": false, "error": "line too long"}\n')
                return
            c.write((json.dumps(self.handle_line(line)) + "\n").encode())

    def serve_usb(self):
        log("usb ready")
        while True:
            line = sys.stdin.readline()
            if line and line.strip():
                print(json.dumps(self.handle_line(line)))


def connect_wifi(cfg):
    network.hostname(HOSTNAME)
    wlan = network.WLAN(network.STA_IF)
    wlan.active(True)
    if not wlan.isconnected():
        wlan.connect(cfg["ssid"], cfg["password"])
        t = time.ticks_ms()
        while not wlan.isconnected() and time.ticks_diff(time.ticks_ms(), t) < 20000:
            time.sleep_ms(200)
    log("wifi", wlan.isconnected(), wlan.ifconfig()[0] if wlan.isconnected() else "-")
    return wlan


def network_task(robot, cfg):
    # 背景連 Wi-Fi，連上後在同一條執行緒跑 TCP 伺服器；USB 介面不必等它
    robot.wlan = connect_wifi(cfg)
    if cfg.get("token") and robot.wlan.isconnected():
        robot.serve_tcp(cfg["token"])


def main():
    robot = Robot()
    _thread.stack_size(8192)
    _thread.start_new_thread(robot.worker, ())
    try:
        cfg = json.load(open("wifi.json"))
    except Exception:
        cfg = {}
    if cfg.get("ssid"):
        _thread.start_new_thread(network_task, (robot, cfg))
    log("reset_cause", machine.reset_cause(), FW)
    robot.serve_usb()
