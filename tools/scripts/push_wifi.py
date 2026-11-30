"""在容器內讀 device.env 的 WIFI_SSID、WIFI_PASSWORD、QUAD_CONTROL_TOKEN，寫成板上的 wifi.json。
密碼只經過容器內的暫存檔，不印出。用法: push_wifi.py <device.env> <port>"""
import json, os, subprocess, sys, tempfile

def load_env(path):
    env = {}
    for line in open(path, encoding="utf-8"):
        line = line.rstrip("\n")
        if not line or line.lstrip().startswith("#") or "=" not in line:
            continue
        k, v = line.split("=", 1)
        if len(v) >= 2 and v[0] == v[-1] and v[0] in "\"'":
            v = v[1:-1]
        env[k.strip()] = v
    return env

env = load_env(sys.argv[1])
cfg = {"ssid": env["WIFI_SSID"], "password": env["WIFI_PASSWORD"], "token": env.get("QUAD_CONTROL_TOKEN", "")}
fd, tmp = tempfile.mkstemp(suffix=".json")
with os.fdopen(fd, "w") as f:
    json.dump(cfg, f)
try:
    subprocess.run(["mpremote", "connect", sys.argv[2], "fs", "cp", tmp, ":wifi.json"], check=True,
                   stdout=subprocess.DEVNULL)
finally:
    os.remove(tmp)
print("wifi.json 已寫入，SSID:", cfg["ssid"], "token:", "有" if cfg["token"] else "無")
