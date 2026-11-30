# 在板上執行：讀 wifi.json，以 STA 模式連線，印出 IP 與訊號強度
import json, network, time

cfg = json.load(open("wifi.json"))
wlan = network.WLAN(network.STA_IF)
wlan.active(True)
if not wlan.isconnected():
    wlan.connect(cfg["ssid"], cfg["password"])
    t0 = time.ticks_ms()
    while not wlan.isconnected() and time.ticks_diff(time.ticks_ms(), t0) < 20000:
        time.sleep_ms(200)
print("connected", wlan.isconnected(), "status", wlan.status())
if wlan.isconnected():
    ip, mask, gw, dns = wlan.ifconfig()
    print("ip", ip, "mask", mask, "gw", gw, "rssi", wlan.status("rssi"))
