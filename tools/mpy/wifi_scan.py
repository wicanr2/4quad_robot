# 在板上執行：掃描附近 AP，列出 SSID、頻道、RSSI，並標出 wifi.json 指定的那一個
import json, network
want = json.load(open("wifi.json")).get("ssid")
w = network.WLAN(network.STA_IF)
w.active(True)
w.disconnect()
nets = sorted(w.scan(), key=lambda n: -n[3])
print("count", len(nets))
for ssid, bssid, ch, rssi, auth, hidden in nets[:12]:
    s = ssid.decode("utf-8", "replace")
    print("*" if s == want else " ", repr(s), "ch", ch, "rssi", rssi, "auth", auth)
print("target_seen", any(n[0].decode("utf-8", "replace") == want for n in nets))
