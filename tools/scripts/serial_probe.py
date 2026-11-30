"""讀序列埠輸出，可選擇先重置晶片或送 Ctrl-C。
用法: serial_probe.py <port> <秒數> [reset|ctrlc]
reset: 經 CH340 的 DTR/RTS 自動重置電路拉 EN，錄下開機 log。"""
import sys, time, serial

port, secs = sys.argv[1], float(sys.argv[2])
mode = sys.argv[3] if len(sys.argv) > 3 else ""
s = serial.Serial(port, 115200, timeout=0.2)
s.dtr = False
s.rts = False
if mode == "reset":
    s.rts = True   # EN 拉低
    time.sleep(0.1)
    s.rts = False
elif mode == "ctrlc":
    s.write(b"\r\x03\x03\r\n")
end = time.time() + secs
buf = b""
while time.time() < end:
    buf += s.read(4096)
sys.stdout.write(buf.decode("utf-8", "replace"))
print("\n[bytes=%d]" % len(buf))
