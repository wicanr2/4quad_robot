"""被動錄 115200 鮑率序列埠，只列出開機訊息與時間，用來量重開機的間隔。
用法: reset_watch.py <port> <秒數>。開埠時會因 DTR/RTS 重置一次。"""
import sys, time, serial
s = serial.Serial(sys.argv[1], 115200, timeout=0.1)
s.dtr = False
s.rts = False
t0 = time.time(); end = t0 + float(sys.argv[2]); line = b""
while time.time() < end:
    for b in s.read(4096):
        line += bytes([b])
        if b == 10:
            t = line.decode("utf-8", "replace").strip()
            if t.startswith(("rst:", "Brownout", "Guru", "MicroPython", "abort", "Backtrace")) or "panic" in t.lower():
                print("%6.2f %s" % (time.time() - t0, t))
            line = b""
