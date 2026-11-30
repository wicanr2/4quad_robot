"""不重置裝置，錄 115200 鮑率序列埠，每行加上經過秒數。用法: serial_monitor.py <port> <秒數>
與 mpremote 相同，用 pyserial 預設的 DTR/RTS 開埠，不觸發自動重置。"""
import sys, time, serial
s = serial.Serial(sys.argv[1], 115200, timeout=0.1)
t0 = time.time(); end = t0 + float(sys.argv[2]); buf = b""
while time.time() < end:
    buf += s.read(4096)
    while b"\n" in buf:
        line, buf = buf.split(b"\n", 1)
        t = line.decode("utf-8", "replace").rstrip()
        if t:
            print("%7.2f %s" % (time.time() - t0, t), flush=True)
