"""9600 鮑率被動錄序列埠，列出可讀的文字行與時間。用法: serial_count.py <port> <秒數>"""
import sys, time, serial
s = serial.Serial(sys.argv[1], 9600, timeout=0.2)
s.dtr = False
s.rts = False
t0 = time.time(); end = t0 + float(sys.argv[2]); line = b""
while time.time() < end:
    for b in s.read(4096):
        line += bytes([b])
        if b == 10:
            txt = line.decode("utf-8", "replace").strip()
            if txt and sum(c.isprintable() for c in txt) > 0.8 * len(txt):
                print("%6.2f %s" % (time.time() - t0, txt))
            line = b""
