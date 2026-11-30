"""以指定鮑率被動錄序列埠原始位元組，輸出十六進位摘要。用法: serial_raw.py <port> <baud> <秒數>"""
import sys, time, serial, collections
port, baud, secs = sys.argv[1], int(sys.argv[2]), float(sys.argv[3])
s = serial.Serial(port, baud, timeout=0.2)
s.dtr = False
s.rts = False
end = time.time() + secs
buf = b""
while time.time() < end:
    buf += s.read(4096)
print("bytes", len(buf))
print("top bytes", collections.Counter(buf).most_common(8))
i = buf.find(b"entry 0x")
seg = buf[i:i + 200] if i >= 0 else buf[:200]
print(seg.hex(" "))
print(repr(seg))
