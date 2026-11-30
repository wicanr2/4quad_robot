"""送一串指令行，每行之後錄一段時間的序列埠輸出（含 log），每行加經過秒數。
用法: serial_send.py <port> <每行等待秒數> <行1> [<行2> ...]"""
import sys, time, serial
s = serial.Serial(sys.argv[1], 115200, timeout=0.05)
wait = float(sys.argv[2])
t0 = time.time(); buf = b""
def pump(sec):
    global buf
    end = time.time() + sec
    while time.time() < end:
        buf += s.read(4096)
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            t = line.decode("utf-8", "replace").rstrip()
            if t and "wifi: 掃到" not in t:
                print("%7.2f %s" % (time.time() - t0, t), flush=True)
pump(1.0)
for cmd in sys.argv[3:]:
    print("%7.2f >>> %s" % (time.time() - t0, cmd), flush=True)
    s.write(cmd.encode() + b"\n")
    pump(wait)
