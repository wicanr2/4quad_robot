# 對照實驗：不碰 PWM 與 Wi-Fi，每 0.5 秒印一次經過時間
import time
t0 = time.ticks_ms()
for n in range(80):
    print("tick", n, time.ticks_diff(time.ticks_ms(), t0))
    time.sleep_ms(500)
print("done")
