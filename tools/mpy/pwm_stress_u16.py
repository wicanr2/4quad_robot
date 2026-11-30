# 對照實驗：在沒接舵機的 GPIO4 以 50 Hz 連續改 300 次 duty（u16 版本），每 30 次印一次
from machine import Pin, PWM
import time
MODE = "u16"
def set_deg(pwm, deg):
    us = 500 + deg * 2000 / 180
    if MODE == "ns":
        pwm.duty_ns(int(us * 1000))
    else:
        pwm.duty_u16(int(us / 20000 * 65535))
pwm = PWM(Pin(4), freq=50)
t0 = time.ticks_ms()
for n in range(300):
    set_deg(pwm, 90 + (n % 50) - 25)
    if n % 30 == 0:
        print(MODE, n, time.ticks_diff(time.ticks_ms(), t0))
    time.sleep_ms(15)
pwm.deinit()
print(MODE, "done")
