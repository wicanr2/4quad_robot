# 對照實驗：同 pwm_control_test.py，但建構 PWM 時不帶 duty_ns，建好後再設定
# USB 供電下避免電壓驟降：一次只動一顆、每 15 ms 轉 1 度。
# 第 i 顆從 90 度往 +25 度擺 i+1 次，之後停在 90 度保持出力，全部跑完時 8 顆都在 90 度。
from machine import Pin, PWM
import time

PINS = [4, 14, 21, 22, 23, 27, 32, 33]  # 對照組：沒接舵機的 GPIO
SWING = 25
STEP_MS = 15

def pulse_ns(deg):
    deg = max(0, min(180, deg))
    return int((500 + deg * 2000 / 180) * 1000)

def ramp(pwm, a, b):
    d = 1 if b > a else -1
    for deg in range(a, b + d, d):
        pwm.duty_ns(pulse_ns(deg))
        time.sleep_ms(STEP_MS)

time.sleep(3)
held = []
for i, gpio in enumerate(PINS):
    print("index", i, "gpio", gpio, "swings", i + 1)
    pwm = PWM(Pin(gpio), freq=50)
    pwm.duty_ns(pulse_ns(90))
    time.sleep_ms(500)
    for _ in range(i + 1):
        ramp(pwm, 90, 90 + SWING)
        time.sleep_ms(200)
        ramp(pwm, 90 + SWING, 90)
        time.sleep_ms(300)
    held.append(pwm)
    time.sleep(2)
print("done, all at 90")
