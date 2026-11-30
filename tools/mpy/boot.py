# 開機時把 8 個舵機訊號腳拉低。沒有脈衝時舵機不出力，避免浮接雜訊讓舵機抖動耗電。
from machine import Pin

for _g in (12, 16, 25, 18, 13, 17, 26, 19):
    Pin(_g, Pin.OUT, value=0)
del _g
