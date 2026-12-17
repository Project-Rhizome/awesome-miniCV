"""minorCV Turnkey Example 2: Sub-Millisecond 3-Band Multi-ROI Line Follower.

Evaluates 3 horizontal ROI bands (far / mid / near) in < 1 ms total on STM32H743
@ 480 MHz, detects straight lines, sharp curves, and cross junctions, outputs
CRC16-protected binary packets over UART (`0xAA55`, CMD 0x11), and optionally
renders a real-time HUD on the 1.8" ST7735 LCD.
"""

import csi
import lcd
import machine
import math
import proto
import time

ENABLE_LCD = True

# Bright line on dark track (adjust for dark line on bright floor: (0, 70))
LINE_TH = [(160, 255)]

# 3 weighted horizontal ROI bands on QVGA 320x240: (x, y, w, h, weight)
BANDS = (
    (0,  40, 320, 50, 0.20),  # Far lookahead
    (0, 110, 320, 50, 0.35),  # Mid band
    (0, 180, 320, 50, 0.45),  # Near band (highest weight)
)

csi.init()
csi.set_pixformat(csi.GRAYSCALE)
csi.set_framesize(csi.QVGA)
csi.set_auto_whitebal(False)

if ENABLE_LCD:
    lcd.init(rotation=2)

led = machine.LED(2)
wdt = machine.WDT(timeout=2000)

while True:
    wdt.feed()
    try:
        img = csi.snapshot()
    except OSError:
        continue
    seq = csi.frame_seq()
    t0 = time.ticks_us()

    weighted_err = 0.0
    weight_sum   = 0.0
    best_line    = None
    wide_bands   = 0

    for x, y, w, h, weight in BANDS:
        ln = img.get_regression(LINE_TH, roi=(x, y, w, h))
        if ln is None:
            continue
        # Symmetric cross junctions have high pixel density even when PCA anisotropy drops
        if ln["pixels"] > (w * h) // 3:
            wide_bands += 1
        if ln["magnitude"] >= 20:
            mid_x = 0.5 * (ln["x1"] + ln["x2"])
            err = (mid_x - 160.0) / 160.0  # Normalized [-1.0, +1.0]
            weighted_err += err * weight
            weight_sum   += weight
            best_line     = ln
            if ENABLE_LCD:
                img.draw_cross(int(mid_x), y + h // 2, size=5, color=255)

    alg_us = time.ticks_diff(time.ticks_us(), t0)

    if weight_sum > 0.0 and best_line is not None:
        led.on()
        steer = weighted_err / weight_sum
        junction = (wide_bands >= 2)
        proto.send_line(best_line, seq=seq, width=320, height=240)
        if (seq % 30) == 0:
            angle_deg = math.atan2(steer, 1.0) * (180.0 / math.pi)
            print("LINE|steer=%.3f deg=%.1f junc=%d us=%d" % (steer, angle_deg, int(junction), alg_us))
    else:
        led.off()

    if ENABLE_LCD:
        lcd.display(img)
