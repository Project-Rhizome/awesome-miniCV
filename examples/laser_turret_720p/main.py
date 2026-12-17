"""minorCV Turnkey Example 1: HD 720p Zero-FB Sub-Pixel Laser / Hotspot Turret.

Uses Mode B Zero-Framebuffer DCMI line-streaming (20 KB RAM vs 921 KB full frame!)
to track a bright laser spot at 1280x720 with 3x3 weighted sub-pixel precision,
driving two conflict-free hardware PWM servos (P9=Pan TIM4_CH3, P1=Tilt TIM12_CH1).

Deploy to Bank 2 Flash (autostarts on power-up):
  - Recommended: paste this file into `tools/live_web.py` ("Bank2 Flash main.py")
    and click "烧录到 Bank2 Flash"; OR
  - From REPL (Ctrl-E paste mode): `import storage; storage.save_main('''...''')`
    (Note: minorCV has no VFS / `open()` builtin — use `storage.save_main(str)`).
"""

import csi
import machine
import time

# --- Hardware Wiring (100% conflict-free even with 1.8" LCD + COM6 active) ---
SERVO_PAN_PIN  = "P9"   # PD14 -> TIM4_CH3
SERVO_TILT_PIN = "P1"   # PB14 -> TIM12_CH1

# --- Optical & Control Parameters ---
EXPOSURE_US    = 2000   # Low manual exposure suppresses ambient background
MIN_LUMA       = 180    # Threshold (0..255) for laser / bright spot
KP_PAN         = 0.35   # Servo us per pixel error
KP_TILT        = 0.35
KD_PAN         = 0.08
KD_TILT        = 0.08
EMA_ALPHA      = 0.45   # Sub-pixel exponential smoothing factor

pan_us  = 1500.0
tilt_us = 1500.0
prev_ex = 0.0
prev_ey = 0.0
fx = 640.0
fy = 360.0
locked = False

csi.init()
# Warm up HD 1280x720 output config ONCE first so MT9M114 CHANGE_CONFIG does not
# reset manual exposure/gain registers on the first streaming frame!
try:
    csi.stream_find_peak(min_luma=MIN_LUMA, framesize=csi.HD, pixformat=csi.GRAYSCALE)
except OSError:
    pass
csi.set_auto_exposure(False, exposure_us=EXPOSURE_US)
csi.set_auto_gain(False, gain_db=0)
csi.set_auto_whitebal(False)

pwm_pan  = machine.PWM(SERVO_PAN_PIN, freq=50, duty_us=1500)
pwm_tilt = machine.PWM(SERVO_TILT_PIN, freq=50, duty_us=1500)
led_ok   = machine.LED(2)   # Green: locked on target
wdt      = machine.WDT(timeout=2000)

last_log = time.ticks_ms()
frames = 0

while True:
    wdt.feed()
    try:
        pk = csi.stream_find_peak(min_luma=MIN_LUMA, framesize=csi.HD, pixformat=csi.GRAYSCALE)
    except OSError:
        continue
    frames += 1

    if pk is not None:
        led_ok.on()
        if not locked:
            fx = pk["x"]
            fy = pk["y"]
            prev_ex = fx - 640.0
            prev_ey = fy - 360.0
            locked = True
        else:
            fx = EMA_ALPHA * pk["x"] + (1.0 - EMA_ALPHA) * fx
            fy = EMA_ALPHA * pk["y"] + (1.0 - EMA_ALPHA) * fy

        ex = fx - 640.0
        ey = fy - 360.0
        pan_us  = max(600.0, min(2400.0, pan_us  - (KP_PAN  * ex + KD_PAN  * (ex - prev_ex))))
        tilt_us = max(600.0, min(2400.0, tilt_us + (KP_TILT * ey + KD_TILT * (ey - prev_ey))))
        prev_ex = ex
        prev_ey = ey

        pwm_pan.duty_us(int(pan_us))
        pwm_tilt.duty_us(int(tilt_us))
    else:
        locked = False
        led_ok.off()

    now = time.ticks_ms()
    if time.ticks_diff(now, last_log) >= 500:
        st = csi.stream_stats()
        if pk is not None:
            print("LASER|x=%.2f y=%.2f peak=%d pan=%d tilt=%d us=%d ovr=%d" % (
                fx, fy, pk["peak"], int(pan_us), int(tilt_us), st["total_us"], st["overruns"]
            ))
        else:
            print("LASER|lost frames=%d us=%d ovr=%d" % (frames, st["total_us"], st["overruns"]))
        last_log = now
