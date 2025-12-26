#this program tests Right/Left Direction shifting.
#event number of controller and GPIO PIN depends on your environment.

import time, select
from evdev import InputDevice, ecodes
from gpiozero import PWMOutputDevice, DigitalOutputDevice

# =====================
# GPIO (BCM)
# =====================
PWM_PIN   = 24     # 強さ確認用（任意）
LEFT_PIN  = 17     # LEFT
RIGHT_PIN = 22     # RIGHT

pwm   = PWMOutputDevice(PWM_PIN, frequency=1000)
left  = DigitalOutputDevice(LEFT_PIN)
right = DigitalOutputDevice(RIGHT_PIN)

# =====================
# パラメータ
# =====================
DEADZONE = 0.1
DT       = 0.05

# =====================
# 状態
# =====================
stick_x = 0.0

# =====================
# util
# =====================
def clamp(v, lo, hi):
    return max(lo, min(hi, v))

# =====================
# evdev
# =====================
dev = InputDevice('/dev/input/event7')
dev.grab()

print("Controller:", dev.name)
print("---- RIGHT / LEFT test start ----")

last = time.time()

# =====================
# main loop
# =====================
while True:
    # ---- input (non-blocking) ----
    r, _, _ = select.select([dev], [], [], 0)
    if r:
        for e in dev.read():
            if e.type == ecodes.EV_ABS and e.code == ecodes.ABS_X:
                stick_x = clamp(e.value / 32767.0, -1.0, 1.0)
                if abs(stick_x) < DEADZONE:
                    stick_x = 0.0

    # ---- fixed update ----
    now = time.time()
    if now - last < DT:
        time.sleep(0.001)
        continue
    last = now

    # ---- RIGHT / LEFT logic ----
    if stick_x > 0:
        right.on()
        left.off()
        pwm.value = abs(stick_x)
    elif stick_x < 0:
        left.on()
        right.off()
        pwm.value = abs(stick_x)
    else:
        left.off()
        right.off()
        pwm.value = 0.0

    print(f"stick_x={stick_x:+.2f} pwm={pwm.value:.2f}")
