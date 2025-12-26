# Servo right/left single-axis test using evdev

import time, select
from evdev import InputDevice, ecodes
from gpiozero import PWMOutputDevice

# =====================
# GPIO (BCM)
# =====================
SERVO_PIN = 24   # サーボ信号線（1本だけ）

# サーボ用PWM：50Hz
servo = PWMOutputDevice(SERVO_PIN, frequency=50)

# =====================
# パラメータ
# =====================
DEADZONE = 0.1
DT       = 0.02   # 50Hzに近づける

# サーボパルス幅（デューティ比）
# 50Hz → 周期20ms
# 1.0ms / 20ms = 0.05
# 1.5ms / 20ms = 0.075
# 2.0ms / 20ms = 0.10
SERVO_MIN = 0.05
SERVO_CENTER = 0.075
SERVO_MAX = 0.10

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
print("---- Servo RIGHT / LEFT test start ----")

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

    # ---- サーボ角度計算 ----
    # stick_x=-1 → 左, 0 → 中央, +1 → 右
    duty = SERVO_CENTER + stick_x * (SERVO_MAX - SERVO_CENTER)
    duty = clamp(duty, SERVO_MIN, SERVO_MAX)

    servo.value = duty

    print(f"stick_x={stick_x:+.2f} servo_duty={duty:.3f}")
