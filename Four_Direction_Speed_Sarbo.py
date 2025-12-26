# Integrated manual control:
# Forward/Backward with speed model + Steering servo

import time, select
from evdev import InputDevice, ecodes
from gpiozero import PWMOutputDevice, DigitalOutputDevice

# =====================
# GPIO (BCM)
# =====================
THROTTLE_PWM = 18     # ESC / スロットルPWM（推奨：GPIO18）
FWD_PIN      = 17
REV_PIN      = 22
SERVO_PIN    = 24     # ステアリングサーボ

throttle = PWMOutputDevice(THROTTLE_PWM, frequency=1000)
fwd      = DigitalOutputDevice(FWD_PIN)
rev      = DigitalOutputDevice(REV_PIN)

# サーボ：50Hz
servo = PWMOutputDevice(SERVO_PIN, frequency=50)

# =====================
# パラメータ
# =====================
ACCEL_GAIN = 5.0
DECEL      = 4.0
MAX_SPEED  = 1.0

DEADZONE   = 0.1
DT         = 0.05

# サーボ duty（50Hz）
SERVO_MIN    = 0.05
SERVO_CENTER = 0.075
SERVO_MAX    = 0.10

# =====================
# 状態
# =====================
stick_x = 0.0     # steering
stick_y = 0.0     # throttle input
speed   = 0.0     # forward/backward speed

# =====================
# util
# =====================
def clamp(v, lo, hi):
    return max(lo, min(hi, v))

def sign(v):
    return 1 if v > 0 else -1 if v < 0 else 0

# =====================
# evdev
# =====================
dev = InputDevice('/dev/input/event7')
dev.grab()

print("Controller:", dev.name)
print("---- Integrated drive + steering ----")

last = time.time()

# =====================
# main loop
# =====================
while True:
    # ---- input (non-blocking) ----
    r, _, _ = select.select([dev], [], [], 0)
    if r:
        for e in dev.read():
            if e.type == ecodes.EV_ABS:
                if e.code == ecodes.ABS_X:
                    stick_x = clamp(e.value / 32767.0, -1.0, 1.0)
                    if abs(stick_x) < DEADZONE:
                        stick_x = 0.0

                elif e.code == ecodes.ABS_Y:
                    stick_y = clamp(-e.value / 32767.0, -1.0, 1.0)
                    if abs(stick_y) < DEADZONE:
                        stick_y = 0.0

    # ---- fixed update ----
    now = time.time()
    if now - last < DT:
        time.sleep(0.001)
        continue
    last = now

    # =====================
    # 前後：速度モデル
    # =====================
    if stick_y != 0.0:
        speed += stick_y * ACCEL_GAIN * DT
    else:
        speed -= sign(speed) * DECEL * DT

    if abs(speed) < 0.02:
        speed = 0.0

    speed = clamp(speed, -MAX_SPEED, MAX_SPEED)

    # ---- 前後方向 ----
    if speed > 0:
        fwd.on(); rev.off()
    elif speed < 0:
        fwd.off(); rev.on()
    else:
        fwd.off(); rev.off()

    # ---- スロットルPWM ----
    throttle.value = abs(speed)

    # =====================
    # 左右：サーボ
    # =====================
    servo_duty = SERVO_CENTER + stick_x * (SERVO_MAX - SERVO_CENTER)
    servo_duty = clamp(servo_duty, SERVO_MIN, SERVO_MAX)
    servo.value = servo_duty

    print(
        f"X={stick_x:+.2f} | "
        f"Y={stick_y:+.2f} | "
        f"Speed={speed:+.2f} | "
        f"Throttle={throttle.value:.2f} | "
        f"Servo={servo_duty:.3f}"
    )
