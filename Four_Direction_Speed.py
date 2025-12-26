# this program tests Forward / Backward with speed model
# and Right / Left with direct direction control.

import time, select
from evdev import InputDevice, ecodes
from gpiozero import PWMOutputDevice, DigitalOutputDevice

# =====================
# GPIO (BCM)
# =====================
PWM_PIN   = 24        # 前後スロットル（確認用）
FWD_PIN   = 17
REV_PIN   = 22
LEFT_PIN  = 15
RIGHT_PIN = 14

pwm   = PWMOutputDevice(PWM_PIN, frequency=1000)
fwd   = DigitalOutputDevice(FWD_PIN)
rev   = DigitalOutputDevice(REV_PIN)
left  = DigitalOutputDevice(LEFT_PIN)
right = DigitalOutputDevice(RIGHT_PIN)

# =====================
# パラメータ
# =====================
ACCEL_GAIN = 5.0
DECEL      = 4.0
MAX_SPEED  = 1.0      # PWM正規化前提
DEADZONE   = 0.1
DT         = 0.05

# =====================
# 状態
# =====================
stick_x = 0.0         # 左右（即時）
stick_y = 0.0         # 前後入力
speed   = 0.0         # 前後速度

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
print("---- 2-axis + speed model test ----")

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

    # ---- 左右方向（即時） ----
    if stick_x > 0:
        right.on(); left.off()
    elif stick_x < 0:
        left.on(); right.off()
    else:
        left.off(); right.off()

    # ---- PWM（前後速度ベース）----
    pwm.value = abs(speed)

    print(
        f"X={stick_x:+.2f} | "
        f"Y={stick_y:+.2f} | "
        f"Speed={speed:+.2f} | "
        f"PWM={pwm.value:.2f}"
    )
