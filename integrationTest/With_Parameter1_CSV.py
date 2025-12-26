# Integrated manual control (single-file, parameterized)
# Forward/Backward with speed model + Steering servo

import csv
import time, select
from evdev import InputDevice, ecodes
from gpiozero import PWMOutputDevice, DigitalOutputDevice

#=====================
# CSV LOG
#=====================
log_file = open("drive_log.csv", "w", newline="")
csv_writer = csv.writer(log_file)

csv_writer.writerow([
    "time",
    "dt",
    "stick_x",
    "stick_y",
    "speed",
    "throttle",
    "servo"
])

start_time = time.monotonic()

# =====================
# GPIO (BCM)
# =====================
THROTTLE_PWM = 18
FWD_PIN      = 17
REV_PIN      = 22
SERVO_PIN    = 24

throttle = PWMOutputDevice(THROTTLE_PWM, frequency=1000)
fwd      = DigitalOutputDevice(FWD_PIN)
rev      = DigitalOutputDevice(REV_PIN)
servo    = PWMOutputDevice(SERVO_PIN, frequency=50)

# =====================
# パラメータ
# =====================
ACCEL_GAIN = 5.0
DECEL      = 4.0
BRAKE_DECEL = 8.0
MAX_SPEED  = 1.0

THROTTLE_MIN = 0.08
THROTTLE_MAX = 0.6

DEADZONE = 0.1
DT       = 0.05
INPUT_TIMEOUT = 0.5

# ステアリング
STEER_GAIN  = 1.0
STEER_LIMIT = 0.7
STEER_EXP   = 1.2
STEER_SPEED_ATTENUATION = 0.5

SERVO_MIN    = 0.05
SERVO_CENTER = 0.075
SERVO_MAX    = 0.10

# =====================
# 状態
# =====================
stick_x = 0.0
stick_y = 0.0
speed   = 0.0
last_input_ts = start_time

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

last = start_time

# =====================
# main loop
# =====================
while True:
    # ---- input (non-blocking) ----
    r, _, _ = select.select([dev], [], [], 0)
    if r:
        for e in dev.read():
            if e.type == ecodes.EV_ABS:
                last_input_ts = time.monotonic()

                if e.code == ecodes.ABS_X:
                    stick_x = clamp(e.value / 32767.0, -1.0, 1.0)
                    if abs(stick_x) < DEADZONE:
                        stick_x = 0.0

                elif e.code == ecodes.ABS_Y:
                    stick_y = clamp(-e.value / 32767.0, -1.0, 1.0)
                    if abs(stick_y) < DEADZONE:
                        stick_y = 0.0

    now = time.monotonic()

    # ---- フェイルセーフ ----
    if now - last_input_ts > INPUT_TIMEOUT:
        stick_x = 0.0
        stick_y = 0.0

    # ---- fixed update ----
    dt_actual = now - last
    if dt_actual < DT:
        time.sleep(0.001)
        continue
    last = now

    # =====================
    # 前後：速度モデル
    # =====================
    if stick_y != 0.0:
        speed += stick_y * ACCEL_GAIN * dt_actual
    else:
        dec = BRAKE_DECEL * dt_actual
        if abs(speed) <= dec:
            speed = 0.0
        else:
            speed -= sign(speed) * dec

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
    throttle_cmd = clamp(abs(speed), THROTTLE_MIN, THROTTLE_MAX)
    throttle.value = throttle_cmd if speed != 0 else 0.0

    # =====================
    # 左右：サーボ
    # =====================
    steer = sign(stick_x) * (abs(stick_x) ** STEER_EXP)
    steer *= STEER_GAIN
    steer = clamp(steer, -STEER_LIMIT, STEER_LIMIT)

    speed_ratio = abs(speed) / MAX_SPEED if MAX_SPEED > 0 else 0
    steer *= (1.0 - STEER_SPEED_ATTENUATION * speed_ratio)

    servo_duty = SERVO_CENTER + steer * (SERVO_MAX - SERVO_CENTER)
    servo.value = clamp(servo_duty, SERVO_MIN, SERVO_MAX)

    # print(
    #     f"X={stick_x:+.2f} | "
    #     f"Y={stick_y:+.2f} | "
    #     f"Speed={speed:+.2f} | "
    #     f"Throttle={throttle.value:.2f} | "
    #     f"Servo={servo.value:.3f}"
    # )

    csv_writer.writerow([
        round(time.monotonic() - start_time, 3),
        round(dt_actual, 4),
        round(stick_x, 3),
        round(stick_y, 3),
        round(speed, 3),
        round(throttle.value, 3),
        round(servo.value, 3)
    ])
