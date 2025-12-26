import csv
import time
import select
from evdev import InputDevice, ecodes
from gpiozero import PWMOutputDevice, DigitalOutputDevice

# =====================
# LOG SWITCHES
# =====================
LOG_HB    = True    # 制御ループ生存確認
LOG_EVENT = True    # 入力イベント
LOG_STATE = True    # モード/ロック/ブレーキ状態
LOG_DEBUG = False   # 数値デバッグ（騒がしい）

def log_hb(msg):
    if LOG_HB:
        print(msg)

def log_event(msg):
    if LOG_EVENT:
        print(msg)

def log_state(msg):
    if LOG_STATE:
        print(msg)

def log_debug(msg):
    if LOG_DEBUG:
        print(msg)

# =====================
# CSV LOG
# =====================
log_file = open("drive_log.csv", "w", newline="")
csv_writer = csv.writer(log_file)
csv_writer.writerow([
    "time",
    "dt",
    "drive_mode",
    "mode_locked",
    "brake_pressed",
    "brake_hold_s",
    "brake_factor",
    "stick_x",
    "stick_y",
    "speed",
    "throttle",
    "servo"
])
start_time = time.monotonic()

# =====================
# GPIO (BCM, 仮)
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
# PARAMETERS
# =====================
ACCEL_GAIN  = 5.0
COAST_DECEL = 1.5
MAX_SPEED   = 1.0

BRAKE_DECEL_BASE = 6.0
BRAKE_DECEL_MAX  = 18.0
BRAKE_RAMP_SEC   = 1.0
BRAKE_MIN_HOLD   = 0.03

THROTTLE_MIN = 0.08
THROTTLE_MAX = 0.60

DT = 0.05
DEADZONE = 0.1
INPUT_TIMEOUT = 0.5
SPEED_EPS = 0.02

STEER_GAIN  = 1.0
STEER_LIMIT = 0.7
STEER_EXP   = 1.2
STEER_SPEED_ATTENUATION = 0.5

SERVO_MIN    = 0.05
SERVO_CENTER = 0.075
SERVO_MAX    = 0.10

# =====================
# DRIVE MODE
# =====================
MODE_NEUTRAL = 0
MODE_FWD     = 1
MODE_REV     = -1

drive_mode = MODE_NEUTRAL
mode_locked = False

# =====================
# CONTROLLER MAP (仮)
# =====================
BTN_MODE_FWD = ecodes.BTN_A     # 発進前のみ
BTN_MODE_REV = ecodes.BTN_B     # 発進前のみ
BTN_BRAKE    = ecodes.BTN_TL    # 長押しブレーキ
BTN_UNLOCK   = ecodes.BTN_X     # ロック解除（停止中）

# =====================
# STATE
# =====================
stick_x = 0.0
stick_y = 0.0
speed   = 0.0

brake_pressed = False
brake_press_start_ts = None
brake_hold_s = 0.0

last_input_ts = start_time
last_update   = start_time

# =====================
# UTILS
# =====================
def clamp(v, lo, hi):
    return max(lo, min(hi, v))

def sign(v):
    return 1 if v > 0 else -1 if v < 0 else 0

def compute_brake_decel(hold_s: float) -> float:
    t = clamp(hold_s / BRAKE_RAMP_SEC, 0.0, 1.0)
    return BRAKE_DECEL_BASE + (BRAKE_DECEL_MAX - BRAKE_DECEL_BASE) * t

# =====================
# INPUT DEVICE
# =====================
dev = InputDevice("/dev/input/event7")
dev.grab()

print("Controller:", dev.name)
print("==== Drive Control (mode lock + hold brake + logging) ====")

# =====================
# MAIN LOOP
# =====================
try:
    while True:
        r, _, _ = select.select([dev], [], [], 0)
        if r:
            for e in dev.read():
                last_input_ts = time.monotonic()

                # ---------- BUTTONS ----------
                if e.type == ecodes.EV_KEY:
                    log_event(f"[KEY] code={e.code} value={e.value}")

                    if e.value == 1:
                        # mode select (発進前のみ)
                        if not mode_locked and speed == 0.0:
                            if e.code == BTN_MODE_FWD:
                                drive_mode = MODE_FWD
                                log_state("[MODE] FWD selected")
                            elif e.code == BTN_MODE_REV:
                                drive_mode = MODE_REV
                                log_state("[MODE] REV selected")

                        # unlock
                        if e.code == BTN_UNLOCK and speed == 0.0:
                            mode_locked = False
                            log_state("[LOCK] unlocked")

                    # brake press / release
                    if e.code == BTN_BRAKE:
                        if e.value == 1 and not brake_pressed:
                            brake_pressed = True
                            brake_press_start_ts = time.monotonic()
                            log_state("[BRAKE] pressed")
                        elif e.value == 0 and brake_pressed:
                            brake_pressed = False
                            brake_press_start_ts = None
                            brake_hold_s = 0.0
                            log_state("[BRAKE] released")

                # ---------- STICKS ----------
                if e.type == ecodes.EV_ABS:
                    if e.code == ecodes.ABS_X:
                        stick_x = clamp(e.value / 32767.0, -1.0, 1.0)
                        if abs(stick_x) < DEADZONE:
                            stick_x = 0.0
                        log_event(f"[ABS_X] {stick_x:.2f}")

                    elif e.code == ecodes.ABS_Y:
                        stick_y = clamp(-e.value / 32767.0, 0.0, 1.0)
                        if stick_y < DEADZONE:
                            stick_y = 0.0
                        log_event(f"[ABS_Y] {stick_y:.2f}")

        now = time.monotonic()

        # ---------- FAIL SAFE ----------
        if now - last_input_ts > INPUT_TIMEOUT:
            stick_x = 0.0
            stick_y = 0.0
            brake_pressed = False
            brake_press_start_ts = None
            brake_hold_s = 0.0

        # ---------- FIXED UPDATE ----------
        dt = now - last_update
        if dt < DT:
            time.sleep(0.001)
            continue
        last_update = now

        # brake hold time
        if brake_pressed and brake_press_start_ts:
            brake_hold_s = max(0.0, now - brake_press_start_ts)
            if brake_hold_s < BRAKE_MIN_HOLD:
                brake_hold_s = 0.0
        else:
            brake_hold_s = 0.0

        # ---------- SPEED MODEL ----------
        target_speed = stick_y * MAX_SPEED

        if brake_pressed:
            speed -= compute_brake_decel(brake_hold_s) * dt
        elif stick_y > 0.0:
            if speed < target_speed:
                speed += ACCEL_GAIN * dt
            else:
                speed -= COAST_DECEL * dt
        else:
            speed -= COAST_DECEL * dt

        speed = clamp(speed, 0.0, MAX_SPEED)
        if speed < SPEED_EPS:
            speed = 0.0

        # lock after start
        if not mode_locked and drive_mode != MODE_NEUTRAL and speed > 0.0:
            mode_locked = True
            log_state("[LOCK] drive mode locked")

        # ---------- DIRECTION ----------
        if drive_mode == MODE_FWD and speed > 0:
            fwd.on(); rev.off()
        elif drive_mode == MODE_REV and speed > 0:
            fwd.off(); rev.on()
        else:
            fwd.off(); rev.off()

        # ---------- THROTTLE ----------
        if speed > 0 and drive_mode != MODE_NEUTRAL:
            throttle.value = clamp(speed, THROTTLE_MIN, THROTTLE_MAX)
        else:
            throttle.value = 0.0

        # ---------- STEERING ----------
        steer = sign(stick_x) * (abs(stick_x) ** STEER_EXP)
        steer = clamp(steer * STEER_GAIN, -STEER_LIMIT, STEER_LIMIT)
        steer *= (1.0 - STEER_SPEED_ATTENUATION * (speed / MAX_SPEED if MAX_SPEED else 0.0))

        servo.value = clamp(
            SERVO_CENTER + steer * (SERVO_MAX - SERVO_CENTER),
            SERVO_MIN,
            SERVO_MAX
        )

        # ---------- HEARTBEAT ----------
        if int((now - start_time) * 2) != int((now - dt - start_time) * 2):
            log_hb(
                f"[HB] t={now-start_time:.2f}s "
                f"mode={drive_mode} lock={mode_locked} "
                f"spd={speed:.2f} thr={throttle.value:.2f}"
            )

        # ---------- CSV ----------
        brake_factor = clamp(brake_hold_s / BRAKE_RAMP_SEC, 0.0, 1.0)
        csv_writer.writerow([
            round(now - start_time, 3),
            round(dt, 4),
            drive_mode,
            int(mode_locked),
            int(brake_pressed),
            round(brake_hold_s, 3),
            round(brake_factor, 3),
            round(stick_x, 3),
            round(stick_y, 3),
            round(speed, 3),
            round(throttle.value, 3),
            round(servo.value, 3)
        ])

except KeyboardInterrupt:
    print("\nStopping...")

finally:
    throttle.value = 0.0
    fwd.off()
    rev.off()
    servo.value = SERVO_CENTER
    log_file.close()
