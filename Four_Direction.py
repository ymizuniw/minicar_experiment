#this program tests Foward/Backward/Right/Left speed and direction shifting.
#event number of controller and GPIO PIN depends on your environment.


import time, select
from evdev import InputDevice, ecodes
from gpiozero import PWMOutputDevice, DigitalOutputDevice

# =====================
# GPIO (BCM)
# =====================
PWM_PIN   = 24        # 強さ確認用
FWD_PIN   = 17
REV_PIN   = 22
LEFT_PIN  = 14
RIGHT_PIN = 15

pwm   = PWMOutputDevice(PWM_PIN, frequency=1000)
fwd   = DigitalOutputDevice(FWD_PIN)
rev   = DigitalOutputDevice(REV_PIN)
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
stick_x = 0.0   # 左右
stick_y = 0.0   # 前後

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
print("---- 2-axis test start ----")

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

    # ---- 前後（Y） ----
    if stick_y > 0:
        fwd.on(); rev.off()
    elif stick_y < 0:
        fwd.off(); rev.on()
    else:
        fwd.off(); rev.off()

    # ---- 左右（X） ----
    if stick_x > 0:
        right.on(); left.off()
    elif stick_x < 0:
        left.on(); right.off()
    else:
        left.off(); right.off()

    # ---- 強さ（確認用PWM）----
    pwm.value = clamp(max(abs(stick_x), abs(stick_y)), 0.0, 1.0)

    print(
        f"X={stick_x:+.2f} | "
        f"Y={stick_y:+.2f} | "
        f"PWM={pwm.value:.2f}"
    )
