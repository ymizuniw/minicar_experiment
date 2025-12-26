#this program tests Foward/Backward speed shifting.
#event number of controller and GPIO PIN depends on your environment.

import time, select
from evdev import InputDevice, ecodes
from gpiozero import PWMOutputDevice, DigitalOutputDevice

# GPIO
pwm = PWMOutputDevice(27)
fwd = DigitalOutputDevice(17)
rev = DigitalOutputDevice(22)

ACCEL_GAIN = 5.0
DECEL = 4.0
MAX_SPEED = 10.0
DEADZONE = 0.1
DT = 0.05

speed = 0.0
stick_y = 0.0

def clamp(v, lo, hi): return max(lo, min(hi, v))
def sign(v): return 1 if v > 0 else -1 if v < 0 else 0

dev = InputDevice('/dev/input/event7')
dev.grab()  # 任意だが安定する

last = time.time()

while True:
    # --- 入力をノンブロッキングで読む ---
    r, _, _ = select.select([dev], [], [], 0)
    if r:
        for e in dev.read():
            if e.type == ecodes.EV_ABS and e.code == ecodes.ABS_Y:
                stick_y = clamp(-e.value / 32767.0, -1.0, 1.0)
                if abs(stick_y) < DEADZONE:
                    stick_y = 0.0

    # --- 物理更新は必ず回る ---
    now = time.time()
    if now - last < DT:
        time.sleep(0.001)
        continue
    last = now

    if stick_y != 0.0:
        speed += stick_y * ACCEL_GAIN * DT
    else:
        speed -= sign(speed) * DECEL * DT

    if abs(speed) < 0.05:
        speed = 0.0

    speed = clamp(speed, -MAX_SPEED, MAX_SPEED)

    if speed > 0:
        fwd.on(); rev.off()
        pwm.value = speed / MAX_SPEED
    elif speed < 0:
        fwd.off(); rev.on()
        pwm.value = -speed / MAX_SPEED
    else:
        fwd.off(); rev.off()
        pwm.value = 0.0

    print(f"stick={stick_y:+.2f} speed={speed:+.2f} pwm={pwm.value:.2f}")
