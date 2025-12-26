import pandas as pd
import matplotlib.pyplot as plt

# CSV読み込み
df = pd.read_csv("drive_log.csv")

# ---------------------
# Speed と Throttle
# ---------------------
plt.figure()
plt.plot(df["time"], df["speed"], label="speed")
plt.plot(df["time"], df["throttle"], label="throttle")
plt.xlabel("time [s]")
plt.ylabel("value")
plt.legend()
plt.title("Speed vs Throttle")
plt.grid(True)
plt.show()

# ---------------------
# Stick Y と Speed
# ---------------------
plt.figure()
plt.plot(df["time"], df["stick_y"], label="stick_y")
plt.plot(df["time"], df["speed"], label="speed")
plt.xlabel("time [s]")
plt.ylabel("value")
plt.legend()
plt.title("Stick Y vs Speed")
plt.grid(True)
plt.show()

# ---------------------
# Speed と Servo
# ---------------------
plt.figure()
plt.plot(df["time"], df["servo"], label="servo")
plt.plot(df["time"], df["speed"], label="speed")
plt.xlabel("time [s]")
plt.ylabel("value")
plt.legend()
plt.title("Servo vs Speed")
plt.grid(True)
plt.show()

# Brake
plt.figure()
plt.plot(df["time"], df["brake_hold_s"], label="brake_hold_s")
plt.plot(df["time"], df["speed"], label="speed")
plt.legend()
plt.title("Brake Hold vs Speed")
plt.grid(True)
plt.show()

# Drive Mode
plt.figure()
plt.step(df["time"], df["drive_mode"], label="drive_mode")
plt.step(df["time"], df["mode_locked"], label="mode_locked")
plt.legend()
plt.title("Drive Mode / Lock")
plt.grid(True)
plt.show()
