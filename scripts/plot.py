"""Draws track.csv: python3 scripts/plot.py build/track.csv"""

import sys

import matplotlib.pyplot as plt
import numpy as np

data = np.genfromtxt(sys.argv[1], delimiter=",", names=True)
figure, (top, bottom) = plt.subplots(2, 1, figsize=(9, 7), sharex=True)

top.set_title("Error compared with the true position")
top.axhline(0, color="black", linewidth=1)
top.plot(data["time"], data["measured_position"] - data["true_position"], ".",
         color="#b8b8b8", label="raw sensor")
top.plot(data["time"], data["filtered_position"] - data["true_position"],
         color="#1f77b4", label="Kalman filter")
top.set_ylabel("error in m")
top.legend()

bottom.set_title("Velocity, which the sensor never measures")
bottom.plot(data["time"], data["true_velocity"], color="black", label="true")
bottom.plot(data["time"], data["filtered_velocity"], color="#1f77b4", label="Kalman filter")
bottom.set_ylim(0, 15)
bottom.set_xlabel("time in s")
bottom.set_ylabel("velocity in m/s")
bottom.legend()

figure.tight_layout()
figure.savefig("docs/result.png", dpi=110)
print("Saved docs/result.png")
