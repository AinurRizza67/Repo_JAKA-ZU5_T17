"""Tahap 1: baca r, L, dan pose 16 sonar dari scene, simpan ke CSV."""
import csv
import math
from pathlib import Path

from robot import Robot

robot = Robot()
r = robot.wheel_radius()
L = robot.wheel_base()
sonar = robot.sonar_poses()

print(f"Jari-jari roda r = {r:.4f} m")
print(f"Jarak antar roda L = {L:.4f} m")

out = Path(__file__).parent.parent / "logs" / "geometri.csv"
with out.open("w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["besaran", "x_m", "y_m", "arah_deg", "nilai_m"])
    w.writerow(["jari_jari_roda", "", "", "", f"{r:.4f}"])
    w.writerow(["jarak_antar_roda", "", "", "", f"{L:.4f}"])
    for i, (x, y, th) in enumerate(sonar):
        w.writerow([f"sonar{i}", f"{x:.4f}", f"{y:.4f}", f"{math.degrees(th):.1f}", ""])
        print(f"sonar {i:2d}: x={x:+.3f}  y={y:+.3f}  arah={math.degrees(th):+7.1f} deg")
