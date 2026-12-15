"""Simpan posisi target dari scene ke logs/target.csv (dipakai model Simulink)."""
import csv

from go_to_goal import ROOT
from robot import Robot

robot = Robot()
targets = robot.targets()
with (ROOT / "logs" / "target.csv").open("w", newline="") as f:
    c = csv.writer(f)
    c.writerow(["target", "x_m", "y_m"])
    c.writerows([n, f"{x:.4f}", f"{y:.4f}"] for n, x, y in targets)
print(robot.scene_path(), targets)
