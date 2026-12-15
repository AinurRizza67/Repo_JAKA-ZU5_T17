"""Uji perintah (v, w) dan pembacaan sonar. Robot kembali diam setelah stop."""
import csv
import math
from pathlib import Path

from robot import Robot

DURASI = 4.0

robot = Robot()
hasil = []
for nama, v, w in [("maju", 0.2, 0.0), ("putar_kiri", 0.0, 0.5)]:
    robot.set_stepping(True)
    robot.start()
    robot.set_velocity(v, w)
    t0 = robot.time()
    while robot.time() - t0 < 1.0:  # lewati transien awal
        robot.step()
    x0, y0, th_lalu = robot.pose()
    t0, putar = robot.time(), 0.0
    while robot.time() - t0 < DURASI - 1e-6:
        robot.step()
        x, y, th = robot.pose()
        putar += math.remainder(th - th_lalu, math.tau)
        th_lalu = th
    dt = robot.time() - t0
    v_ukur, w_ukur = math.hypot(x - x0, y - y0) / dt, putar / dt
    sonar = robot.read_sonar()
    robot.set_velocity(0, 0)
    robot.stop()
    robot.set_stepping(False)
    import time; time.sleep(1.0)

    hasil.append([nama, v, f"{v_ukur:.4f}", w, f"{w_ukur:.4f}"])
    print(f"{nama}: v perintah {v} ukur {v_ukur:.4f} | w perintah {w} ukur {w_ukur:.4f}")
    print("  sonar:", {i: round(d, 2) for i, d in enumerate(sonar) if d is not None})

out = Path(__file__).parent.parent / "logs" / "uji_gerak.csv"
with out.open("w", newline="") as f:
    c = csv.writer(f)
    c.writerow(["uji", "v_perintah", "v_ukur", "w_perintah", "w_ukur"])
    c.writerows(hasil)
