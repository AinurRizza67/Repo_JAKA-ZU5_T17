"""Robot berputar di dua posisi; titik sonar dibandingkan dengan geometri scene."""
import csv
import math
import statistics
import sys
import time
from pathlib import Path

from persepsi import ke_dunia, titik_robot
from robot import Robot

ROOT = Path(__file__).parent.parent


def main():
    robot = Robot()
    assert robot.stopped(), "hentikan simulasi dulu"
    assert robot.scene_path().endswith("arena_soal2.ttt"), "buka scene/arena_soal2.ttt dulu"
    poses = robot.sonar_poses()
    pots, dinding = robot.true_obstacles()
    data = []

    robot.set_stepping(True)
    robot.start()

    def jalan(v, w, durasi, rekam):
        t0 = robot.time()
        while robot.time() - t0 < durasi - 1e-6:
            robot.set_velocity(v, w)
            robot.step()
            if "--pelan" in sys.argv:
                time.sleep(0.05)
            if not rekam:
                continue
            x, y, th = robot.pose()
            jarak = robot.read_sonar()
            for i, px, py in titik_robot(jarak, poses):
                wx, wy = ke_dunia(px, py, x, y, th)
                galat = min([abs(math.hypot(wx - cx, wy - cy) - r) for cx, cy, r in pots]
                            + [abs(dinding - abs(wx)), abs(dinding - abs(wy))])
                data.append([f"{robot.time():.2f}", i, f"{jarak[i]:.4f}", f"{px:.4f}", f"{py:.4f}",
                             f"{wx:.4f}", f"{wy:.4f}", f"{galat:.4f}"])

    try:
        jalan(0, 1.0, math.tau, True)    # satu putaran
        jalan(0.2, 0, 3.0, False)        # maju 0.6 m
        jalan(0, 1.0, math.tau, True)    # satu putaran lagi
        robot.set_velocity(0, 0)
    finally:
        robot.stop()
        robot.set_stepping(False)

    with (ROOT / "logs" / "titik_sonar.csv").open("w", newline="") as f:
        c = csv.writer(f)
        c.writerow(["t_s", "sonar", "jarak_m", "x_robot", "y_robot", "x_dunia", "y_dunia", "galat_m"])
        c.writerows(data)

    galat = [float(b[7]) for b in data]
    print(f"{len(data)} titik | jarak terbaca maks {max(float(b[2]) for b in data):.2f} m")
    print(f"galat median {statistics.median(galat) * 1000:.0f} mm | "
          f"persentil-95 {sorted(galat)[int(0.95 * len(galat))] * 1000:.0f} mm | "
          f"maks {max(galat) * 1000:.0f} mm")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    _, ax = plt.subplots(figsize=(6, 6))
    ax.plot([-dinding, dinding, dinding, -dinding, -dinding],
            [-dinding, -dinding, dinding, dinding, -dinding], "k", label="scene")
    for cx, cy, r in pots:
        ax.add_patch(plt.Circle((cx, cy), r, fill=False))
    ax.plot([float(b[5]) for b in data], [float(b[6]) for b in data], "r.", ms=3, label="titik sonar")
    ax.set_aspect("equal")
    ax.legend()
    ax.set_title("Titik sonar vs geometri scene")
    plt.savefig(ROOT / "logs" / "titik_sonar.png", dpi=120)


if __name__ == "__main__":
    main()
