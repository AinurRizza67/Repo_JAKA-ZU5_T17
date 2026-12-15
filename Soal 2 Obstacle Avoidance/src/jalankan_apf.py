"""Jalankan navigasi ke semua target. Setiap percobaan dicatat ke CSV.

    python src\\jalankan_apf.py [--bug2] [--scene arena_u] [--pelan]
"""
import math
import sys
import time
from datetime import datetime

import apf
from bug2 import Bug2
from go_to_goal import ROOT, tambah_csv
from persepsi import titik_robot
from robot import Robot

TOLERANSI = 0.08             # m
BATAS_WAKTU = 120.0          # s per target


def menuju_target(robot, nama, xt, yt, algoritma, poses, radius, run_id, lintasan, pelan=False):
    """Satu target; kembalikan (status, waktu, panjang, sisa jarak, jarak aman min)."""
    t0, panjang, dmin = robot.time(), 0.0, math.inf
    x, y, th = robot.pose()
    navigasi = Bug2(x, y, xt, yt, t0)
    while True:
        jarak_aman, tabrak = robot.clearance()
        dmin = min(dmin, jarak_aman)
        t = robot.time()
        titik = titik_robot(robot.read_sonar(), poses)
        if algoritma == "apf":
            rho, v, w = apf.kontrol(x, y, th, xt, yt, titik, radius)
        else:
            rho, v, w = navigasi.kontrol(x, y, th, t, titik, radius)
        lintasan.append([run_id, nama, f"{t:.2f}", f"{x:.4f}", f"{y:.4f}",
                         f"{th:.4f}", f"{v:.4f}", f"{w:.4f}"])
        if tabrak:
            return "gagal_tabrakan", t - t0, panjang, rho, dmin
        if rho < TOLERANSI:
            return "berhasil", t - t0, panjang, rho, dmin
        if t - t0 > BATAS_WAKTU:
            return "gagal_timeout", t - t0, panjang, rho, dmin
        robot.set_velocity(v, w)
        robot.step()
        if pelan:
            time.sleep(0.05)
        xb, yb, th = robot.pose()
        panjang += math.hypot(xb - x, yb - y)
        x, y = xb, yb


def main():
    robot = Robot()
    assert robot.stopped(), "hentikan simulasi dulu"
    if "--scene" in sys.argv:  # memuat ulang: perubahan yang belum disimpan hilang
        robot.load_scene(ROOT / "scene" / (sys.argv[sys.argv.index("--scene") + 1] + ".ttt"))
    scene = robot.scene_path().replace("\\", "/").split("/")[-1][:-4]
    assert scene in ("arena_soal2", "arena_u"), "buka arena_soal2 atau arena_u"
    algoritma = "apf_bug2" if "--bug2" in sys.argv else "apf"
    targets, poses, radius = robot.targets(), robot.sonar_poses(), robot.body_radius()
    run_id = datetime.now().strftime("%Y%m%d-%H%M%S")
    ringkasan, lintasan = [], []

    robot.set_stepping(True)
    robot.start()
    try:
        for nama, xt, yt in targets:
            status, waktu, panjang, rho, dmin = menuju_target(
                robot, nama, xt, yt, algoritma, poses, radius, run_id, lintasan,
                "--pelan" in sys.argv)
            ringkasan.append([run_id, scene, algoritma, nama, status, f"{waktu:.2f}", f"{panjang:.3f}",
                              f"{rho:.4f}", f"{dmin:.4f}", apf.K_REP, apf.D0])
            print(f"{nama}: {status}, {waktu:.1f} s, {panjang:.2f} m, "
                  f"sisa {rho:.2f} m, jarak aman min {dmin * 1000:.0f} mm")
            if status != "berhasil":
                break
        robot.set_velocity(0, 0)
    finally:
        tambah_csv(ROOT / "logs" / "navigasi.csv",
                   ["run", "scene", "algoritma", "target", "status", "waktu_s", "panjang_m", "sisa_m",
                    "jarak_min_m", "k_rep", "d0"],
                   ringkasan or [[run_id, scene, algoritma, "", "gagal_terputus"]])
        tambah_csv(ROOT / "logs" / f"lintasan_apf_{run_id}.csv",
                   ["run", "target", "t_s", "x_m", "y_m", "theta_rad", "v", "w"], lintasan)
        pots, dinding = robot.true_obstacles()
        kotak = robot.u_walls()
        robot.stop()
        robot.set_stepping(False)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    _, ax = plt.subplots(figsize=(6, 6))
    for cx, cy, r in pots:
        ax.add_patch(plt.Circle((cx, cy), r, color="gray"))
    for cx, cy, sx, sy in kotak:
        ax.add_patch(plt.Rectangle((cx - sx / 2, cy - sy / 2), sx, sy, color="gray"))
    ax.plot([float(b[3]) for b in lintasan], [float(b[4]) for b in lintasan], label="lintasan")
    ax.plot(float(lintasan[0][3]), float(lintasan[0][4]), "ks", label="start")
    for nama, x, y in targets:
        ax.plot(x, y, "o")
        ax.annotate(nama, (x, y))
    ax.set_xlim(-dinding, dinding)
    ax.set_ylim(-dinding, dinding)
    ax.set_aspect("equal")
    ax.legend()
    ax.set_title(f"{algoritma} di {scene}")
    plt.savefig(ROOT / "logs" / f"lintasan_apf_{run_id}.png", dpi=120)
    print("grafik:", f"logs/lintasan_apf_{run_id}.png")


if __name__ == "__main__":
    main()
