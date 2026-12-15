"""Tahap 2: pose control (SKC M4) ke beberapa target berurutan (SKC M5).

    rho   = jarak ke target
    alpha = sudut target terhadap arah hadap robot, dibungkus ke [-pi, pi]
    v     = K_RHO * rho * cos(alpha)   (nol jika target di belakang)
    w     = K_ALPHA * alpha
"""
import csv
import math
import sys
import time
from datetime import datetime
from pathlib import Path

from robot import Robot

K_RHO, K_ALPHA = 0.8, 2.0
V_MAX, W_MAX = 0.4, 1.5      # m/s, rad/s
TOLERANSI = 0.05             # m
BATAS_WAKTU = 40.0           # s per target

ROOT = Path(__file__).parent.parent


def kontrol(x, y, th, xt, yt):
    rho = math.hypot(xt - x, yt - y)
    alpha = math.remainder(math.atan2(yt - y, xt - x) - th, math.tau)
    v = min(V_MAX, K_RHO * rho) * max(0.0, math.cos(alpha))
    w = max(-W_MAX, min(W_MAX, K_ALPHA * alpha))
    return rho, v, w


def tambah_csv(path, kepala, baris):
    baru = not path.exists()
    with path.open("a", newline="") as f:
        c = csv.writer(f)
        if baru:
            c.writerow(kepala)
        c.writerows(baris)


def main():
    robot = Robot()
    assert robot.stopped(), "hentikan simulasi dulu"
    robot.load_scene(ROOT / "scene" / "arena_tanpa_rintangan.ttt")
    targets = robot.targets()
    run_id = datetime.now().strftime("%Y%m%d-%H%M%S")
    ringkasan, lintasan = [], []

    robot.set_stepping(True)
    robot.start()
    try:
        t_awal = robot.time()
        for nama, xt, yt in targets:
            t0, panjang = robot.time(), 0.0
            x, y, th = robot.pose()
            while True:
                rho, v, w = kontrol(x, y, th, xt, yt)
                t = robot.time()
                lintasan.append([run_id, nama, f"{t - t_awal:.2f}", f"{x:.4f}", f"{y:.4f}",
                                 f"{th:.4f}", f"{v:.4f}", f"{w:.4f}"])
                if rho < TOLERANSI or t - t0 > BATAS_WAKTU:
                    break
                robot.set_velocity(v, w)
                robot.step()
                if "--pelan" in sys.argv:  # kira-kira waktu nyata, untuk ditonton
                    time.sleep(max(0.0, t_awal + (robot.time() - t_awal) - t))
                xb, yb, th = robot.pose()
                panjang += math.hypot(xb - x, yb - y)
                x, y = xb, yb
            status = "berhasil" if rho < TOLERANSI else "gagal_timeout"
            ringkasan.append([run_id, nama, status, f"{t - t0:.2f}", f"{panjang:.3f}", f"{rho:.4f}"])
            print(f"{nama}: {status}, {t - t0:.1f} s, {panjang:.2f} m, galat {rho * 1000:.0f} mm")
        robot.set_velocity(0, 0)
    finally:
        # percobaan yang terputus tetap tercatat
        if len(ringkasan) < len(targets):
            ringkasan.append([run_id, targets[len(ringkasan)][0], "gagal_terputus", "", "", ""])
        tambah_csv(ROOT / "logs" / "go_to_goal.csv",
                   ["run", "target", "status", "waktu_s", "panjang_m", "galat_m"], ringkasan)
        tambah_csv(ROOT / "logs" / f"lintasan_{run_id}.csv",
                   ["run", "target", "t_s", "x_m", "y_m", "theta_rad", "v", "w"], lintasan)
        robot.stop()
        robot.set_stepping(False)

    time.sleep(1.0)
    gambar(run_id, targets, lintasan)
    robot.load_scene(ROOT / "scene" / "arena_soal2.ttt")


def gambar(run_id, targets, lintasan):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.figure(figsize=(6, 6))
    plt.plot([float(b[3]) for b in lintasan], [float(b[4]) for b in lintasan], label="lintasan")
    plt.plot(float(lintasan[0][3]), float(lintasan[0][4]), "ks", label="start")
    for nama, x, y in targets:
        plt.plot(x, y, "o")
        plt.annotate(nama, (x, y))
    plt.xlim(-2.6, 2.6)
    plt.ylim(-2.6, 2.6)
    plt.gca().set_aspect("equal")
    plt.grid(True)
    plt.legend()
    plt.title("Go-to-goal tanpa rintangan")
    plt.savefig(ROOT / "logs" / f"lintasan_{run_id}.png", dpi=120)


if __name__ == "__main__":
    main()
