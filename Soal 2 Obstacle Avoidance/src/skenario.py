"""Tahap 7: 10 skenario x 2 algoritma. Semua hasil, termasuk gagal, masuk logs/skenario.csv.

    python src\\skenario.py [nomor skenario ...] [--pelan]

Scene dimuat ulang tiap percobaan lalu ditata di memori (tidak disimpan).
"""
import math
import sys
from datetime import datetime

import apf
from go_to_goal import ROOT, tambah_csv
from jalankan_apf import menuju_target
from robot import Robot

AWAL = (-1.65, -0.275, 0.0)
SOAL = [(1.6, 0.175), (-0.65, -1.375), (-1.15, 0.825)]

# nomor: (keterangan, scene, pose awal, target, posisi pot; None = tetap)
SKENARIO = {
    1: ("tata letak soal", "arena_soal2", AWAL, SOAL, None),
    2: ("urutan target dibalik", "arena_soal2", AWAL, SOAL[::-1], None),
    3: ("pot dipindah", "arena_soal2", AWAL, SOAL, [(0.6, 0.4), (-0.6, -0.8)]),
    4: ("start dan target di sudut", "arena_soal2", (1.8, 1.8, math.pi),
        [(-1.6, -1.6), (1.6, -1.6), (-1.6, 1.6)], None),
    5: ("pot tepat di garis ke target", "arena_soal2", AWAL,
        [(1.6, -0.275), (-1.65, -0.275)], [(0.0, -0.275), (0.325, -1.3)]),
    6: ("celah antara dua pot", "arena_soal2", (-1.65, 0.0, 0.0),
        [(1.6, 0.0), (-1.65, 0.0)], [(0.0, 0.45), (0.0, -0.45)]),
    7: ("target dekat pot dan dekat sudut", "arena_soal2", AWAL,
        [(0.25, 0.025), (2.0, 2.0)], None),
    8: ("jalan buntu U", "arena_u", AWAL, SOAL, None),
    9: ("jalan buntu U, start digeser", "arena_u", (-1.65, 0.4, 0.0),
        [(1.6, -0.5), (-0.65, -1.375)], None),
    10: ("jalan buntu U, pergi dan pulang", "arena_u", AWAL,
         [(1.6, 0.0), (-1.65, -0.275)], None),
}
KOLOM = ["batch", "run", "skenario", "keterangan", "scene", "algoritma", "target", "status",
         "waktu_s", "panjang_m", "sisa_m", "jarak_min_m", "k_rep", "d0"]


def coba(robot, batch, nomor, algoritma, pelan):
    ket, scene, awal, targets, pot = SKENARIO[nomor]
    robot.load_scene(ROOT / "scene" / f"{scene}.ttt")
    robot.place_robot(*awal)
    for i, (px, py) in enumerate(pot or []):
        robot.place_object("/indoorPlant", px, py, i)
    for i in range(3):  # penanda yang tidak dipakai disingkirkan ke luar arena
        tx, ty = targets[i] if i < len(targets) else (10.0, 10.0)
        robot.place_object(f"/Target{i + 1}", tx, ty)

    poses, radius = robot.sonar_poses(), robot.body_radius()
    run_id = f"{batch}-s{nomor:02d}-{algoritma}"
    baris, lintasan = [], []
    nama = "Target1"
    robot.set_stepping(True)
    robot.start()
    try:
        x, y, th = robot.pose()
        assert math.dist((x, y), awal[:2]) < 0.02, f"posisi awal meleset: {x:.3f}, {y:.3f}"
        for i, (xt, yt) in enumerate(targets):
            nama = f"Target{i + 1}"
            status, waktu, panjang, rho, dmin = menuju_target(
                robot, nama, xt, yt, algoritma, poses, radius, run_id, lintasan, pelan)
            baris.append([batch, run_id, nomor, ket, scene, algoritma, nama, status,
                          f"{waktu:.2f}", f"{panjang:.3f}", f"{rho:.4f}", f"{dmin:.4f}",
                          apf.K_REP, apf.D0])
            print(f"S{nomor:02d} {algoritma:8} {nama}: {status}, {waktu:.1f} s, {panjang:.2f} m, "
                  f"jarak min {dmin * 1000:.0f} mm", flush=True)
            if status != "berhasil":
                break
        robot.set_velocity(0, 0)
    finally:
        tambah_csv(ROOT / "logs" / "skenario.csv", KOLOM,
                   baris or [[batch, run_id, nomor, ket, scene, algoritma, nama, "gagal_terputus"]])
        tambah_csv(ROOT / "logs" / "lintasan_skenario" / f"{run_id}.csv",
                   ["run", "target", "t_s", "x_m", "y_m", "theta_rad", "v", "w"], lintasan)
        robot.stop()
        robot.set_stepping(False)


def main():
    robot = Robot()
    assert robot.stopped(), "hentikan simulasi dulu"
    pilihan = [int(a) for a in sys.argv[1:] if a.isdigit()] or list(SKENARIO)
    batch = datetime.now().strftime("%Y%m%d-%H%M%S")
    (ROOT / "logs" / "lintasan_skenario").mkdir(exist_ok=True)
    for nomor in pilihan:
        for algoritma in ("apf", "apf_bug2"):
            coba(robot, batch, nomor, algoritma, "--pelan" in sys.argv)
    robot.load_scene(ROOT / "scene" / "arena_soal2.ttt")  # kembalikan tampilan asli
    print("selesai, batch", batch)


if __name__ == "__main__":
    main()
