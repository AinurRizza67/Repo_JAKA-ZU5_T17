"""Gambar lintasan 10 skenario (APF vs APF+Bug2) untuk laporan.

    python src\\gambar_skenario.py
Ukuran rintangan dibaca dari scene lewat kelas Robot; posisi mengikuti SKENARIO.
"""
import csv

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from go_to_goal import ROOT
from robot import Robot
from skenario import SKENARIO

BATCH = "20261213-211145"


def geometri(robot):
    robot.load_scene(ROOT / "scene" / "arena_u.ttt")
    kotak = robot.u_walls()
    robot.load_scene(ROOT / "scene" / "arena_soal2.ttt")
    pots, dinding = robot.true_obstacles()
    return pots, dinding, kotak


def main():
    robot = Robot()
    assert robot.stopped(), "hentikan simulasi dulu"
    pots, dinding, kotak = geometri(robot)
    for nama, pilihan in (("skenario_1-5.png", range(1, 6)), ("skenario_6-10.png", range(6, 11))):
        fig, axes = plt.subplots(5, 2, figsize=(7, 17))
        for baris, n in zip(axes, pilihan):
            ket, scene, awal, targets, pindah = SKENARIO[n]
            for ax, algoritma, judul in zip(baris, ("apf", "apf_bug2"), ("APF", "APF+Bug2")):
                if scene == "arena_u":
                    for cx, cy, sx, sy in kotak:
                        ax.add_patch(plt.Rectangle((cx - sx / 2, cy - sy / 2), sx, sy, color="gray"))
                else:
                    for i, (px, py, r) in enumerate(pots):
                        ax.add_patch(plt.Circle(pindah[i] if pindah else (px, py), r, color="gray"))
                with open(ROOT / "logs" / "lintasan_skenario" / f"{BATCH}-s{n:02d}-{algoritma}.csv") as f:
                    data = list(csv.DictReader(f))
                ax.plot([float(d["x_m"]) for d in data], [float(d["y_m"]) for d in data])
                ax.plot(*awal[:2], "ks")
                for i, (x, y) in enumerate(targets, 1):
                    ax.plot(x, y, "rx")
                    ax.annotate(f"T{i}", (x, y), textcoords="offset points", xytext=(4, 4))
                ax.set_xlim(-dinding, dinding)
                ax.set_ylim(-dinding, dinding)
                ax.set_aspect("equal")
                ax.set_title(f"S{n} {judul}", fontsize=10)
        fig.tight_layout()
        fig.savefig(ROOT / "logs" / nama, dpi=100)
        plt.close(fig)
        print("tersimpan", nama)


if __name__ == "__main__":
    main()
