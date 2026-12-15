"""Alat sekali jalan untuk membuat arena_dasar.ttt. Bukan bagian program kendali.

Jalankan saat CoppeliaSim berisi scene baru (kosong) dan simulasi berhenti.
"""
from pathlib import Path

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

if Path(__file__).with_name("arena_dasar.ttt").exists():
    raise SystemExit("arena_dasar.ttt sudah ada; hapus dulu jika memang ingin membuat ulang.")

sim = RemoteAPIClient().require("sim")

SOLID = (sim.objectspecialproperty_collidable
         | sim.objectspecialproperty_measurable
         | sim.objectspecialproperty_detectable)


def benda_statis(tipe, ukuran, posisi, nama, warna):
    h = sim.createPrimitiveShape(tipe, ukuran)
    sim.setObjectAlias(h, nama)
    sim.setObjectPosition(h, posisi)
    sim.setShapeColor(h, None, sim.colorcomponent_ambient_diffuse, warna)
    sim.setObjectSpecialProperty(h, SOLID)
    sim.setObjectInt32Param(h, sim.shapeintparam_static, 1)
    sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 1)


# Dinding arena 5 m x 5 m
abu = [0.7, 0.7, 0.7]
for nama, ukuran, pos in [
    ("DindingUtara", [5.1, 0.1, 0.4], [0, 2.5, 0.2]),
    ("DindingSelatan", [5.1, 0.1, 0.4], [0, -2.5, 0.2]),
    ("DindingTimur", [0.1, 4.9, 0.4], [2.5, 0, 0.2]),
    ("DindingBarat", [0.1, 4.9, 0.4], [-2.5, 0, 0.2]),
]:
    benda_statis(sim.primitiveshape_cuboid, ukuran, pos, nama, abu)

# Dua rintangan silinder
for i, pos in enumerate([[0.3, 0.6], [0.7, -0.8]], start=1):
    benda_statis(sim.primitiveshape_cylinder, [0.35, 0.35, 0.5],
                 [*pos, 0.25], f"Rintangan{i}", [0.2, 0.35, 0.8])

# Penanda target (hanya visual, tidak terdeteksi sonar)
for i, (pos, warna) in enumerate([
    ([1.6, 1.5], [1, 0, 0]), ([1.6, -1.6], [1, 1, 0]),
    ([-1.6, -1.5], [0, 0, 1]), ([-1.5, 1.6], [0, 1, 1]),
], start=1):
    h = sim.createPrimitiveShape(sim.primitiveshape_disc, [0.15, 0.15, 0.01])
    sim.setObjectAlias(h, f"Target{i}")
    sim.setObjectPosition(h, [*pos, 0.002])
    sim.setShapeColor(h, None, sim.colorcomponent_ambient_diffuse, warna)
    sim.setObjectSpecialProperty(h, 0)
    sim.setObjectInt32Param(h, sim.shapeintparam_static, 1)
    sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 0)

# Robot, tanpa script bawaan supaya roda hanya dikendalikan Python
model = sim.getStringParam(sim.stringparam_application_path) + "/models/robots/mobile/pioneer p3dx.ttm"
robot = sim.loadModel(model)
z = sim.getObjectPosition(robot)[2]
sim.setObjectPosition(robot, [-1.0, 0.0, z])
skrip = sim.getObjectsInTree(robot, sim.sceneobject_script)
if skrip:
    sim.removeObjects(skrip)

tujuan = str(Path(__file__).with_name("arena_dasar.ttt"))
sim.saveScene(tujuan)
print("Script bawaan dihapus:", len(skrip))
print("Tersimpan:", tujuan)
