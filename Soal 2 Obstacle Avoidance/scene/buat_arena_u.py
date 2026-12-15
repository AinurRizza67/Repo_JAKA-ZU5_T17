"""Alat sekali jalan: arena jalan buntu (U) dari scene yang sedang terbuka."""
from pathlib import Path

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

tujuan = Path(__file__).with_name("arena_u.ttt")
if tujuan.exists():
    raise SystemExit("arena_u.ttt sudah ada, tidak ditimpa")
sim = RemoteAPIClient().require("sim")
assert sim.getSimulationState() == sim.simulation_stopped, "hentikan simulasi dulu"
assert sim.getStringParam(sim.stringparam_scene_path_and_name).endswith("arena_soal2.ttt")

tanaman = []
for i in range(20):
    h = sim.getObject("/indoorPlant", {"index": i, "noError": True})
    if h == -1:
        break
    tanaman.extend(sim.getObjectsInTree(h))
sim.removeObjects(tanaman)

# mulut U menghadap posisi start, punggungnya menghalangi jalan ke Target1
for nama, ukuran, pos in [
    ("DindingU1", [0.1, 1.5, 0.4], [0.3, 0.0, 0.2]),
    ("DindingU2", [0.8, 0.1, 0.4], [-0.15, 0.7, 0.2]),
    ("DindingU3", [0.8, 0.1, 0.4], [-0.15, -0.7, 0.2]),
]:
    h = sim.createPrimitiveShape(sim.primitiveshape_cuboid, ukuran)
    sim.setObjectAlias(h, nama)
    sim.setObjectPosition(h, pos)
    sim.setObjectSpecialProperty(h, sim.objectspecialproperty_collidable
                                 | sim.objectspecialproperty_measurable
                                 | sim.objectspecialproperty_detectable)
    sim.setObjectInt32Param(h, sim.shapeintparam_static, 1)
    sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 1)

sim.saveScene(str(tujuan))
print("Tersimpan:", tujuan.name, "| target:",
      sum(sim.getObject(f"/Target{i}", {"noError": True}) != -1 for i in range(1, 21)))
