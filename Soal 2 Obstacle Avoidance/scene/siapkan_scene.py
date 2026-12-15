"""Alat sekali jalan (bukan program kendali).

Menyimpan tata letak yang sedang terbuka sebagai arena_soal2.ttt, lalu membuat
salinan tanpa tanaman (arena_tanpa_rintangan.ttt) untuk tahap 2.
"""
from pathlib import Path

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

sim = RemoteAPIClient().require("sim")
folder = Path(__file__).parent
asli = folder / "arena_soal2.ttt"
kosong = folder / "arena_tanpa_rintangan.ttt"
assert sim.getSimulationState() == sim.simulation_stopped, "hentikan simulasi dulu"
assert not asli.exists(), f"{asli.name} sudah ada, tidak ditimpa"

sim.saveScene(str(asli))
tanaman = []
for i in range(20):
    h = sim.getObject("/indoorPlant", {"index": i, "noError": True})
    if h == -1:
        break
    tanaman.extend(sim.getObjectsInTree(h))
sim.removeObjects(tanaman)
sim.saveScene(str(kosong))
sim.loadScene(str(asli))
print("Tersimpan:", asli.name, "dan", kosong.name)
