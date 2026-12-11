# Soal 2 Obstacle Avoidance: pembangun scene CoppeliaSim                # dijalankan sekali, hasilnya scene_soal2.ttt
# Penulis: Ainur Rizza                                                  # PjBL Semester 5, Proyek 3 Robot Industri

# Connection
import os                                                               # mengolah path folder
import math                                                             # sudut
from coppeliasim_zmqremoteapi_client import RemoteAPIClient             # klien ZMQ Remote API (materi M03)

sim = RemoteAPIClient().require('sim')                                  # sambung ke CoppeliaSim di port 23000

# Variables
FOLDER = os.path.dirname(os.path.abspath(__file__))                     # folder tempat berkas ini berada
SCENE = os.path.join(FOLDER, 'scene_soal2.ttt')                         # nama berkas scene hasil
MODEL_P3DX = r"C:\Program Files\CoppeliaRobotics\CoppeliaSimEdu\models\robots\mobile\pioneer p3dx.ttm"  # model bawaan
ARENA = 5.0                                                             # sisi arena persegi (m)
WALL_T, WALL_H = 0.10, 0.30                                             # tebal dan tinggi dinding (m)
CYL_D, OBS_H = 0.30, 0.30                                               # diameter silinder, tinggi rintangan (m)
N_CYL = 6                                                               # jumlah silinder di parkiran
BOX = 0.60                                                              # sisi kotak rintangan (m)
LONG_WALL = 2.0                                                         # panjang dinding penghalang (m)
U_IN_W, U_DEPTH = 1.0, 0.8                                              # lebar dalam dan kedalaman rintangan U (m)
PARK_X = 8.0                                                            # rintangan yang tidak dipakai diparkir di x = 8 m
TARGET_COLORS = [[0.85, 0.15, 0.10], [0.15, 0.65, 0.20], [0.95, 0.80, 0.10]]  # merah, hijau, kuning

# Scene Functions
def obstacle(shape, size, pos, name, color=(0.55, 0.55, 0.60)):         # rintangan statis yang terdeteksi sonar
    h = sim.createPrimitiveShape(shape, size)                           # bentuk dasar (kotak/silinder)
    sim.setObjectInt32Param(h, sim.shapeintparam_static, 1)             # diam (tidak jatuh/terdorong)
    sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 1)        # bisa bersentuhan fisik
    sim.setObjectPosition(h, -1, pos)                                   # letakkan
    sim.setShapeColor(h, None, sim.colorcomponent_ambient_diffuse, list(color))  # warna
    sim.setObjectSpecialProperty(h, sim.objectspecialproperty_collidable + sim.objectspecialproperty_measurable
                                 + sim.objectspecialproperty_detectable + sim.objectspecialproperty_renderable)  # bisa dideteksi sonar dan dicek jarak
    sim.setObjectAlias(h, name)                                         # nama untuk dicari program
    if shape == sim.primitiveshape_cylinder:                            # simpan bentuk tapak untuk peta dan uji sonar
        sim.writeCustomTableData(h, 'tapak', {'lingkaran': [[0, 0, size[0] / 2]], 'persegi': []})  # lingkaran (cx, cy, r)
    else:
        sim.writeCustomTableData(h, 'tapak', {'lingkaran': [], 'persegi': [[0, 0, size[0], size[1]]]})  # persegi (cx, cy, sx, sy)
    return h                                                            # handle

def u_trap(name, x):                                                    # rintangan U (jalan buntu) dari 3 kotak
    arm = U_DEPTH + WALL_T                                              # panjang lengan U
    parts = [obstacle(sim.primitiveshape_cuboid, [WALL_T, U_IN_W + 2 * WALL_T, OBS_H], [x + U_DEPTH / 2 + WALL_T / 2, 0, OBS_H / 2], 'tmp'),  # dasar U (tertutup di +x)
             obstacle(sim.primitiveshape_cuboid, [arm, WALL_T, OBS_H], [x, U_IN_W / 2 + WALL_T / 2, OBS_H / 2], 'tmp'),  # lengan kiri
             obstacle(sim.primitiveshape_cuboid, [arm, WALL_T, OBS_H], [x, -U_IN_W / 2 - WALL_T / 2, OBS_H / 2], 'tmp')]  # lengan kanan
    centers = [sim.getObjectPosition(p, -1) for p in parts]             # pusat tiap bagian sebelum digabung
    sizes = [sim.getShapeBB(p)[0] for p in parts]                       # ukuran tiap bagian
    h = sim.groupShapes(parts)                                          # gabung jadi satu benda
    f = sim.getObjectPosition(h, -1)                                    # frame benda gabungan
    rects = [[c[0] - f[0], c[1] - f[1], s[0], s[1]] for c, s in zip(centers, sizes)]  # bagian relatif terhadap frame
    sim.writeCustomTableData(h, 'tapak', {'lingkaran': [], 'persegi': rects})  # simpan tapak U
    sim.setObjectAlias(h, name)                                         # nama
    sim.setObjectSpecialProperty(h, sim.objectspecialproperty_collidable + sim.objectspecialproperty_measurable
                                 + sim.objectspecialproperty_detectable + sim.objectspecialproperty_renderable)  # sifat sama seperti rintangan lain
    sim.setShapeColor(h, None, sim.colorcomponent_ambient_diffuse, [0.70, 0.45, 0.20])  # coklat agar mudah dikenali
    return h                                                            # handle

def target_marker(name, color, x):                                      # penanda target (tidak terdeteksi sonar)
    h = sim.createPrimitiveShape(sim.primitiveshape_cylinder, [0.22, 0.22, 0.004])  # cakram tipis
    sim.setObjectInt32Param(h, sim.shapeintparam_static, 1)             # diam
    sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 0)        # tidak ikut fisika (bisa dilindas)
    sim.setObjectSpecialProperty(h, sim.objectspecialproperty_renderable)  # hanya tampil, tidak dideteksi sonar
    sim.setObjectPosition(h, -1, [x, 0, 0.002])                         # di parkiran dulu
    sim.setShapeColor(h, None, sim.colorcomponent_ambient_diffuse, color)  # warna
    sim.setObjectAlias(h, name)                                         # nama
    return h                                                            # handle

def build():                                                            # merakit seluruh scene
    sim.stopSimulation()                                                # pastikan simulasi berhenti
    sim.closeScene()                                                    # mulai dari scene kosong

    robot = sim.loadModel(MODEL_P3DX)                                   # muat Pioneer P3DX bawaan
    sim.removeObjects([sim.getObject('/PioneerP3DX/Script')])           # buang demo Braitenberg bawaan
    sim.setObjectPosition(robot, -1, [0, 0, sim.getObjectPosition(robot, -1)[2]])  # robot di tengah arena

    half = ARENA / 2 + WALL_T / 2                                       # posisi garis tengah dinding
    for i, (x, y, sx, sy) in enumerate([(half, 0, WALL_T, ARENA + 2 * WALL_T), (-half, 0, WALL_T, ARENA + 2 * WALL_T),
                                        (0, half, ARENA, WALL_T), (0, -half, ARENA, WALL_T)]):  # 4 dinding arena
        obstacle(sim.primitiveshape_cuboid, [sx, sy, WALL_H], [x, y, WALL_H / 2], f'Dinding{i + 1}', (0.85, 0.85, 0.85))

    for i in range(N_CYL):                                              # silinder di parkiran
        obstacle(sim.primitiveshape_cylinder, [CYL_D, CYL_D, OBS_H], [PARK_X, 2.0 * i, OBS_H / 2], f'Silinder{i + 1}')
    for i in range(2):                                                  # kotak di parkiran
        obstacle(sim.primitiveshape_cuboid, [BOX, BOX, OBS_H], [PARK_X + 2.0, 2.0 * i, OBS_H / 2], f'Kotak{i + 1}')
    obstacle(sim.primitiveshape_cuboid, [WALL_T, LONG_WALL, OBS_H], [PARK_X + 2.0, 6.0, OBS_H / 2], 'DindingPanjang')  # dinding penghalang
    u_trap('RintanganU1', PARK_X + 4.0)                                 # rintangan U pertama
    h = u_trap('RintanganU2', PARK_X + 6.0)                             # rintangan U kedua
    for i, c in enumerate(TARGET_COLORS):                               # tiga penanda target
        target_marker(f'Target{i + 1}', c, PARK_X + 8.0 + i)

    sim.saveScene(SCENE)                                                # simpan ke berkas .ttt
    print('Scene tersimpan:', SCENE)                                    # beri tahu pengguna

if __name__ == '__main__':                                              # hanya jalan bila berkas ini dieksekusi langsung
    build()                                                             # rakit dan simpan scene
