# Soal 2 Obstacle Avoidance: navigasi Pioneer P3DX dengan 16 sonar       # menuju target-target, menghindari rintangan, lolos jalan buntu
# Penulis: Ainur Rizza                                                  # PjBL Semester 5, Proyek 3 Robot Industri
# Cara pakai (lihat juga Panduan Demonstrasi di laporan):              #
#   python soal2_obstacle_avoidance.py --uji-arah                       # butir 1: geometri, sonar, arah roda
#   python soal2_obstacle_avoidance.py --uji-sonar                      # butir 3: titik sonar vs permukaan rintangan
#   python soal2_obstacle_avoidance.py --skenario 1 --algoritma goal    # butir 2: go-to-goal tanpa rintangan
#   python soal2_obstacle_avoidance.py --skenario semua --algoritma apf # butir 4 dan 7: APF murni, 10 skenario
#   python soal2_obstacle_avoidance.py --skenario semua --algoritma bug2  # butir 5 dan 7: APF + Bug2

# Connection
import os                                                               # path folder dan berkas
import csv                                                              # menulis log CSV
import json                                                             # menyimpan geometri dan peta skenario
import math                                                             # trigonometri
import time                                                             # jeda kecil saat menunggu simulator berhenti
import argparse                                                         # membaca opsi dari terminal
import numpy as np                                                      # vektor dan matriks
from coppeliasim_zmqremoteapi_client import RemoteAPIClient             # klien ZMQ Remote API (materi M03)

class Robot:                                                            # SATU-SATUNYA kelas yang memanggil simulator
    def __init__(self, scene):                                          # dipanggil sekali saat program mulai
        port = int(os.environ.get('ZMQ_PORT', 23000))                   # port ZMQ (bawaan 23000)
        self.sim = RemoteAPIClient(port=port, cntport=port + 1).require('sim')  # sambung ke CoppeliaSim
        self.stop()                                                     # pastikan simulasi tidak sedang berjalan
        self.sim.loadScene(scene)                                       # selalu muat ulang berkas scene: posisi benda kembali asli
        g = self.sim.getObject                                          # singkatan pencari handle
        self.base = g('/PioneerP3DX')                                   # badan robot
        self.left, self.right = g('/PioneerP3DX/leftMotor'), g('/PioneerP3DX/rightMotor')  # motor roda kiri dan kanan
        self.wheel = g('/PioneerP3DX/rightWheel')                       # bentuk roda (untuk jari-jari)
        self.sonars = [g(f'/PioneerP3DX/ultrasonicSensor[{i}]') for i in range(16)]  # 16 sonar
        names = [f'Silinder{i}' for i in range(1, 7)] + ['Kotak1', 'Kotak2', 'DindingPanjang', 'RintanganU1', 'RintanganU2']  # kumpulan rintangan
        self.pool = {n: g('/' + n) for n in names}                      # nama -> handle
        self.park = {n: self.sim.getObjectPosition(h, -1) for n, h in self.pool.items()}  # posisi parkir asli
        self.walls = {f'Dinding{i}': g(f'/Dinding{i}') for i in range(1, 5)}  # dinding arena
        self.targets = [g(f'/Target{i}') for i in range(1, 4)]          # penanda target
        self.target_park = [self.sim.getObjectPosition(h, -1) for h in self.targets]  # posisi parkir penanda
        self.robot_set = self.sim.createCollection(0)                   # kumpulan bagian robot
        self.sim.addItemToCollection(self.robot_set, self.sim.handle_tree, self.base, 0)  # seluruh pohon P3DX
        self.world_set = self.sim.createCollection(0)                   # kumpulan rintangan + dinding
        for h in list(self.pool.values()) + list(self.walls.values()):  # semua benda penghalang
            self.sim.addItemToCollection(self.world_set, self.sim.handle_single, h, 0)  # tambahkan satu per satu
        self.z0 = self.sim.getObjectPosition(self.base, -1)[2]          # tinggi badan robot di atas lantai

    def read_geometry(self):                                            # baca dimensi dari scene (aturan dosen)
        pl = self.sim.getObjectPosition(self.left, self.base)           # posisi sendi roda kiri relatif badan
        pr = self.sim.getObjectPosition(self.right, self.base)          # posisi sendi roda kanan relatif badan
        geo = {'r': self.sim.getShapeBB(self.wheel)[0][0] / 2,          # jari-jari roda = setengah diameter bentuk roda
               'L': abs(pl[1] - pr[1]),                                 # jarak antar-roda
               'wheel_x': pl[0]}                                        # posisi sumbu roda di depan pusat badan
        bb = self.sim.getShapeBB(self.base)[0]                          # ukuran badan robot
        geo['R'] = max(bb[0], bb[1]) / 2                                # jari-jari badan (untuk jarak aman)
        self.wheel_x = pl[0]                                            # dipakai pose(): titik acuan = tengah sumbu roda
        geo['sonar'] = []                                               # pose 16 sonar relatif badan
        for s in self.sonars:                                           # setiap sonar
            m = self.sim.getObjectMatrix(s, self.base)                  # matriks 3x4 sonar terhadap badan (MP1)
            geo['sonar'].append([[m[0], m[1], m[2], m[3] - geo['wheel_x']], [m[4], m[5], m[6], m[7]], [m[8], m[9], m[10], m[11]]])  # [R | t] relatif titik tengah sumbu roda
        geo['wmax'] = self.sim.getFloatArrayProperty(self.left, 'maxVelAccelJerk')[0]  # batas kecepatan roda (rad/s)
        return geo                                                      # kembalikan

    def setup(self, sc):                                                # susun arena sesuai skenario (sebelum simulasi)
        x, y, th = sc['start']                                          # pose awal (titik tengah sumbu roda)
        wx = getattr(self, 'wheel_x', 0.0)                              # jarak sumbu roda di depan frame badan
        self.sim.setObjectPosition(self.base, -1, [x - wx * math.cos(th), y - wx * math.sin(th), self.z0])  # posisi frame badan
        self.sim.setObjectOrientation(self.base, -1, [0, 0, th])        # arah robot
        for n, h in self.pool.items():                                  # setiap rintangan
            if n in sc['obs']:                                          # dipakai di skenario ini
                cx, cy, yaw = (list(sc['obs'][n]) + [0.0])[:3]          # pusat tapak dan sudut putar
                ox, oy = self.footprint_center(n)                       # pusat tapak relatif frame benda
                fx = cx - (ox * math.cos(yaw) - oy * math.sin(yaw))     # frame = pusat - R(yaw) * offset
                fy = cy - (ox * math.sin(yaw) + oy * math.cos(yaw))     # R(yaw) * offset, komponen y
                self.sim.setObjectPosition(h, -1, [fx, fy, self.park[n][2]])  # letakkan
                self.sim.setObjectOrientation(h, -1, [0, 0, yaw])       # putar
            else:                                                       # tidak dipakai
                self.sim.setObjectPosition(h, -1, self.park[n])         # kembalikan ke parkiran
                self.sim.setObjectOrientation(h, -1, [0, 0, 0])         # tegak (tanpa putaran)
        for i, h in enumerate(self.targets):                            # penanda target
            pos = list(sc['targets'][i]) + [0.002] if i < len(sc['targets']) else self.target_park[i]  # dipakai atau parkir
            self.sim.setObjectPosition(h, -1, pos)                      # letakkan

    def footprint(self, n):                                             # tapak benda dari custom data scene
        d = self.sim.readCustomTableData(self.pool.get(n) or self.walls[n], 'tapak')  # {'persegi': [...], 'lingkaran': [...]}
        return [list(v) for v in (d.get('persegi') or [])], [list(v) for v in (d.get('lingkaran') or [])]  # daftar kosong bisa {}

    def footprint_center(self, n):                                      # pusat kotak pembatas tapak relatif frame
        rects, circles = self.footprint(n)                              # tapak
        xs = [c[0] - c[2] / 2 for c in rects] + [c[0] + c[2] / 2 for c in rects] + [c[0] - c[2] for c in circles] + [c[0] + c[2] for c in circles]  # semua batas x tapak (persegi dan lingkaran)
        ys = [c[1] - c[3] / 2 for c in rects] + [c[1] + c[3] / 2 for c in rects] + [c[1] - c[2] for c in circles] + [c[1] + c[2] for c in circles]  # semua batas y tapak
        return (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2         # titik tengah

    def world_map(self):                                                # peta semua penghalang aktif (frame dunia)
        out = []                                                        # daftar bentuk
        for n, h in list(self.pool.items()) + list(self.walls.items()):  # rintangan dan dinding
            p = self.sim.getObjectPosition(h, -1)                       # posisi frame
            if abs(p[0]) > 4 or abs(p[1]) > 4:                          # di parkiran, abaikan
                continue                                                # lewati benda di parkiran
            yaw = self.sim.getObjectOrientation(h, -1)[2]               # sudut putar
            c, s = math.cos(yaw), math.sin(yaw)                         # untuk rotasi
            rects, circles = self.footprint(n)                          # tapak relatif frame
            for r in rects:                                             # persegi
                out.append({'nama': n, 'jenis': 'persegi', 'cx': p[0] + c * r[0] - s * r[1], 'cy': p[1] + s * r[0] + c * r[1], 'sx': r[2], 'sy': r[3], 'yaw': yaw})
            for r in circles:                                           # lingkaran
                out.append({'nama': n, 'jenis': 'lingkaran', 'cx': p[0] + c * r[0] - s * r[1], 'cy': p[1] + s * r[0] + c * r[1], 'r': r[2]})  # pusat lingkaran diputar ke frame dunia
        return out                                                      # dipakai uji sonar dan gambar lintasan

    def start(self, dt):                                                # mulai simulasi langkah demi langkah
        self.sim.setFloatProperty(self.sim.handle_scene, 'timeStep', dt)  # langkah waktu simulasi
        self.sim.setStepping(True)                                      # simulator maju hanya saat step()
        self.sim.startSimulation()                                      # mulai

    def stop(self):                                                     # hentikan simulasi, scene kembali ke awal
        self.sim.stopSimulation()                                       # minta berhenti
        while self.sim.getSimulationState() != self.sim.simulation_stopped:  # tunggu benar-benar berhenti
            time.sleep(0.05)                                            # jeda singkat

    def step(self):                                                     # maju satu langkah waktu
        self.sim.step()                                                 # fisika dan sensor satu langkah

    def set_wheels(self, wl, wr):                                       # kecepatan sudut roda kiri dan kanan (rad/s)
        self.sim.setJointTargetVelocity(self.left, float(wl))           # roda kiri
        self.sim.setJointTargetVelocity(self.right, float(wr))          # roda kanan

    def wheel_speeds(self):                                             # kecepatan roda terukur (rad/s)
        return self.sim.getJointVelocity(self.left), self.sim.getJointVelocity(self.right)  # kiri, kanan

    def pose(self):                                                     # pose robot (x, y, theta) di titik tengah sumbu roda
        p = self.sim.getObjectPosition(self.base, -1)                   # posisi frame badan
        th = self.sim.getObjectOrientation(self.base, -1)[2]            # sudut hadap = putaran sumbu z
        return np.array([p[0] + self.wheel_x * math.cos(th), p[1] + self.wheel_x * math.sin(th), th])  # geser ke sumbu roda

    def sonar(self):                                                    # jarak 16 sonar (None bila tidak mendeteksi)
        out = []                                                        # hasil
        for s in self.sonars:                                           # setiap sonar
            r = self.sim.readProximitySensor(s)                         # (terdeteksi, jarak, titik, objek, normal)
            out.append(r[1] if r[0] > 0 else None)                      # hanya jarak, seperti sonar sungguhan
        return out                                                      # 16 nilai

    def sonar_detected_points(self):                                    # titik pantul sebenarnya di frame sensor (hanya untuk uji butir 3)
        out = []                                                        # hasil
        for s in self.sonars:                                           # setiap sonar
            r = self.sim.readProximitySensor(s)                         # (terdeteksi, jarak, titik, objek, normal)
            out.append(list(r[2]) if r[0] > 0 else None)                # titik (x, y, z) di frame sensor
        return out                                                      # 16 nilai

    def time(self):                                                     # waktu simulasi (s)
        return self.sim.getSimulationTime()                             # dari simulator

    def collision(self):                                                # apakah robot menyentuh rintangan/dinding
        return self.sim.checkCollision(self.robot_set, self.world_set)[0] == 1  # True bila bersentuhan

    def clearance(self):                                                # jarak terdekat badan robot ke penghalang (m)
        r = self.sim.checkDistance(self.robot_set, self.world_set, 0)   # (hasil, data jarak, pasangan objek)
        return r[1][6] if r[0] > 0 else float('nan')                    # elemen ke-7 = jarak

# Variables
FOLDER = os.path.dirname(os.path.abspath(__file__))                     # folder program
SCENE = os.path.join(FOLDER, 'scene_soal2.ttt')                         # scene Soal 2
LOG_DIR = os.environ.get('PJBL_LOG') or os.path.join(FOLDER, '..', 'Log')  # folder log CSV (PJBL_LOG: folder lain, mis. Log_demo dari Panel Demo)
DT = 0.05                                                               # langkah waktu simulasi dan kendali (s)
SONAR_RANGE = 1.0                                                       # jangkauan sonar terukur di butir 1 (m)
CFG = dict(                                                             # parameter yang bisa diubah dari terminal
    algo='bug2',                                                        # goal, apf, atau bug2
    v_max=0.35,                                                         # kecepatan maju maksimum (m/s)
    w_max=1.6,                                                          # kecepatan putar maksimum (rad/s)
    k_rho=0.9,                                                          # penguatan jarak pengendali pose (1/s)
    k_alpha=2.2,                                                        # penguatan sudut pengendali pose (1/s)
    goal_tol=0.12,                                                      # target dianggap tercapai (m)
    k_att=1.0,                                                          # penguatan gaya tarik APF
    k_rep=0.02,                                                         # penguatan gaya tolak APF (set B; set A = 0,05)
    d0=0.35,                                                            # jarak pengaruh rintangan APF (m, dari permukaan badan; set A = 0,55)
    goal_fade=0.6,                                                      # gaya tolak melemah bila jarak ke target < nilai ini (m), Ge & Cui
    trap_time=4.0,                                                      # tanpa kemajuan selama ini = terjebak (s)
    trap_gain=0.10,                                                     # kemajuan minimum agar tidak dianggap terjebak (m)
    d_wall=0.40,                                                        # jarak titik acuan ke dinding saat ikut dinding (m)
    k_wall=2.0,                                                         # penguatan koreksi jarak dinding (rad/m)
    v_wall=0.22,                                                        # kecepatan saat ikut dinding (m/s)
    m_tol=0.08,                                                         # toleransi berada di garis-M (m)
    emergency=0.10,                                                     # lapisan keselamatan: celah di bawah ini (m) robot menjauh tanpa berputar
    time_limit=180.0,                                                   # batas waktu satu skenario (s); awalnya 150 s, dinaikkan karena skenario 9 butuh sekitar 150 s
)                                                                       # akhir CFG
SCENARIOS = [                                                           # 10 skenario uji (butir 7); pose (x, y, theta), rintangan nama: (x, y[, yaw])
    dict(no=1, nama='Arena kosong, 3 target', start=(-1.8, -1.8, 0.0), targets=[(1.8, -1.8), (1.8, 1.8), (-1.8, 1.8)], obs={}),  # skenario 1: tanpa rintangan (butir 2 dan pembanding)
    dict(no=2, nama='Satu silinder di tengah jalur', start=(-2.0, 0.0, 0.0), targets=[(2.0, 0.0)], obs={'Silinder1': (0.0, 0.02)}),  # skenario 2: satu silinder tepat di garis lurus
    dict(no=3, nama='Slalom silinder', start=(-2.0, -1.0, 0.0), targets=[(2.0, -1.0), (2.0, 1.4)],  # skenario 3: tiga silinder berselang-seling lalu belok
         obs={'Silinder1': (-1.0, -0.95), 'Silinder2': (0.0, -1.05), 'Silinder3': (1.0, -0.95), 'Silinder4': (2.0, 0.2)}),
    dict(no=4, nama='Lorong di antara dua kotak', start=(-2.0, 0.3, 0.0), targets=[(2.0, -0.3)], obs={'Kotak1': (0.0, 0.75), 'Kotak2': (0.0, -0.75)}),  # skenario 4: lorong 0,9 m di antara dua kotak
    dict(no=5, nama='Hutan silinder', start=(-2.0, -2.0, 0.785), targets=[(2.0, 2.0)],  # skenario 5: enam silinder acak di jalur diagonal
         obs={'Silinder1': (-1.0, -0.8), 'Silinder2': (-0.3, -1.2), 'Silinder3': (0.0, 0.0), 'Silinder4': (0.7, 0.5),
              'Silinder5': (1.1, 1.3), 'Silinder6': (-0.8, 0.6)}),
    dict(no=6, nama='Jalan buntu U di depan robot', start=(-2.0, 0.0, 0.0), targets=[(2.0, 0.0)], obs={'RintanganU1': (0.0, 0.0, 0.0)}),  # skenario 6: U terbuka ke arah robot (jalan buntu)
    dict(no=7, nama='Jalan buntu U lalu target kedua', start=(-2.0, -1.2, 0.5), targets=[(1.9, 0.3), (-1.8, 1.9)],  # skenario 7: U miring di jalur target 1
         obs={'RintanganU1': (0.4, -0.2, math.atan2(-1.5, -3.9) + math.pi), 'Silinder1': (-0.4, 1.4)}),
    dict(no=8, nama='Dinding panjang melintang', start=(-2.0, 0.0, 0.0), targets=[(2.0, 0.0)], obs={'DindingPanjang': (0.0, 0.0)}),  # skenario 8: dinding 2 m melintang tegak lurus jalur
    dict(no=9, nama='Dua jalan buntu U', start=(-2.0, 1.2, 0.0), targets=[(2.0, 1.2), (-2.0, -1.2)],  # skenario 9: dua U, satu per target
         obs={'RintanganU1': (0.0, 1.2, 0.0), 'RintanganU2': (-0.6, -0.36, math.atan2(-0.514, -0.857))}),
    dict(no=10, nama='Tur 3 target dengan campuran rintangan', start=(-2.0, -2.0, 0.0), targets=[(1.8, -1.0), (0.0, 1.8), (-1.8, 0.4)],  # skenario 10: tiga target dengan kotak, silinder, dinding
         obs={'Kotak1': (0.3, -1.4), 'Silinder1': (1.0, 0.4), 'Silinder2': (-0.9, 1.2), 'DindingPanjang': (-0.9, -0.6)}),
]                                                                       # akhir daftar skenario
GEO = {}                                                                # parameter robot, diisi dari scene
STATE = {'mode': '-', 'sc': 0, 'target': 0}                             # status untuk log
STEP_LOG = None                                                         # penulis CSV per langkah

# Motion Functions
def tick(robot, rec):                                                   # satu langkah simulasi + pengukuran
    robot.step()                                                        # maju satu langkah
    hit = robot.collision()                                             # bersentuhan dengan penghalang?
    if hit and not rec['in_hit']:                                       # awal sentuhan baru
        rec['hits'] += 1                                                # hitung kejadian tabrakan
    rec['in_hit'] = hit                                                 # ingat status sentuhan
    rec['clear'] = min(rec['clear'], robot.clearance())                 # jarak aman minimum

def drive(robot, v, w):                                                 # kirim (v, omega) ke roda dengan batas kecepatan roda
    wl, wr = wheel_speeds_from(v, w)                                    # kinematika balik diferensial
    k = max(1.0, abs(wl) / GEO['wmax'], abs(wr) / GEO['wmax'])          # skala bila melewati batas roda
    robot.set_wheels(wl / k, wr / k)                                    # bagi sama agar lengkung lintasan tetap
    return wl / k, wr / k                                               # kecepatan roda yang dikirim

def run_scenario(robot, sc, algo, writer):                              # jalankan satu skenario sampai selesai atau habis waktu
    robot.setup(sc)                                                     # susun arena
    robot.start(DT)                                                     # mulai simulasi
    rec = {'hits': 0, 'in_hit': False, 'clear': float('inf')}           # catatan pengukuran
    STATE['sc'] = sc['no']                                              # untuk log
    p_prev, length, reached, escapes = robot.pose()[:2], 0.0, 0, 0      # posisi sebelumnya, panjang lintasan, target tercapai, jumlah lolos buntu
    for k, goal in enumerate(sc['targets']):                            # setiap target berurutan (M5 Multi-Pose)
        goal = np.array(goal)                                           # target sebagai vektor
        STATE['target'] = k + 1                                         # nomor target
        mode = 'GO'                                                     # mulai dengan mode menuju target
        leg_start = robot.pose()[:2]                                    # awal garis-M (posisi saat target ini mulai)
        best, t_best = np.linalg.norm(goal - leg_start), robot.time()   # jarak terbaik dan waktunya (deteksi terjebak)
        hit_dist, t_follow = None, 0.0                                  # data Bug2
        while robot.time() < CFG['time_limit']:                         # batas waktu skenario
            pose = robot.pose()                                         # pose sekarang
            rho = np.linalg.norm(goal - pose[:2])                       # jarak ke target
            if rho < CFG['goal_tol']:                                   # target tercapai
                reached += 1                                            # hitung
                break                                                   # lanjut target berikutnya
            dist = robot.sonar()                                        # 16 jarak sonar (dibaca sekali per langkah)
            pts = sonar_points(dist)                                    # titik rintangan di frame robot (butir 3)
            gaps = [d for d in dist if d is not None]                   # celah dari permukaan badan = jarak sonar itu sendiri
            g_r = world_to_robot(goal, pose)                            # target di frame robot
            if mode == 'GO':                                            # mode menuju target
                if algo == 'goal':                                      # go-to-goal murni (butir 2)
                    v, w = pose_control(g_r)                            # go-to-goal tanpa penghindaran
                else:                                                   # APF (butir 4)
                    v, w = apf(g_r, pts, gaps)                                # arah resultan gaya APF
                if rho < best - CFG['trap_gain']:                       # ada kemajuan
                    best, t_best = rho, robot.time()                    # catat
                elif algo == 'bug2' and robot.time() - t_best > CFG['trap_time']:  # lama tidak maju = terjebak
                    mode, hit_dist, t_follow = 'FOLLOW', rho, robot.time()  # pindah ke ikut dinding (Bug2)
            else:                                                       # mode ikut dinding (butir 5)
                v, w = wall_follow(pts)                                 # menyusuri rintangan, dinding di kanan
                on_line = m_line_distance(pose[:2], leg_start, goal) < CFG['m_tol']  # berada di garis-M?
                if on_line and rho < hit_dist - 0.15 and robot.time() - t_follow > 2.0:  # syarat keluar Bug2
                    mode, best, t_best = 'GO', rho, robot.time()        # kembali menuju target
                    escapes += 1                                        # hitung lolos jalan buntu
            if gaps and min(gaps) < CFG['emergency']:                   # lapisan keselamatan: terlalu dekat rintangan
                i = int(np.argmin(gaps))                                # sonar dengan celah terkecil
                ang = math.atan2(pts[i][1], pts[i][0])                  # arah titik terdekat
                v, w = (-0.06 if math.cos(ang) > 0 else 0.06), 0.0      # menjauh lurus, jangan berputar (sudut badan menyapu)
            STATE['mode'] = mode                                        # untuk tampilan terminal
            wl, wr = drive(robot, v, w)                                 # kirim ke roda
            tick(robot, rec)                                            # maju satu langkah
            p = robot.pose()                                            # pose baru
            length += np.linalg.norm(p[:2] - p_prev)                    # tambah panjang lintasan
            p_prev = p[:2]                                              # simpan
            if STEP_LOG is not None:                                    # catat per langkah
                ml, mr = robot.wheel_speeds()                           # kecepatan roda terukur
                d = [x for x in dist if x is not None]                  # bacaan sonar langkah ini
                STEP_LOG.writerow([sc['no'], algo, round(robot.time(), 3), k + 1, mode, *np.round(p, 4), round(v, 4), round(w, 4),
                                   round(wl, 4), round(wr, 4), round(ml, 4), round(mr, 4), round(min(d), 4) if d else ''])
        else:                                                           # waktu habis sebelum target tercapai
            break                                                       # hentikan skenario
    t_end = robot.time()                                                # waktu tempuh
    done = reached == len(sc['targets']) and rec['hits'] == 0           # tuntas: semua target, tanpa tabrakan, dalam batas waktu
    writer.writerow([sc['no'], sc['nama'], algo, int(done), reached, len(sc['targets']), rec['hits'], round(t_end, 2),
                     round(length, 3), round(rec['clear'], 4), escapes])  # satu baris per skenario
    print(f"skenario {sc['no']:2d} {algo:5s}: {'TUNTAS' if done else 'GAGAL '}  target {reached}/{len(sc['targets'])}  tabrakan {rec['hits']}"
          f"  waktu {t_end:6.1f} s  lintasan {length:5.2f} m  jarak aman {rec['clear']:.3f} m  lolos buntu {escapes}")
    robot.stop()                                                        # scene kembali ke awal
    return done                                                         # True bila tuntas

# Mathematical Equations
def wrap(a):                                                            # sudut ke rentang (-pi, pi]
    return math.atan2(math.sin(a), math.cos(a))                         # lewat sin dan cos

def wheel_speeds_from(v, w):                                            # kinematika balik robot diferensial (M2)
    return (v - w * GEO['L'] / 2) / GEO['r'], (v + w * GEO['L'] / 2) / GEO['r']  # omega kiri, omega kanan

def body_speed_from(wl, wr):                                            # kinematika maju robot diferensial
    return GEO['r'] * (wl + wr) / 2, GEO['r'] * (wr - wl) / GEO['L']    # v, omega

def world_to_robot(p, pose):                                            # titik dunia -> frame robot (MP1)
    c, s = math.cos(pose[2]), math.sin(pose[2])                         # rotasi badan
    d = np.array(p) - pose[:2]                                          # selisih posisi
    return np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1]])        # R(theta)^T (p - pose)

def sensor_to_robot(i, p_s):                                            # titik di frame sonar ke-i -> frame robot: p_r = R p_s + t (MP1)
    M = np.array(GEO['sonar'][i])                                       # matriks [R | t] 3 x 4 dari scene
    return M[:, :3] @ np.array(p_s) + M[:, 3]                           # rotasi lalu translasi

def sonar_points(dist):                                                 # bacaan sonar -> titik rintangan di frame robot (butir 3)
    pts = []                                                            # hasil
    for i, d in enumerate(dist):                                        # setiap sonar
        if d is not None:                                               # hanya yang mendeteksi
            pts.append(sensor_to_robot(i, [0.0, 0.0, d])[:2])           # sonar hanya memberi jarak: titik dianggap di sumbu z sonar
    return np.array(pts).reshape(-1, 2)                                 # N x 2

def pose_control(g_r):                                                  # pengendali pose go-to-goal (M4)
    rho = math.hypot(g_r[0], g_r[1])                                    # jarak ke target
    alpha = math.atan2(g_r[1], g_r[0])                                  # arah target relatif hadap robot
    v = min(CFG['v_max'], CFG['k_rho'] * rho) * max(0.0, math.cos(alpha))  # maju sebanding jarak, berhenti bila target di belakang
    w = max(-CFG['w_max'], min(CFG['w_max'], CFG['k_alpha'] * alpha))   # putar sebanding galat arah
    return v, w                                                         # perintah

def apf(g_r, pts, gaps):                                                # Artificial Potential Field di frame robot (butir 4)
    rho = math.hypot(g_r[0], g_r[1])                                    # jarak ke target
    F = CFG['k_att'] * g_r / max(rho, 1e-6) * min(rho, 1.0)             # gaya tarik: menuju target, besar dibatasi
    c_min = SONAR_RANGE                                                 # celah terkecil
    fade = min(1.0, rho / CFG['goal_fade'])                             # dekat target: gaya tolak dilemahkan (atasi GNRON)
    for p, gap in zip(pts, gaps):                                       # setiap titik rintangan dan celahnya
        dc = math.hypot(p[0], p[1])                                     # jarak titik dari titik acuan robot (untuk arah gaya)
        c = max(min(gap, dc - GEO['R']), 0.02)                          # celah konservatif: jarak sonar atau |p| - R, ambil yang kecil
        c_min = min(c_min, c)                                           # catat celah terkecil
        if c < CFG['d0']:                                               # di dalam jarak pengaruh
            mag = fade * CFG['k_rep'] * (1 / c - 1 / CFG['d0']) / (c * c)  # besar gaya tolak
            F = F - min(mag, 5.0) * p / dc                              # arah menjauhi titik
    alpha = math.atan2(F[1], F[0])                                      # arah resultan relatif hadap robot
    slow = max(0.0, min(1.0, (c_min - 0.05) / 0.30))                    # pelan bila dekat rintangan
    v = min(CFG['v_max'], CFG['k_rho'] * rho) * max(0.0, math.cos(alpha)) * slow  # maju
    w = max(-CFG['w_max'], min(CFG['w_max'], CFG['k_alpha'] * alpha))   # putar ke arah resultan
    return v, w                                                         # perintah

def wall_follow(pts):                                                   # ikut dinding dengan dinding di kanan (Bug2, butir 5)
    near = pts[np.hypot(pts[:, 0], pts[:, 1]) < 0.9] if len(pts) else pts  # titik dalam 0,9 m
    if len(near) == 0:                                                  # dinding hilang (melewati sudut)
        return CFG['v_wall'] * 0.8, -0.8                                # belok kanan mencari dinding
    i = np.argmin(np.hypot(near[:, 0], near[:, 1]))                     # titik terdekat
    phi = math.atan2(near[i, 1], near[i, 0])                            # arah titik terdekat
    dc = math.hypot(near[i, 0], near[i, 1])                             # jaraknya
    corr = max(-0.8, min(0.8, CFG['k_wall'] * (dc - CFG['d_wall'])))    # terlalu jauh: belok ke dinding, terlalu dekat: menjauh
    alpha = wrap(phi + math.pi / 2 - corr)                              # arah singgung dinding + koreksi jarak
    v = CFG['v_wall'] * max(0.0, math.cos(alpha))                       # maju bila arah sudah benar
    w = max(-CFG['w_max'], min(CFG['w_max'], CFG['k_alpha'] * alpha))   # putar
    return v, w                                                         # perintah

def m_line_distance(p, a, b):                                           # jarak titik p ke garis-M dari a ke b
    ab = np.array(b) - a                                                # vektor garis
    return abs(ab[0] * (p[1] - a[1]) - ab[1] * (p[0] - a[0])) / max(np.linalg.norm(ab), 1e-9)  # |perkalian silang| / panjang

def surface_distance(pt, m):                                            # jarak titik ke permukaan satu bentuk peta (uji sonar)
    if m['jenis'] == 'lingkaran':                                       # silinder
        return abs(math.hypot(pt[0] - m['cx'], pt[1] - m['cy']) - m['r'])  # |jarak ke pusat - jari-jari|
    c, s = math.cos(m['yaw']), math.sin(m['yaw'])                       # rotasi persegi
    dx, dy = pt[0] - m['cx'], pt[1] - m['cy']                           # relatif pusat
    lx, ly = abs(c * dx + s * dy), abs(-s * dx + c * dy)                # koordinat lokal (dicerminkan ke kuadran 1)
    ox, oy = lx - m['sx'] / 2, ly - m['sy'] / 2                         # kelebihan dari tepi
    if ox > 0 or oy > 0:                                                # di luar persegi
        return math.hypot(max(ox, 0), max(oy, 0))                       # jarak ke tepi/sudut
    return -max(ox, oy)                                                 # di dalam: jarak ke tepi terdekat

# Tests and Main
def open_log(name, header):                                             # buka CSV baru di folder Log
    os.makedirs(LOG_DIR, exist_ok=True)                                 # buat folder bila belum ada
    f = open(os.path.join(LOG_DIR, name), 'w', newline='', encoding='utf8')  # berkas baru
    w = csv.writer(f)                                                   # penulis CSV
    w.writerow(header)                                                  # judul kolom
    return f, w                                                         # berkas dan penulis

def test_directions(robot):                                             # butir 1: arah putar roda
    f, w = open_log('uji_arah_roda.csv', ['uji', 'wl_rad_s', 'wr_rad_s', 'dx_m', 'dy_m', 'dtheta_deg', 'v_teori', 'w_teori', 'v_ukur', 'w_ukur'])
    for name, wl, wr in [('roda kiri saja', 2.0, 0.0), ('roda kanan saja', 0.0, 2.0), ('keduanya maju', 2.0, 2.0), ('berputar di tempat', -2.0, 2.0)]:
        robot.setup(dict(start=(0.0, 0.0, 0.0), targets=[], obs={}))   # robot di tengah arena kosong
        robot.start(DT)                                                 # mulai
        for _ in range(10):                                             # diam 0,5 s agar tenang
            robot.step()                                                # diam
        p0, t0 = robot.pose(), robot.time()                             # pose awal
        robot.set_wheels(wl, wr)                                        # putar roda
        for _ in range(20):                                             # 1 detik percepatan roda
            robot.step()                                                # percepatan roda
        p0, t0 = robot.pose(), robot.time()                             # mulai mengukur saat kecepatan stabil
        for _ in range(40):                                             # 2 detik
            robot.step()                                                # pengukuran
        p1, t1 = robot.pose(), robot.time()                             # pose akhir
        robot.stop()                                                    # selesai
        d = world_to_robot(p1[:2], p0)                                  # perpindahan dalam frame robot saat mulai ukur
        dth = math.degrees(wrap(p1[2] - p0[2]))                         # perubahan arah
        vt, wt = body_speed_from(wl, wr)                                # teori kinematika maju
        w.writerow([name, wl, wr, round(d[0], 4), round(d[1], 4), round(dth, 2), round(vt, 4), round(wt, 4),
                    round(d[0] / (t1 - t0), 4), round(math.radians(dth) / (t1 - t0), 4)])
        print(f'{name:20s}: maju {d[0]:+.3f} m, geser {d[1]:+.3f} m, putar {dth:+7.2f} deg  (v teori {vt:.3f}, ukur {d[0] / (t1 - t0):.3f} m/s;'
              f' w teori {wt:.3f}, ukur {math.radians(dth) / (t1 - t0):.3f} rad/s)')
    f.close()                                                           # tutup log
    f, w = open_log('pose_sonar.csv', ['sonar', 'x_m', 'y_m', 'arah_deg'])  # tabel pose sonar
    for i, M in enumerate(GEO['sonar']):                                # setiap sonar
        w.writerow([i, round(M[0][3], 4), round(M[1][3], 4), round(math.degrees(math.atan2(M[1][2], M[0][2])), 1)])  # posisi dan arah sumbu z
    f.close()                                                           # tutup log

def test_sonar(robot):                                                  # butir 3: titik sonar vs permukaan rintangan sebenarnya
    sc = dict(start=(0.0, 0.0, 0.0), targets=[], obs={'Silinder1': (0.75, 0.35), 'Kotak1': (-0.2, -0.95), 'Silinder2': (-0.85, 0.45),
                                                       'DindingPanjang': (1.45, -0.6)})  # tata letak uji
    f, w = open_log('uji_sonar.csv', ['putaran_deg', 'sonar', 'jarak_m', 'xr', 'yr', 'xw', 'yw', 'galat_permukaan_m', 'benda', 'galat_titik_asli_m'])
    errs, errs_true = [], []                                            # galat model sumbu, galat titik pantul asli
    for deg in range(0, 360, 30):                                       # robot diputar tiap 30 derajat
        sc['start'] = (0.0, 0.0, math.radians(deg))                     # arah robot
        robot.setup(sc)                                                 # susun arena
        robot.start(DT)                                                 # mulai
        for _ in range(6):                                              # beberapa langkah agar sensor terbarui
            robot.step()                                                # sensor diperbarui
        pose, dist, wmap = robot.pose(), robot.sonar(), robot.world_map()  # data
        true_pts = robot.sonar_detected_points()                        # titik pantul sebenarnya (pembanding)
        robot.stop()                                                    # selesai
        for i, d in enumerate(dist):                                    # setiap sonar
            if d is None:                                               # tidak mendeteksi
                continue                                                # lewati sonar ini
            pr = sonar_points([d if j == i else None for j in range(16)])[0]  # titik di frame robot
            c, s = math.cos(pose[2]), math.sin(pose[2])                 # rotasi badan
            pw = pose[:2] + np.array([c * pr[0] - s * pr[1], s * pr[0] + c * pr[1]])  # titik di frame dunia
            e, ob = min((surface_distance(pw, m), m['nama']) for m in wmap)  # jarak ke permukaan terdekat
            errs.append(e)                                              # simpan
            qr = sensor_to_robot(i, true_pts[i])                        # titik pantul asli lewat transformasi yang sama
            qw = pose[:2] + np.array([c * qr[0] - s * qr[1], s * qr[0] + c * qr[1]])  # ke frame dunia
            et = min(surface_distance(qw, m) for m in wmap)             # harus mendekati nol bila transformasi benar
            errs_true.append(et)                                        # simpan
            w.writerow([deg, i, round(d, 4), round(pr[0], 4), round(pr[1], 4), round(pw[0], 4), round(pw[1], 4), round(e, 4), ob, round(et, 5)])
    f.close()                                                           # tutup log
    json.dump(wmap, open(os.path.join(LOG_DIR, 'peta_uji_sonar.json'), 'w'), indent=1)  # peta untuk gambar
    print(f'uji sonar: {len(errs)} titik, galat permukaan rata-rata {np.mean(errs) * 1000:.1f} mm, median {np.median(errs) * 1000:.1f} mm,'
          f' maksimum {np.max(errs) * 1000:.1f} mm; titik pantul asli lewat transformasi yang sama: maksimum {np.max(errs_true) * 1000:.2f} mm')

def main():                                                             # titik masuk program
    global GEO, STEP_LOG                                                # diisi di fungsi ini
    ap = argparse.ArgumentParser(description='Soal 2 Obstacle Avoidance P3DX')  # pembaca opsi terminal
    ap.add_argument('--uji-arah', action='store_true')                  # butir 1
    ap.add_argument('--uji-sonar', action='store_true')                 # butir 3
    ap.add_argument('--skenario', default='')                           # nomor skenario, daftar "1,6", atau "semua"
    ap.add_argument('--algoritma', choices=['goal', 'apf', 'bug2'], default='bug2')  # algoritma navigasi
    ap.add_argument('--label', default='')                              # akhiran nama log
    ap.add_argument('--k-rep', type=float)                              # set parameter alternatif
    ap.add_argument('--d0', type=float)                                 # set parameter alternatif
    ap.add_argument('--batas-waktu', type=float)                        # batas waktu skenario (s)
    a = ap.parse_args()                                                 # baca opsi
    if a.k_rep: CFG['k_rep'] = a.k_rep                                  # ganti penguatan tolak
    if a.d0: CFG['d0'] = a.d0                                           # ganti jarak pengaruh
    if a.batas_waktu: CFG['time_limit'] = a.batas_waktu                 # ganti batas waktu

    robot = Robot(SCENE)                                                # sambung dan buka scene
    GEO = robot.read_geometry()                                         # dimensi dari scene
    os.makedirs(LOG_DIR, exist_ok=True)                                 # folder log
    json.dump(GEO, open(os.path.join(LOG_DIR, 'geometri.json'), 'w'), indent=1)  # simpan untuk laporan
    print(f"Geometri dari scene: r = {GEO['r']:.4f} m, L = {GEO['L']:.4f} m, R badan = {GEO['R']:.3f} m, roda maks {GEO['wmax']:.2f} rad/s")  # tampilkan geometri yang dibaca
    if a.uji_arah: test_directions(robot)                               # butir 1
    if a.uji_sonar: test_sonar(robot)                                   # butir 3
    if a.skenario:                                                      # butir 2, 4, 5, 7
        nos = range(1, 11) if a.skenario == 'semua' else [int(x) for x in a.skenario.split(',')]  # daftar skenario
        tag = a.algoritma + (('_' + a.label) if a.label else '')        # nama log
        f, w = open_log(f'skenario_{tag}.csv', ['skenario', 'nama', 'algoritma', 'tuntas', 'target_tercapai', 'target_total', 'tabrakan',
                                                 'waktu_s', 'panjang_m', 'jarak_aman_m', 'lolos_buntu'])
        fs, STEP_LOG = open_log(f'langkah_{tag}.csv', ['skenario', 'algoritma', 't', 'target', 'mode', 'x', 'y', 'theta', 'v', 'w',
                                                       'wl_cmd', 'wr_cmd', 'wl', 'wr', 'sonar_min'])
        maps = {}                                                       # peta tiap skenario
        for sc in SCENARIOS:                                            # setiap skenario terpilih
            if sc['no'] in nos:                                         # hanya skenario yang diminta
                robot.setup(sc)                                         # susun dulu untuk merekam peta
                maps[sc['no']] = dict(nama=sc['nama'], start=sc['start'], targets=sc['targets'], peta=robot.world_map())  # simpan peta skenario untuk gambar
                run_scenario(robot, sc, a.algoritma, w)                 # jalankan
                f.flush()                                               # simpan segera
        f.close()                                                       # tutup log skenario
        fs.close()                                                      # tutup log langkah
        json.dump(maps, open(os.path.join(LOG_DIR, f'peta_skenario_{tag}.json'), 'w'), indent=1)  # peta untuk gambar lintasan

if __name__ == '__main__':                                              # hanya bila dijalankan langsung
    main()                                                              # jalankan program
