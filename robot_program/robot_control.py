import socket                                             # TCP JSON: 10001 perintah gerak, 10000 torsi sendi
import json                                               # format pesan TCP JSON
import time
import math
import struct                                             # ubah register Modbus ke Float32
import threading                                          # baca data di latar belakang
import csv                                                # simpan log gerak ke berkas CSV
import os                                                 # lokasi berkas home.json di folder program
import numpy as np                                        # matriks 4x4 dan Jacobian
from pymodbus.client import ModbusTcpClient               # Modbus TCP 6502: sudut, suhu, tegangan, arus, TCP, inpos

# Configuration
ROBOT_IP = "10.5.5.100"                                   # IP controller JAKA
PORT_STATUS = 10000                                       # JSON status (torsi)
PORT_COMM = 10001                                         # JSON perintah
PORT_MODBUS = 6502                                        # Modbus TCP, samakan dengan Port Number di Modbus Setup JAKA App

JOINT_LIMIT = [(-360, 360), (-85, 265), (-175, 175), (-85, 265), (-360, 360), (-360, 360)]   # batas sendi ZU5 (derajat)
CADANGAN = 5                                              # jarak aman dari batas sendi (derajat)
Z_MIN = 100                                               # tinggi TCP minimum (mm), sesuaikan dengan meja
KECEPATAN_MAKS = 70                                      # kecepatan sendi maksimum (deg/s)
PERCEPATAN = 60                                           # batas percepatan untuk perencana lintasan controller (deg/s^2), bukan untuk perhitungan
TOL_SAMPAI = 0.2                                          # robot dianggap sampai bila semua sendi dalam 0,2 derajat dari target
BATAS_DIAM = 5                                            # gerak titik dibatalkan bila robot diam lebih dari 5 s sebelum sampai
LOG_INTERVAL = 0.1                                        # selang baris data log (s): 0.1, 0.5, atau 1, dipilih dari UI
JEDA_TITIK = 5                                            # robot ditahan di tiap titik (s) supaya torsi port 10000 terbaca beberapa kali
HOME = [0.0, 90.0, -90.0, 90.0, 90.0, 0.0]                # pose Home cadangan (derajat); bila ada home.json, isinya yang dipakai
HOME_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "home.json")   # Home yang disimpan tombol Jadikan pose ini Home
HOME_TCP = [-421.34, 246.79, 358.25, -178.14, 0.01, 46.0] # Home sebagai koordinat TCP (x, y, z mm, rx, ry, rz deg); None = pakai sudut HOME

DH = [(0.32016, 90.0116, 119.6495),                       # DH standar (a, alpha, d) mm dan derajat, seperti sim_total.py
      (430.5155, -0.27178, 0.0),                          # nilai cadangan, diganti get_dh_param saat terhubung
      (368.7114, 0.06422, 0.0),
      (0.33378, 89.99325, -114.2421),
      (0.09325, -90.00155, 113.7101),
      (0.0, 0.0, 107.567)]
HOMEOFF = [0.0] * 6                                       # offset nol tiap sendi dari controller (derajat)
BASIS = np.eye(4)                                         # koreksi kecil base dari kalibrasi controller
TOOL = np.eye(4)                                          # flange ke TCP, dibaca dari Modbus (TCP_OFFSET)

def set_dh(dh_param):                                     # get_dh_param [alpha, a, d, homeoff] (Modified DH) ke DH standar
    global DH, HOMEOFF, BASIS                             # Modified: Rx(alpha_i-1) Tx(a_i-1) Rz(theta_i) Tz(d_i)
    alpha, a, d, off = [list(map(float, baris)) for baris in dh_param]   # empat baris jadi daftar angka
    DH = [(a[i + 1], alpha[i + 1], d[i]) for i in range(5)] + [(0.0, 0.0, d[5])]   # Rx, Tx geser satu baris: Rz Tz Tx Rx, FK identik
    HOMEOFF = off                                         # offset nol sendi
    BASIS = A((a[0], alpha[0], 0.0), 0.0)                 # sisa baris pertama: Rx(alpha0) Tx(a0)

# Forward Kinematics
def A(baris, theta):                                      # matriks DH standar: Rz(theta) Tz(d) Tx(a) Rx(alpha), sudut derajat
    a, alpha, d = baris
    ct, st = math.cos(math.radians(theta)), math.sin(math.radians(theta))
    ca, sa = math.cos(math.radians(alpha)), math.sin(math.radians(alpha))
    return np.array([[ct, -st * ca, st * sa, a * ct],
                     [st, ct * ca, -ct * sa, a * st],
                     [0, sa, ca, d],
                     [0, 0, 0, 1.0]])

def frame(q, dh=None, basis=None, homeoff=None):          # daftar frame 0..6 (frame 6 = flange), mm
    dh = dh or DH                                         # bawaan: DH dari controller
    F = [BASIS if basis is None else basis]               # frame 0 = base
    for i in range(6):
        F.append(F[-1] @ A(dh[i], q[i] + (HOMEOFF if homeoff is None else homeoff)[i]))   # T0(i+1) = T0i A(i+1)
    return F

def rpy_to_matrix(x, y, z, rx, ry, rz):                   # pose JAKA (mm, derajat) ke matriks 4x4: R = Rz Ry Rx
    cx, sx = math.cos(math.radians(rx)), math.sin(math.radians(rx))
    cy, sy = math.cos(math.radians(ry)), math.sin(math.radians(ry))
    cz, sz = math.cos(math.radians(rz)), math.sin(math.radians(rz))
    T = np.eye(4)
    T[:3, :3] = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]]) @ np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]]) @ np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    T[:3, 3] = [x, y, z]
    return T

def matrix_to_rpy(T):                                     # matriks 4x4 ke pose JAKA (x, y, z, rx, ry, rz): kebalikan rpy_to_matrix
    R = T[:3, :3]
    ry = math.degrees(math.asin(max(-1.0, min(1.0, -R[2, 0]))))
    rx = math.degrees(math.atan2(R[2, 1], R[2, 2]))
    rz = math.degrees(math.atan2(R[1, 0], R[0, 0]))
    return [float(T[0, 3]), float(T[1, 3]), float(T[2, 3]), rx, ry, rz]

def fk(q):                                                # pose TCP 4x4 = flange x tool
    return frame(q)[6] @ TOOL

# Jacobian
def jacobian(q, F=None):                                  # Jacobian geometri di flange: [v; w], mm/rad dan rad/rad
    F = F or frame(q)
    J = np.zeros((6, 6))
    for i in range(6):
        z, o = F[i][:3, 2], F[i][:3, 3]                   # sumbu sendi i+1 = z frame i, titik asalnya o
        J[:3, i] = np.cross(z, F[6][:3, 3] - o)           # bagian linear: z x (p6 - o)
        J[3:, i] = z                                      # bagian sudut: z
    return J

# Conformal Geometric Algebra (Wang dkk., 2018)
GRADE = [bin(i).count("1") for i in range(32)]            # ruang 5D e1..e5 (e4^2 = +1, e5^2 = -1), multivektor = array 32, indeks = bitmask blade

def blade_product(a, b):                                  # hasil dan tanda perkalian dua blade basis
    s, x = 0, a >> 1
    while x:                                              # hitung jumlah tukar urutan vektor basis
        s += bin(x & b).count("1")
        x >>= 1
    tanda = -1.0 if s % 2 else 1.0                        # tukar ganjil = tanda negatif
    if a & b & 16:                                        # e5 * e5 = -1
        tanda = -tanda
    return a ^ b, tanda                                   # blade hasil = XOR bitmask

def product(x, y, syarat):                                # perkalian umum dua multivektor, syarat memilih pasangan blade
    z = np.zeros(32)
    for i in np.nonzero(x)[0]:
        for j in np.nonzero(y)[0]:
            if syarat(i, j):
                k, t = blade_product(i, j)
                z[k] += t * x[i] * y[j]
    return z

def gp(x, y): return product(x, y, lambda i, j: True)                                       # perkalian geometri
def op(x, y): return product(x, y, lambda i, j: i & j == 0)                                 # perkalian luar (wedge)
def ip(x, y): return product(x, y, lambda i, j: GRADE[i ^ j] == abs(GRADE[i] - GRADE[j]))   # perkalian dalam

def vector(v):                                            # vektor 3D (x, y, z) ke multivektor
    z = np.zeros(32)
    z[1], z[2], z[4] = v                                  # e1, e2, e3
    return z

E_INF = np.zeros(32); E_INF[8] = 1; E_INF[16] = 1         # titik tak hingga = e4 + e5
E_0 = np.zeros(32); E_0[8] = -0.5; E_0[16] = 0.5          # titik asal = (e5 - e4) / 2
I5 = np.zeros(32); I5[31] = 1                             # pseudoskalar

def point(x):                                             # Tabel II: P = x + 1/2 x^2 e_inf + e_0
    x = np.asarray(x, float)
    return vector(x) + 0.5 * (x @ x) * E_INF + E_0

def sphere(c, r): return point(c) - 0.5 * r * r * E_INF   # Tabel II: S = P - 1/2 r^2 e_inf
def plane(n, d): return vector(n) + d * E_INF             # Tabel II: pi = n + d e_inf
def line(a, b): return op(op(point(a), point(b)), E_INF)  # pers. (24)-(27): L* = Pa ^ Pb ^ e_inf
def dual(X): return gp(X, I5 / gp(I5, I5)[0])             # X* = X I5^-1

def to_euclid(P):                                         # titik konformal ke (x, y, z)
    P = P / -ip(E_INF, P)[0]                              # normalisasi: -e_inf . P = 1
    return np.array([P[1], P[2], P[4]])

def point_pair(S2, S4, pi):                               # pers. (22)-(23): Q3 = S2 ^ S4 ^ pi, lalu dua titik P3
    T = dual(op(op(S2, S4), pi))                          # pasangan titik (dual)
    kuadrat = max(gp(T, T)[0], 0.0)                       # < 0 berarti bola tidak berpotongan; dibulatkan ke 0 (lengan lurus),
    v = ip(E_INF, T)                                      # titik yang benar-benar tak terjangkau ditolak oleh refine()
    v_inv = v / gp(v, v)[0]
    hasil = []
    for tanda in (1, -1):                                 # P = (T +- sqrt(T^2)) (e_inf . T)^-1
        skalar = np.zeros(32); skalar[0] = tanda * math.sqrt(kuadrat)
        hasil.append(to_euclid(gp(T + skalar, v_inv)))
    return hasil

def line_angle(a0, a1, b0, b1, sumbu):                    # pers. (28)-(30): cos dari dua garis, tanda dari sumbu sendi
    L1, L2 = line(a0, a1), line(b0, b1)
    cos = gp(L1, L2)[0] / math.sqrt(abs(gp(L1, L1)[0] * gp(L2, L2)[0]))   # cos = L1 . L2 / (|L1| |L2|)
    tanda = 1 if np.cross(np.subtract(a1, a0), np.subtract(b1, b0)) @ sumbu >= 0 else -1   # arah putar terhadap sumbu sendi
    return tanda * math.degrees(math.acos(max(-1.0, min(1.0, cos))))

# Inverse Kinematics (analitik + CGA)
def nominal_dh():                                         # bentuk ideal tabel DH untuk rumus analitik (tanpa galat kalibrasi)
    return [(a if abs(a) > 5 else 0.0, round(alpha / 90) * 90, d) for a, alpha, d in DH]

def arm_points(F, D):                                     # titik P2, P3, P4 di bidang lengan + o4, o5
    z1 = F[1][:3, 2]                                      # sumbu J2 (sejajar J3, J4)
    o1, o2, o4 = F[1][:3, 3], F[2][:3, 3], F[4][:3, 3]
    return o1, o2 - ((o2 - o1) @ z1) * z1, o4 - D * z1, o4, F[5][:3, 3]   # P2, P3 (o2 diproyeksikan), P4, o4, o5

def zero_angles(nom, D):                                  # sudut antar garis saat q = 0 (pengganti konstanta manual)
    F = frame([0] * 6, nom, np.eye(4), [0] * 6)
    P2, P3, P4, o4, o5 = arm_points(F, D)
    z1 = F[1][:3, 2]
    return [line_angle([0, 0, 0], P2, P2, P3, z1), line_angle(P2, P3, P3, P4, z1), line_angle(P3, P4, o4, o5, z1)]

def ik(T_tcp, q_ref):                                     # pose TCP (4x4, mm) ke sudut sendi: (q, pesan), q = None bila tak terjangkau
    T = T_tcp @ np.linalg.inv(TOOL)                       # target flange
    nom = nominal_dh()
    d1, d5, d6 = nom[0][2], nom[4][2], nom[5][2]
    D = nom[1][2] + nom[2][2] + nom[3][2]                 # d2 + d3 + d4: geseran sepanjang sumbu sejajar
    a2, a3 = nom[1][0], nom[2][0]                         # panjang lengan atas dan bawah
    nol = zero_angles(nom, D)

    x6, y6, z6, p6 = T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3]   # sumbu dan posisi flange
    p5 = p6 - d6 * z6                                     # pusat pergelangan (o5)
    rho = math.hypot(p5[0], p5[1])                        # jarak o5 ke sumbu J1
    if rho < abs(D) - 2:                                  # toleransi 2 mm untuk galat kalibrasi
        return None, "titik terlalu dekat sumbu J1"
    phi, g = math.atan2(p5[1], p5[0]), math.asin(max(-1.0, min(1.0, D / rho)))

    kandidat = []                                         # hingga 8 solusi (2 x 2 x 2)
    for t1 in (phi + g, phi + math.pi - g):               # pers. (8)-(9): bahu kiri / kanan
        z1 = np.array([math.sin(t1), -math.cos(t1), 0.0]) # sumbu J2
        c5 = max(-1.0, min(1.0, z1 @ z6))
        for t5 in (math.acos(c5), -math.acos(c5)):        # pers. (11): pergelangan atas / bawah
            s5 = math.sin(t5)
            if abs(s5) > 1e-6:                            # pers. (12)
                t6 = math.atan2(-(z1 @ y6) / s5, (z1 @ x6) / s5)
            else:
                t6 = math.radians(q_ref[5])               # singular pergelangan: J6 dipertahankan
            z4 = -math.sin(t6) * x6 - math.cos(t6) * y6   # sumbu J5
            o4 = p5 - d5 * z4
            P2 = np.array([0, 0, d1])                     # bahu
            P4 = o4 - D * z1                              # o4 diproyeksikan ke bidang lengan
            for P3 in point_pair(sphere(P2, a2), sphere(P4, a3), plane(z1, 0.0)):   # Gambar 3 jurnal: siku atas / bawah
                t2 = line_angle([0, 0, 0], P2, P2, P3, z1) - nol[0]
                t3 = line_angle(P2, P3, P3, P4, z1) - nol[1]
                t4 = line_angle(P3, P4, o4, p5, z1) - nol[2]
                kandidat.append([math.degrees(t1), t2, t3, t4, math.degrees(t5), math.degrees(t6)])

    terbaik, jarak = None, float("inf")
    for q in kandidat:
        q, galat = refine(q, T)                           # koreksi galat kalibrasi DH controller
        if galat > 0.01:                                  # solusi gagal konvergen
            continue
        q = pick_wrap(q, q_ref)
        if q is None:                                     # melanggar batas sendi
            continue
        j = sum(abs(a - b) for a, b in zip(q, q_ref))     # jarak ke sudut sekarang
        if j < jarak:
            terbaik, jarak = q, j
    if terbaik is None:
        return None, "di luar jangkauan atau batas sendi" if kandidat else "di luar jangkauan lengan"
    return terbaik, "ok"

def refine(q, T_target):                                  # damped least squares pada DH asli controller (koreksi galat kalibrasi)
    q = np.array(q, float)
    W = np.diag([1, 1, 1, 500, 500, 500])                 # bobot rotasi (rad) supaya setara mm
    for _ in range(40):
        F = frame(q)
        e_pos = T_target[:3, 3] - F[6][:3, 3]             # galat posisi (mm)
        e_rot = 0.5 * sum(np.cross(F[6][:3, i], T_target[:3, i]) for i in range(3))   # galat orientasi (rad)
        if np.linalg.norm(e_pos) < 1e-6 and np.linalg.norm(e_rot) < 1e-9:
            break
        J, e = W @ jacobian(q, F), W @ np.r_[e_pos, e_rot]
        dq = np.degrees(J.T @ np.linalg.solve(J @ J.T + 0.01 * np.eye(6), e))   # dq = J^T (J J^T + lambda^2 I)^-1 e
        q += dq * min(1.0, 5.0 / max(np.abs(dq).max(), 1e-12))   # langkah maks 5 derajat (aman dekat singular)
    q = (q + 180) % 360 - 180                             # rentang -180..180
    return list(q), float(np.linalg.norm(T_target[:3, 3] - frame(q)[6][:3, 3]))

def pick_wrap(q, q_ref):                                  # pilih q +- 360 yang paling dekat q_ref dan di dalam batas aman
    hasil = []
    for v, r, (lo, hi) in zip(q, q_ref, JOINT_LIMIT):
        calon = [v + 360 * k for k in range(-2, 3) if lo + CADANGAN <= v + 360 * k <= hi - CADANGAN]
        if not calon:
            return None
        hasil.append(min(calon, key=lambda c: abs(c - r)))
    return hasil

# Connection
c = None                                                  # socket perintah (10001)
s = None                                                  # socket status (10000)
mb = None                                                 # klien Modbus
kunci = threading.Lock()                                  # satu perintah dalam satu waktu
terhubung = False

data = {"sudut": [0.0] * 6, "kecepatan": [0.0] * 6, "tcp": [0.0] * 6, "suhu": [0.0] * 6, "tegangan": [0.0] * 6,
        "arus": [0.0] * 6, "torsi": [0.0] * 6, "daya": [0.0] * 6, "energi": [0.0] * 6,
        "daya_mek": [0.0] * 6, "energi_mek": [0.0] * 6,
        "power": 0, "enable": 0, "estop": 0, "inpos": 0, "waktu": 0.0,
        "t_gerak": 0.0}                                   # data terbaru robot, dibaca UI; t_gerak = saat terakhir sudut berubah
rekam = []                                                # baris data saat gerak titik
merekam = False

def connect(ip=None):                                     # tidak menyalakan / enable robot, itu tetap dari JAKA App
    global c, s, mb, terhubung, ROBOT_IP
    ROBOT_IP = ip or ROBOT_IP
    c = socket.create_connection((ROBOT_IP, PORT_COMM), timeout=5)
    s = socket.create_connection((ROBOT_IP, PORT_STATUS), timeout=5)
    mb = ModbusTcpClient(ROBOT_IP, port=PORT_MODBUS, timeout=2)
    if not mb.connect():
        raise ConnectionError("Modbus port %d gagal" % PORT_MODBUS)
    get_dh()                                              # DH dari controller
    read_modbus()                                         # isi data awal
    get_tool()                                            # offset tool
    terhubung = True
    threading.Thread(target=status_loop, daemon=True).start()
    threading.Thread(target=modbus_loop, daemon=True).start()

def disconnect():                                         # tutup semua koneksi
    global terhubung
    terhubung = False
    for x in (c, s, mb):
        try:
            x.close()
        except Exception:
            pass

# TCP JSON
def send_command(command):                                # kirim dict, tunggu balasan JSON utuh
    with kunci:
        c.sendall(json.dumps(command).encode("utf-8"))
        text = ""
        while True:                                       # balasan bisa datang terpotong
            potong = c.recv(4096)
            if not potong:
                raise ConnectionError("port perintah tertutup")
            text += potong.decode("utf-8", errors="replace")
            try:
                return json.loads(text)
            except json.JSONDecodeError:
                pass

def is_ok(balasan):                                       # errorCode "0" = perintah diterima
    return str(balasan.get("errorCode")) == "0"

def get_dh():                                             # get_dh_param: [alpha, a, d, joint_homeoff]
    balasan = send_command({"cmdName": "get_dh_param"})
    if is_ok(balasan) and len(balasan.get("dh_param", [])) == 4:
        set_dh(balasan["dh_param"])

def status_loop():                                        # port 10000: ambil torsi dari monitor_data[5][j][9]
    buf, dec = "", json.JSONDecoder()
    while terhubung:
        try:
            potong = s.recv(65536)
        except socket.timeout:
            continue
        except OSError:
            break
        if not potong:
            break
        buf += potong.decode("utf-8", errors="replace")
        while True:                                       # pesan berurutan tanpa pemisah, pecah satu per satu
            text = buf.lstrip()
            try:
                st, akhir = dec.raw_decode(text)
            except json.JSONDecodeError:
                break
            buf = text[akhir:]
            try:
                data["torsi"] = [float(st["monitor_data"][5][j][9]) for j in range(6)]
            except (KeyError, IndexError, TypeError):
                pass

def stop():                                               # hentikan gerak
    return send_command({"cmdName": "stop_program"})

def joint_move(posisi, relatif, kecepatan):               # gerak sendi absolut / relatif, kecepatan dibatasi
    return send_command({"cmdName": "joint_move", "relFlag": 1 if relatif else 0, "jointPosition": list(posisi),
                         "speed": min(kecepatan, KECEPATAN_MAKS), "accel": PERCEPATAN})

# Modbus TCP (FC04, input register)
def f32(r, i): return struct.unpack(">f", struct.pack(">HH", r[i], r[i + 1]))[0]   # 2 register = 1 Float32 (big endian)

def read_modbus():                                        # baca semua data sendi sekali jalan
    a = mb.read_input_registers(304, count=78)            # register 304..381
    b = mb.read_input_registers(382, count=90)            # register 382..471
    if a.isError() or b.isError():
        raise ConnectionError("baca Modbus gagal")  
    ra, rb = a.registers, b.registers
    data["tegangan"] = [f32(ra, 0 + 2 * j) for j in range(6)]        # 304..314
    data["suhu"] = [f32(ra, 12 + 2 * j) for j in range(6)]           # 316..326
    data["arus"] = [f32(ra, 54 + 2 * j) for j in range(6)]           # 358..368
    data["sudut"] = [f32(rb, 0 + 2 * j) for j in range(6)]           # 382..392
    data["kecepatan"] = [f32(rb, 12 + 2 * j) for j in range(6)]      # 394..404
    data["tcp"] = [f32(rb, 24 + 2 * j) for j in range(6)]            # 406..416
    data["tool"] = [f32(rb, 48 + 2 * j) for j in range(6)]           # 430..440
    data["estop"], data["power"], data["enable"] = rb[73], rb[74], rb[75]   # 455, 456, 457
    data["inpos"] = rb[77]                                           # 459

def get_tool():                                           # TCP_OFFSET ke matriks TOOL
    global TOOL
    TOOL = rpy_to_matrix(*data["tool"])

def modbus_loop():                                        # tepat 10 Hz: perbarui data, energi, rekaman grafik, log gerak
    t_lalu = t_jadwal = time.time()
    sudut_lalu = list(data["sudut"])
    while terhubung:
        t_jadwal += 0.1                                   # jadwal bacaan berikutnya, tetap tiap 0,1 s
        t = time.time()                                   # waktu pengambilan data
        try:
            read_modbus()
        except Exception:
            time.sleep(0.5)
            t_jadwal = time.time()
            continue
        dt = t - t_lalu                                   # selang waktu sejak bacaan lalu
        t_lalu = t
        data["waktu"] = t
        if max(abs(a - b) for a, b in zip(data["sudut"], sudut_lalu)) > 0.01:   # sudut berubah = robot bergerak
            data["t_gerak"] = t
        sudut_lalu = list(data["sudut"])
        data["daya"] = [abs(v * i) for v, i in zip(data["tegangan"], data["arus"])]   # P listrik = V * I (W)
        data["energi"] = [e + p * dt for e, p in zip(data["energi"], data["daya"])]   # E listrik = jumlah P * dt (J)
        data["daya_mek"] = [abs(tau * math.radians(w)) for tau, w in zip(data["torsi"], data["kecepatan"])]   # P mekanik = torsi * omega (W), nol saat diam
        data["energi_mek"] = [e + p * dt for e, p in zip(data["energi_mek"], data["daya_mek"])]   # E mekanik = jumlah P * dt (J)
        if merekam:
            rekam.append({k: (list(v) if isinstance(v, list) else v) for k, v in data.items()})   # salinan data untuk grafik
        if log_aktif:
            update_log(t)
        time.sleep(max(0.0, t_jadwal - time.time()))

def reset_energy():                                       # nolkan energi kumulatif
    data["energi"] = [0.0] * 6
    data["energi_mek"] = [0.0] * 6

def fk_error():                                           # cek model: FK kita vs TCP dari controller (mm)
    return float(np.linalg.norm(fk(data["sudut"])[:3, 3] - np.array(data["tcp"][:3])))

# Data Log
KOLOM_LOG = [("sudut", "deg"), ("kecepatan", "deg/s"), ("torsi", "Nm"), ("arus", "A"), ("tegangan", "V"),
             ("suhu", "C"), ("daya", "W"), ("energi", "J"), ("daya_mek", "W"), ("energi_mek", "J")]   # (kunci di data, satuan), J1..J6 tiap kunci
NAMA_TCP = ["TCP X (mm)", "TCP Y (mm)", "TCP Z (mm)", "TCP RX (deg)", "TCP RY (deg)", "TCP RZ (deg)"]
log = []                                                  # baris log gerakan terakhir
log_aktif = False                                         # True selama robot bergerak
log_siap = False                                          # True saat satu gerakan selesai, dibaca UI
log_t0 = log_t_perintah = log_t_catat = 0.0               # waktu baris pertama, perintah gerak terakhir, baris terakhir

def start_log():                                          # dipanggil tiap perintah gerak diterima controller
    global log_aktif, log_siap, log_t_perintah
    log_t_perintah = time.time()
    if not log_aktif:                                     # jog beruntun tetap masuk satu log
        log.clear()
        log_siap = False
        log_aktif = True

def update_log(t):                                        # satu baris tiap LOG_INTERVAL, log ditutup saat robot diam
    global log_aktif, log_siap, log_t0, log_t_catat
    if not log:
        log_t0 = t                                        # waktu log mulai dari 0 s
    if not log or t - log_t_catat >= LOG_INTERVAL - 0.05:   # toleransi setengah periode baca 0,1 s
        baris = [t - log_t0] + [v for kunci, _ in KOLOM_LOG for v in data[kunci]] + data["tcp"]
        log.append([round(v, 2) for v in baris])          # 2 angka di belakang koma
        log_t_catat = t
    if not merekam and t - max(data["t_gerak"], log_t_perintah) > 1.0:   # diam 1 s setelah perintah terakhir
        log_aktif = False
        log_siap = True

def log_header():                                         # judul kolom CSV
    return ["waktu (s)"] + ["J%d %s (%s)" % (j + 1, kunci, satuan) for kunci, satuan in KOLOM_LOG for j in range(6)] + NAMA_TCP

def save_log(path):                                       # tulis log gerakan terakhir ke CSV, kembalikan jumlah baris
    with open(path, "w", newline="", encoding="utf-8") as f:
        tulis = csv.writer(f)
        tulis.writerow(log_header())
        tulis.writerows(log)
    return len(log)

# Payload Estimation
G = 9.81                                                  # percepatan gravitasi (m/s^2)
LAMA_SAMPEL = 6                                           # lama mengambil torsi saat diam (s), torsi port 10000 sekitar 2 s sekali
BATAS_LENGAN = 0.05                                       # sendi dipakai bila lengan momen payload > 5 cm
acuan = None                                              # {"q": sudut, "tau": torsi rata-rata} saat tanpa beban

def mean_torque(lama=LAMA_SAMPEL):                        # rata-rata torsi keenam sendi selama robot diam (N m)
    t0, kumpulan = time.time(), []
    while time.time() - t0 < lama:
        if time.time() - data["t_gerak"] < 0.5:           # sudut masih berubah
            raise RuntimeError("robot bergerak, tunggu sampai diam")
        kumpulan.append(list(data["torsi"]))
        time.sleep(0.1)
    return np.mean(kumpulan, axis=0)

def payload_arm(q):                                       # b_i = torsi sendi i per 1 N gaya ke atas di TCP (m), = baris z dari J^T
    F = frame(q)
    p = (F[6] @ TOOL)[:3, 3]                              # titik TCP, tempat payload
    return np.array([np.cross(F[i][:3, 2], p - F[i][:3, 3])[2] for i in range(6)]) / 1000   # (z_i x (p - o_i))_z, mm ke m

def save_reference():                                     # simpan torsi tanpa beban di pose sekarang
    global acuan
    acuan = {"q": list(data["sudut"]), "tau": mean_torque()}
    return "acuan tanpa beban tersimpan, torsi J2 %.2f  J3 %.2f  J4 %.2f Nm" % tuple(acuan["tau"][1:4])

def estimate_payload():                                   # massa payload dari selisih torsi: m = b.dtau / (g b.b)
    if acuan is None:
        raise RuntimeError("simpan acuan tanpa beban dulu")
    q = list(data["sudut"])
    if max(abs(a - b) for a, b in zip(q, acuan["q"])) > 0.5:   # G(q) hanya sama bila pose sama
        raise RuntimeError("pose berbeda dari pose acuan, kembalikan robot ke pose acuan")
    b = payload_arm(q)
    dtau = mean_torque() - acuan["tau"]                   # torsi akibat payload saja, berat link sudah terkurangi
    pakai = np.abs(b) > BATAS_LENGAN
    if not pakai.any():
        raise RuntimeError("pose ini tidak peka terhadap payload, pakai pose dengan lengan lebih mendatar")
    m = float(b[pakai] @ dtau[pakai] / (G * (b[pakai] @ b[pakai])))   # kuadrat terkecil dari beberapa sendi
    per_sendi = {int(j) + 1: float(dtau[j] / (G * b[j])) for j in np.nonzero(pakai)[0]}   # massa menurut tiap sendi
    return m, per_sendi

# Motion
stop_diminta = False                                      # diisi True oleh tombol STOP

def move_joint(nomor, derajat, kecepatan):                # gerak satu sendi relatif, cek batas dulu
    baru = data["sudut"][nomor - 1] + derajat
    lo, hi = JOINT_LIMIT[nomor - 1][0] + CADANGAN, JOINT_LIMIT[nomor - 1][1] - CADANGAN
    if not lo <= baru <= hi:
        return "J%d ditolak: %.2f di luar %d..%d" % (nomor, baru, lo, hi)
    geser = [0.0] * 6
    geser[nomor - 1] = derajat                            # hanya sendi terpilih yang bergeser
    balasan = joint_move(geser, True, kecepatan)
    if not is_ok(balasan):
        return "controller menolak: %s" % balasan.get("errorMsg")
    start_log()
    return "J%d: %.2f -> %.2f" % (nomor, baru - derajat, baru)

def plan_points(daftar):                                  # cek semua titik sebelum gerak, orientasi TCP tetap: (daftar q, pesan)
    q = list(data["sudut"])
    T = fk(q)                                             # orientasi sekarang dipakai untuk semua titik
    hasil = []
    for k, (x, y, z) in enumerate(daftar):
        if z < Z_MIN:
            return None, "titik %d: z = %.0f di bawah Z_MIN %d" % (k + 1, z, Z_MIN)
        T = T.copy()
        T[:3, 3] = [x, y, z]
        q, pesan = ik(T, q)                               # titik sebelumnya jadi acuan titik berikutnya
        if q is None:
            return None, "titik %d (%.0f, %.0f, %.0f): %s" % (k + 1, x, y, z, pesan)
        hasil.append(q)
    return hasil, "ok"

def wait_until(q_tuju):                                   # tunggu robot sampai: (True, "") atau (False, alasan)
    t0 = time.time()
    while True:
        time.sleep(0.05)
        if stop_diminta:
            stop()
            return False, "dihentikan tombol STOP"
        selisih = max(abs(a - b) for a, b in zip(data["sudut"], q_tuju))   # sendi terjauh dari target (derajat)
        diam = time.time() - max(data["t_gerak"], t0)     # lama robot tidak bergerak sejak perintah dikirim
        if selisih < TOL_SAMPAI and diam > 0.3:           # sudah di target dan berhenti
            return True, ""
        if diam > BATAS_DIAM:                             # belum sampai tapi tidak bergerak lagi
            stop()
            return False, "robot berhenti %.2f derajat dari target, cek pesan error dan speed override di JAKA App" % selisih

def run_points(daftar, kecepatan, report=print):          # gerak berurutan ke tiap titik (di thread), data direkam untuk grafik
    global merekam, stop_diminta
    stop_diminta = False
    daftar_q, pesan = plan_points(daftar)
    if daftar_q is None:
        report("ditolak: " + pesan)
        return False
    rekam.clear()
    reset_energy()
    merekam = True
    start_log()
    try:
        for k, q in enumerate(daftar_q):
            balasan = joint_move(q, False, kecepatan)
            if not is_ok(balasan):
                report("titik %d ditolak controller: %s" % (k + 1, balasan.get("errorMsg")))
                return False
            report("menuju titik %d / %d" % (k + 1, len(daftar_q)))
            sampai, alasan = wait_until(q)
            if not sampai:
                report("titik %d / %d gagal: %s" % (k + 1, len(daftar_q), alasan))
                return False
            if rekam:
                rekam[-1]["titik"] = k + 1                # penanda titik tercapai
            t_tahan = time.time() + JEDA_TITIK            # diam di titik, data tetap direkam dan dicatat ke log
            while time.time() < t_tahan:
                if stop_diminta:
                    stop()
                    report("titik %d / %d: dihentikan tombol STOP" % (k + 1, len(daftar_q)))
                    return False
                time.sleep(0.05)
        report("selesai %d titik" % len(daftar_q))
        return True
    finally:
        merekam = False

def load_home():                                          # baca Home dari home.json bila ada (dipanggil saat berkas diimpor)
    global HOME, HOME_TCP
    try:
        with open(HOME_FILE, encoding="utf-8") as f:
            isi = json.load(f)
        if len(isi.get("home", [])) == 6:
            HOME = [float(v) for v in isi["home"]]
        if isi.get("tcp") is None or len(isi["tcp"]) == 6:
            HOME_TCP = None if isi.get("tcp") is None else [float(v) for v in isi["tcp"]]
    except (OSError, ValueError, KeyError, TypeError):
        pass

def save_home(q, tcp=None):                               # simpan Home (sudut dan/atau koordinat TCP) ke home.json, permanen
    global HOME, HOME_TCP
    HOME = [round(float(v), 2) for v in q]
    HOME_TCP = None if tcp is None else [round(float(v), 2) for v in tcp]
    with open(HOME_FILE, "w", encoding="utf-8") as f:
        json.dump({"home": HOME, "tcp": HOME_TCP}, f)

def home_angles():                                        # sudut tujuan Home: dari HOME_TCP lewat IK (cabang terdekat HOME), atau HOME
    if HOME_TCP is None:
        return list(HOME), "ok"
    return ik(rpy_to_matrix(*HOME_TCP), HOME)

load_home()

def go_home(kecepatan, report=print):                    # gerak sendi absolut ke Home lalu tunggu sampai, tidak dicatat ke log
    global stop_diminta, HOME
    stop_diminta = False
    q, pesan = home_angles()
    if q is None:
        report("Home tidak terjangkau: %s" % pesan)
        return False
    for nomor, (v, (lo, hi)) in enumerate(zip(q, JOINT_LIMIT), 1):
        if not lo + CADANGAN <= v <= hi - CADANGAN:
            report("Home ditolak: J%d = %.2f di luar batas aman" % (nomor, v))
            return False
    HOME = [round(v, 2) for v in q]                       # cabang IK yang dipakai jadi acuan berikutnya (konfigurasi tetap sama)
    balasan = joint_move(q, False, kecepatan)
    if not is_ok(balasan):
        report("Home ditolak controller: %s" % balasan.get("errorMsg"))
        return False
    report("menuju Home")
    sampai, alasan = wait_until(q)
    report("sudah di Home" if sampai else "Home gagal: " + alasan)
    return sampai

# Quick Test (tanpa UI)
if __name__ == "__main__":
    connect()
    time.sleep(0.5)
    print("sudut :", [round(v, 2) for v in data["sudut"]])
    print("TCP   :", [round(v, 2) for v in data["tcp"]])
    print("galat FK vs controller: %.3f mm" % fk_error())
    disconnect()
