"""Inverse kinematics JAKA ZU5 versi 1: metode jurnal Wang dkk. (2018) dengan Modified DH dan CGA.

J. Wang, Z. Shao, H. Kang, H. Zhao, G. Song, Y. Guan, "Inverse Kinematics of 6-DoF Robot Manipulator via Analytic
Solution with Conformal Geometric Algebra", Proc. IEEE ROBIO 2018, hlm. 2508-2513. Nomor persamaan di komentar
mengikuti jurnal. theta1, theta5, theta6 analitik, theta2 sampai theta4 dari perpotongan bola dan bidang (CGA).

Mandiri: hanya numpy dan ZMQ Remote API, dengan scene JAKA_ZU5.ttt di folder yang sama.
Jalankan saat CoppeliaSim terbuka: robot bergerak ke tiap TARGET memakai sudut hasil IK jurnal.

semua(T, koreksi): semua solusi (sampai 8). T = pose 4x4 Standard DH, meter (sama dengan versi 2).
ik(T, q_ref, koreksi): solusi di dalam batas sendi yang paling dekat dengan q_ref, atau None.
KOREKSI = True memasang dua penyesuaian ZU5 yang tidak ada di jurnal (robot jurnal tidak punya d6 dan offset d4):
p* = p - d6 a, dan P4, P5 digeser -d4 agar sebidang dengan sendi 2. False = rumus jurnal apa adanya.
"""

import math
import os
import time

import numpy as np
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

TARGET = [(0, 0, 900), (482, 114, 443)]
WAKTU = 2.0
KOREKSI = True

MDH = [(0, 0, 120.1), (90, 0, 0), (0, 430.0, 0), (0, 368.5, -114.0), (90, 0, 113.5), (90, 0, -107.0)]
d1, a2, a3, d4, d5, d6 = 120.1, 430.0, 368.5, -114.0, 113.5, -107.0
BATAS = [(-360, 360), (-85, 265), (-175, 175), (-85, 265), (-360, 360), (-360, 360)]
SIAP = [0, 90, -90, 90, 90, 0]
RX180 = np.diag([1.0, -1.0, -1.0, 1.0])


def mdh(alpha, a, d, theta):
    ca, sa, ct, st = math.cos(math.radians(alpha)), math.sin(math.radians(alpha)), math.cos(theta), math.sin(theta)
    return np.array([[ct, -st, 0, a], [st * ca, ct * ca, -sa, -sa * d], [st * sa, ct * sa, ca, ca * d], [0, 0, 0, 1.0]])


def fk_mdh(q, sampai=6):
    T = np.eye(4)
    for (alpha, a, d), th in list(zip(MDH, q))[:sampai]:
        T = T @ mdh(alpha, a, d, math.radians(th))
    return T


def fk(q):
    """Pose flange konvensi Standard DH (meter): frame 6 MDH diputar Rx(180)."""
    T = fk_mdh(q) @ RX180
    T[:3, 3] /= 1000
    return T


def dari_standard(T_std):
    T = np.array(T_std, dtype=float) @ RX180
    T[:3, 3] *= 1000.0
    return T


# CGA G(4,1): basis e1, e2, e3, e4 = e+ (kuadrat +1), e5 = e- (kuadrat -1). Multivektor = 32 koefisien, indeks = bitmask blade.
GRADE = np.array([bin(i).count("1") for i in range(32)])


def _tanda(a, b):
    s, x = 1.0, a >> 1
    while x:
        if bin(x & b).count("1") % 2:
            s = -s
        x >>= 1
    return -s if (a & b) & 16 else s


TANDA = np.array([[_tanda(a, b) for b in range(32)] for a in range(32)])


def kali(a, b, aturan=None):
    """Perkalian geometri. aturan(grade a, grade b) memilih grade hasil: perkalian luar atau dalam."""
    hasil = np.zeros(32)
    for i in np.nonzero(a)[0]:
        for j in np.nonzero(b)[0]:
            if aturan is None or GRADE[i ^ j] == aturan(GRADE[i], GRADE[j]):
                hasil[i ^ j] += TANDA[i, j] * a[i] * b[j]
    return hasil


def luar(*m):
    hasil = m[0]
    for b in m[1:]:
        hasil = kali(hasil, b, lambda r, s: r + s)
    return hasil


def dalam(a, b):
    return kali(a, b, lambda r, s: s - r)


e1, e2, e3, e4, e5 = np.eye(32)[[1, 2, 4, 8, 16]]
e0, einf = (e5 - e4) / 2, e4 + e5


def titik(p):
    return p[0] * e1 + p[1] * e2 + p[2] * e3 + 0.5 * float(np.dot(p, p)) * einf + e0  # Tabel II


def bola(p, r):
    return titik(p) - 0.5 * r * r * einf  # Tabel II


def balik(x):
    return x * (-1.0) ** (GRADE * (GRADE - 1) // 2)


def norma(x):
    return math.sqrt(abs(kali(x, balik(x))[0]))


def pasangan_titik(B):
    akar = math.sqrt(abs(kali(B, B)[0]))
    v = -dalam(einf, B)
    v_inv = v / kali(v, v)[0]
    hasil = []
    for t in (1, -1):
        P = kali(B + t * akar * np.eye(32)[0], v_inv) * (GRADE == 1)  # (23)
        hasil.append(P[[1, 2, 4]] / -dalam(einf, P)[0])
    return hasil


def cos_garis(A, B):
    return -kali(A, balik(B))[0] / (norma(A) * norma(B))  # (14)


def semua(T_std, koreksi=True):
    T = dari_standard(T_std)
    n, o, a, p = T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3]
    ps = p - d6 * a if koreksi else p.copy()
    rho = math.hypot(ps[0], ps[1])
    if rho < abs(d4):
        return []
    phi = math.atan2(ps[1], ps[0])
    g = math.asin(d4 / rho)
    hasil = []
    for t1 in (g + phi, math.pi - g + phi):  # (8), (9)
        s1, c1 = math.sin(t1), math.cos(t1)
        c5 = -a[0] * s1 + a[1] * c1  # (10), (11)
        if abs(c5) > 1 + 1e-9:
            continue
        for tanda5 in (1, -1):
            t5 = tanda5 * math.acos(max(-1.0, min(1.0, c5)))
            s5 = math.sin(t5)
            if abs(s5) < 1e-9:
                continue
            r21, r22 = -n[0] * s1 + n[1] * c1, -o[0] * s1 + o[1] * c1
            t6 = math.atan2(r22 / s5, -r21 / s5)  # (12)
            P0, P1 = np.zeros(3), np.array([0.0, 0.0, d1])  # (17)
            F2 = fk_mdh([math.degrees(t1), 0, 0, 0, 0, 0], 2)
            P2, z2 = F2[:3, 3], F2[:3, 2]  # (18)
            T4 = T @ np.linalg.inv(mdh(*MDH[5], t6)) @ np.linalg.inv(mdh(*MDH[4], t5))  # (19)
            P4 = T4[:3, 3]
            P5 = ps.copy()  # (16)
            if koreksi:
                P4, P5 = P4 - d4 * T4[:3, 2], P5 - d4 * T4[:3, 2]
            pic = luar(titik(P2), titik(P4), titik(P5), einf)  # (21)
            Q3 = dalam(luar(bola(P2, a2), bola(P4, a3)), pic)  # (22)
            if kali(Q3, Q3)[0] < -1e-9:
                continue
            for P3 in pasangan_titik(Q3):  # (23)
                L01 = luar(titik(P0), titik(P1), einf)  # (24) sampai (27)
                L23 = luar(titik(P2), titik(P3), einf)
                L34 = luar(titik(P3), titik(P4), einf)
                L45 = luar(titik(P4), titik(P5), einf)
                c2, c3, c4 = cos_garis(L01, L23), cos_garis(L23, L34), cos_garis(L34, L45)  # (28) sampai (30)
                u23, u34, u45 = P3 - P2, P4 - P3, P5 - P4
                tanda = lambda u, v: 1.0 if np.dot(np.cross(u, v), z2) >= 0 else -1.0
                x1 = np.array([c1, s1, 0.0])
                t2 = math.atan2(c2, float(np.dot(u23, x1)) / float(np.linalg.norm(u23)))
                t3 = tanda(u23, u34) * math.acos(max(-1.0, min(1.0, c3)))
                t4 = tanda(u34, u45) * math.acos(max(-1.0, min(1.0, c4))) + math.pi / 2
                hasil.append([(math.degrees(t) + 180) % 360 - 180 for t in (t1, t2, t3, t4, t5, t6)])
    return hasil


def dalam_batas(v, ref, lo, hi):
    calon = [v + 360 * k for k in range(-2, 3) if lo - 1e-6 <= v + 360 * k <= hi + 1e-6]
    return min(calon, key=lambda c: abs(c - ref)) if calon else None


def ik(T_std, q_ref=SIAP, koreksi=True):
    terbaik, jarak = None, float("inf")
    for q in semua(T_std, koreksi):
        q = [dalam_batas(v, r, *b) for v, r, b in zip(q, q_ref, BATAS)]
        if None in q:
            continue
        j = sum(abs(a - b) for a, b in zip(q, q_ref))
        if j < jarak:
            terbaik, jarak = q, j
    return terbaik


if __name__ == "__main__":
    client = RemoteAPIClient()
    sim = client.require("sim")
    if sim.getObject("/JAKA_ZU5", {"noError": True}) == -1:
        sim.loadScene(os.path.join(os.path.dirname(os.path.abspath(__file__)), "JAKA_ZU5.ttt"))
    base = sim.getObject("/JAKA_ZU5/flange")
    flange = sim.getObject("/JAKA_ZU5/flange")
    sendi = [sim.getObject("/JAKA_ZU5/joint" + str(i)) for i in range(1, 7)]

    sim.setStepping(True)
    sim.startSimulation()
    dt = sim.getSimulationTimeStep()
    q = SIAP
    for h, v in zip(sendi, q):
        sim.setJointPosition(h, math.radians(v))

    for p in TARGET:
        T = fk(q)
        T[:3, 3] = np.array(p) / 1000
        q_baru = ik(T, q, KOREKSI)
        if q_baru is None:
            print(p, "tidak terjangkau")
            continue
        n = round(WAKTU / dt)
        for k in range(1, n + 1):
            u = k / n
            s = 10 * u**3 - 15 * u**4 + 6 * u**5
            for h, a, b in zip(sendi, q, q_baru):
                sim.setJointPosition(h, math.radians(a + (b - a) * s))
            sim.step()
            time.sleep(dt)
        q = q_baru
        posisi = np.array(sim.getObjectPosition(flange, base)) * 1000
        print("target", p, "-> sudut", np.round(q, 2), "galat %.4f mm" % np.linalg.norm(posisi - p))

    time.sleep(1)
    sim.stopSimulation()
