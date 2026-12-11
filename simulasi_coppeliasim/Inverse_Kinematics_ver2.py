"""Inverse kinematics JAKA ZU5 versi 2: penurunan Standard DH kelompok (dokumen Pemodelan FK dan IK, Bab 7).

Mandiri: hanya numpy dan ZMQ Remote API, dengan scene JAKA_ZU5.ttt di folder yang sama.
Jalankan saat CoppeliaSim terbuka: robot bergerak ke tiap TARGET memakai sudut hasil IK di bawah,
lalu posisi flange dibaca dari CoppeliaSim sebagai bukti.

semua(T, q_ref): semua solusi (sampai 8), tiap solusi 6 sudut dalam derajat. T = pose 4x4 Standard DH, meter.
ik(T, q_ref):    solusi di dalam batas sendi yang paling dekat dengan q_ref, atau None.
"""

import math
import os
import time

import numpy as np
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

TARGET = [(450, 150, 300), (350, -250, 450), (550, 0, 200)]
WAKTU = 2.0

DH = [(0.0, 90, 0.1201), (0.43, 0, -0.1441), (0.3685, 0, 0.1436), (0.0, 90, -0.1135), (0.0, 90, 0.1135), (0.0, 180, -0.107)]
BATAS = [(-360, 360), (-85, 265), (-175, 175), (-85, 265), (-360, 360), (-360, 360)]
SIAP = [0, 90, -90, 90, 90, 0]

a2, a3 = DH[1][0], DH[2][0]
D = DH[1][2] + DH[2][2] + DH[3][2]
d6 = DH[5][2]


def A(i, theta):
    a, alpha, d = DH[i]
    ct, st = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(math.radians(alpha)), math.sin(math.radians(alpha))
    return np.array([[ct, -st * ca, st * sa, a * ct], [st, ct * ca, -ct * sa, a * st], [0, sa, ca, d], [0, 0, 0, 1.0]])


def fk(q):
    T = np.eye(4)
    for i in range(6):
        T = T @ A(i, math.radians(q[i]))
    return T


def semua(T, q_ref=SIAP):
    T = np.asarray(T, dtype=float)
    p6, z6 = T[:3, 3], T[:3, 2]
    p5 = p6 + d6 * z6
    rho = math.hypot(p5[0], p5[1])
    if rho < abs(D):
        return []
    phi, g = math.atan2(p5[1], p5[0]), math.asin(D / rho)
    hasil = []
    for t1 in (phi + g, phi + math.pi - g):
        s1, c1 = math.sin(t1), math.cos(t1)
        c5 = (D - (p6[0] * s1 - p6[1] * c1)) / d6
        if abs(c5) > 1 + 1e-7:
            continue
        for tanda5 in (1, -1):
            t5 = tanda5 * math.acos(max(-1.0, min(1.0, c5)))
            s5 = math.sin(t5)
            v = T[0, :3] * s1 - T[1, :3] * c1
            t6 = math.atan2(v[1] / s5, v[0] / s5) if abs(s5) > 1e-9 else math.radians(q_ref[5])
            T14 = np.linalg.inv(A(0, t1)) @ T @ np.linalg.inv(A(5, t6)) @ np.linalg.inv(A(4, t5))
            x, y = T14[0, 3], T14[1, 3]
            t234 = math.atan2(T14[1, 0], T14[0, 0])
            c3 = (x * x + y * y - a2 * a2 - a3 * a3) / (2 * a2 * a3)
            if abs(c3) > 1 + 1e-7:
                continue
            for tanda3 in (1, -1):
                t3 = tanda3 * math.acos(max(-1.0, min(1.0, c3)))
                t2 = math.atan2(y, x) - math.atan2(a3 * math.sin(t3), a2 + a3 * math.cos(t3))
                t4 = t234 - t2 - t3
                hasil.append([(math.degrees(t) + 180) % 360 - 180 for t in (t1, t2, t3, t4, t5, t6)])
    return hasil


def dalam_batas(v, ref, lo, hi):
    calon = [v + 360 * k for k in range(-2, 3) if lo - 1e-6 <= v + 360 * k <= hi + 1e-6]
    return min(calon, key=lambda c: abs(c - ref)) if calon else None


def ik(T, q_ref=SIAP):
    terbaik, jarak = None, float("inf")
    for q in semua(T, q_ref):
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
    base = sim.getObject("/JAKA_ZU5")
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
        q_baru = ik(T, q)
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
