import math
import os
import time

import matplotlib
import numpy as np
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

matplotlib.use("Agg")
import matplotlib.pyplot as plt

TARGET = [(300, 200, 400),(500, 200, 400),(500, 400, 200)]
WAKTU = 3
G = 9.81
HASIL = os.path.join(os.path.dirname(os.path.abspath(__file__)), "hasil")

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


def forward(q):
    """Blok forward: daftar frame T0i (i = 0 sampai 6), meter."""
    F = [np.eye(4)]
    for i in range(6):
        F.append(F[-1] @ A(i, math.radians(q[i])))
    return F


def jacobian(q):
    F = forward(q)
    J = np.zeros((6, 6))
    for i in range(6):
        z, o = F[i][:3, 2], F[i][:3, 3]
        J[:3, i], J[3:, i] = np.cross(z, F[6][:3, 3] - o), z
    return J


def invers(T, q_ref):
    """Blok invers (metode kelompok): solusi di dalam batas sendi yang paling dekat dengan q_ref, atau None."""
    p6, z6 = T[:3, 3], T[:3, 2]
    p5 = p6 + d6 * z6
    rho = math.hypot(p5[0], p5[1])
    if rho < abs(D):
        return None
    phi, g = math.atan2(p5[1], p5[0]), math.asin(D / rho)
    terbaik, jarak = None, float("inf")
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
                q = []
                for t, r, (lo, hi) in zip((t1, t2, t3, t4, t5, t6), q_ref, BATAS):
                    calon = [math.degrees(t) + 360 * k for k in range(-2, 3) if lo - 1e-6 <= math.degrees(t) + 360 * k <= hi + 1e-6]
                    q.append(min(calon, key=lambda c: abs(c - r)) if calon else None)
                if None in q:
                    continue
                j = sum(abs(a - b) for a, b in zip(q, q_ref))
                if j < jarak:
                    terbaik, jarak = q, j
    return terbaik


client = RemoteAPIClient()
sim = client.require("sim")
if sim.getObject("/JAKA_ZU5", {"noError": True}) == -1:
    sim.loadScene(os.path.join(os.path.dirname(os.path.abspath(__file__)), "JAKA_ZU5.ttt"))
base = sim.getObject("/JAKA_ZU5/flange")
flange = sim.getObject("/JAKA_ZU5/flange")
sendi = [sim.getObject("/JAKA_ZU5/joint" + str(i)) for i in range(1, 7)]

def rigid_body(q):
    """Blok rigid body: CoppeliaSim memasang sudut ke sendi, satu langkah simulasi."""
    for h, v in zip(sendi, q):
        sim.setJointPosition(h, math.radians(v))
    sim.step()

def lintasan(q0, q1, u):
    """Blok lintasan: profil kuintik, kecepatan dan percepatan nol di awal dan akhir (u = 0 sampai 1)."""
    s = 10 * u**3 - 15 * u**4 + 6 * u**5
    return [a + (b - a) * s for a, b in zip(q0, q1)]

sim.setStepping(True)
sim.startSimulation()
dt = sim.getSimulationTimeStep()
q = SIAP
rigid_body(q)

log = []
for k, p in enumerate(TARGET):
    T = forward(q)[6]
    T[:3, 3] = np.array(p) / 1000
    q_baru = invers(T, q)
    if q_baru is None:
        print("target", p, "tidak terjangkau")
        continue
    n = round(WAKTU / dt)
    for i in range(n + 1):
        rigid_body(lintasan(q, q_baru, i / n))
        sudut = [math.degrees(sim.getJointPosition(h)) for h in sendi]
        posisi = [v * 1000 for v in sim.getObjectPosition(flange, base)]
        log.append((k, sim.getSimulationTime(), sudut, posisi))
        time.sleep(dt)
    q = q_baru
sim.stopSimulation()

idx = np.array([r[0] for r in log])
t = np.array([r[1] for r in log])
Q = np.array([r[2] for r in log])
P = np.array([r[3] for r in log])
target = np.array([TARGET[i] for i in idx], dtype=float)
frames = np.array([forward(q) for q in Q])
P_fk = frames[:, 6, :3, 3] * 1000
galat = np.linalg.norm(P - target, axis=1)
qd = np.gradient(Q, t, axis=0)
kecepatan = np.linalg.norm(np.gradient(P, t, axis=0), axis=1)
det_J = np.array([abs(np.linalg.det(jacobian(q))) for q in Q])
