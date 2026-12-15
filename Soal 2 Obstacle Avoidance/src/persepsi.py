"""Tahap 3: bacaan sonar -> titik rintangan (transformasi MP1). Tanpa panggilan simulator.

    frame robot : p_r = s_i + d_i [cos th_i, sin th_i]
    frame dunia : p_w = [x, y] + R(theta) p_r
"""
import math


def titik_robot(jarak, poses):
    """[(indeks, x, y)] di frame robot (asal = tengah poros roda, x ke depan)."""
    return [(i, sx + d * math.cos(a), sy + d * math.sin(a))
            for i, (d, (sx, sy, a)) in enumerate(zip(jarak, poses)) if d is not None]


def ke_dunia(px, py, x, y, th):
    c, s = math.cos(th), math.sin(th)
    return x + c * px - s * py, y + s * px + c * py
