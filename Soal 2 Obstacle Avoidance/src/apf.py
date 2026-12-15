"""Tahap 4: Artificial Potential Field murni. Tanpa panggilan simulator.

    F_tarik = vektor satuan ke target
    F_tolak = jumlah K_REP (1/d - 1/D0) / d^2, menjauhi tiap titik sonar dengan d < D0
              (d = jarak titik ke tengah robot dikurangi radius badan)
    Robot diarahkan ke F_tarik + F_tolak.
"""
import math

K_REP = 0.02
D0 = 0.5                     # m, jarak pengaruh rintangan
K_RHO, K_ALPHA = 0.8, 2.0
V_MAX, W_MAX = 0.3, 1.5


def kontrol(x, y, th, xt, yt, titik, radius):
    """titik = [(i, px, py)] di frame robot. Kembalikan (rho, v, w)."""
    rho = math.hypot(xt - x, yt - y)
    arah_target = math.atan2(yt - y, xt - x) - th
    fx, fy = math.cos(arah_target), math.sin(arah_target)
    for _, px, py in titik:
        jarak = math.hypot(px, py)
        d = max(0.05, jarak - radius)
        # rintangan yang lebih jauh daripada target diabaikan
        if d >= D0 or jarak > rho + radius:
            continue
        gaya = K_REP * (1 / d - 1 / D0) / d ** 2
        fx -= gaya * px / jarak
        fy -= gaya * py / jarak
    alpha = math.atan2(fy, fx)
    v = min(V_MAX, K_RHO * rho) * max(0.0, math.cos(alpha))
    w = max(-W_MAX, min(W_MAX, K_ALPHA * alpha))
    return rho, v, w
