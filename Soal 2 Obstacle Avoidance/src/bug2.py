"""Tahap 5: APF + lolos jalan buntu gaya Bug2. Tanpa panggilan simulator.

    KE_TARGET : APF. Jika jarak ke target tidak membaik selama T_MACET -> SUSUR.
    SUSUR     : susuri dinding (dinding di kanan). Kembali ke KE_TARGET saat
                memotong garis start-target (m-line) lebih dekat ke target.
"""
import math

import apf

T_MACET = 6.0                # s tanpa kemajuan
MAJU_MIN = 0.05              # m, kemajuan yang dihitung
D_SISI = 0.25                # m, jarak ke dinding yang dijaga
D_DEPAN = 0.30               # m, di bawah ini belok kiri


def susur_dinding(titik, radius):
    depan = min((px - radius for _, px, py in titik
                 if px > 0 and abs(py) < radius + 0.05), default=None)
    sisi = min((math.hypot(px, py) - radius for _, px, py in titik
                if -135 <= math.degrees(math.atan2(py, px)) <= -25), default=None)
    if depan is not None and depan < D_DEPAN:
        return 0.02, 0.9                         # terhalang: belok kiri
    if sisi is None or sisi > 0.6:
        return 0.15, -0.4                        # ujung dinding: melingkar ke kanan
    return 0.18, max(-0.8, min(0.8, -2.5 * (sisi - D_SISI)))


class Bug2:
    def __init__(self, x, y, xt, yt, t):
        self.awal, self.target = (x, y), (xt, yt)
        self.mode, self.terbaik, self.t_maju = "KE_TARGET", math.inf, t
        self.sisi_awal = 0.0
        self.rho_macet = math.inf
        self.jumlah_susur = 0

    def _sisi_garis(self, x, y):
        """Jarak bertanda dari titik ke m-line."""
        (x0, y0), (x1, y1) = self.awal, self.target
        return ((x1 - x0) * (y - y0) - (y1 - y0) * (x - x0)) / math.hypot(x1 - x0, y1 - y0)

    def kontrol(self, x, y, th, t, titik, radius):
        xt, yt = self.target
        rho, v, w = apf.kontrol(x, y, th, xt, yt, titik, radius)
        sisi = self._sisi_garis(x, y)
        if self.mode == "KE_TARGET":
            if rho < self.terbaik - MAJU_MIN:
                self.terbaik, self.t_maju = rho, t
            elif t - self.t_maju > T_MACET and rho > 0.3:
                self.mode, self.rho_macet = "SUSUR", rho
                self.jumlah_susur += 1
        elif sisi * self.sisi_awal < 0 and rho < self.rho_macet - 0.3:
            self.mode, self.terbaik, self.t_maju = "KE_TARGET", rho, t
        if self.mode == "SUSUR":
            v, w = susur_dinding(titik, radius)
        self.sisi_awal = sisi
        return rho, v, w
