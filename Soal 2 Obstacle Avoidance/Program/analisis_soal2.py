# Soal 2 Obstacle Avoidance: analisis log CSV -> KPI dan grafik laporan  # dijalankan setelah semua percobaan selesai
# Penulis: Ainur Rizza                                                  # py -3.12 analisis_soal2.py

# Connection (berkas data)
import os                                                               # path folder
import json                                                             # peta skenario dan ringkasan
import math                                                             # trigonometri
import numpy as np                                                      # perhitungan
import pandas as pd                                                     # membaca CSV
import matplotlib                                                       # grafik
matplotlib.use('Agg')                                                   # langsung ke berkas
import matplotlib.pyplot as plt                                         # fungsi plot
from matplotlib.patches import Rectangle, Circle, Polygon               # bentuk rintangan
from matplotlib.transforms import Affine2D                              # putaran persegi

# Variables
FOLDER = os.path.dirname(os.path.abspath(__file__))                     # folder program
LOG = os.path.join(FOLDER, '..', 'Log')                                 # folder log
OUT = os.path.join(FOLDER, '..', 'Laporan', 'gambar')                   # folder gambar laporan
HITAM, EMAS, ABU, MERAH, HIJAU = '#1d1f23', '#b07a12', '#8a8f98', '#b03a2e', '#2e7d32'  # palet tanpa biru
TCOL = ['#d9261a', '#26a633', '#f2cc1a']                                # warna penanda target (sama dengan scene)
plt.rcParams.update({'font.family': 'Arial', 'font.size': 9, 'axes.grid': True, 'grid.color': '#e3e3e3', 'figure.dpi': 150})
GEO = json.load(open(os.path.join(LOG, 'geometri.json')))               # geometri robot

# Analysis Functions
def save(fig, name):                                                    # simpan grafik
    os.makedirs(OUT, exist_ok=True)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, name), dpi=150)
    plt.close(fig)

def draw_map(ax, peta, sc=None):                                        # gambar rintangan, target, awal
    for m in peta:                                                      # setiap bentuk
        warna = '#c8c8c8' if m['nama'].startswith('Dinding') and m['nama'][7:].isdigit() else ('#b98a5a' if 'U' in m['nama'] else '#9da1a8')
        if m['jenis'] == 'lingkaran':
            ax.add_patch(Circle((m['cx'], m['cy']), m['r'], color=warna, zorder=2))
        else:
            r = Rectangle((m['cx'] - m['sx'] / 2, m['cy'] - m['sy'] / 2), m['sx'], m['sy'], color=warna, zorder=2)
            r.set_transform(Affine2D().rotate_around(m['cx'], m['cy'], m['yaw']) + ax.transData)
            ax.add_patch(r)
    if sc:                                                              # target dan pose awal
        for i, (x, y) in enumerate(sc['targets']):
            ax.add_patch(Circle((x, y), 0.11, color=TCOL[i], zorder=3, ec=HITAM, lw=0.6))
            ax.text(x + 0.13, y + 0.1, f'T{i + 1}', fontsize=7, zorder=4)
        x, y, th = sc['start']
        ax.add_patch(Polygon([[x + 0.18 * math.cos(th), y + 0.18 * math.sin(th)], [x + 0.12 * math.cos(th + 2.4), y + 0.12 * math.sin(th + 2.4)],
                              [x + 0.12 * math.cos(th - 2.4), y + 0.12 * math.sin(th - 2.4)]], color=HITAM, zorder=4))
    ax.set_xlim(-2.65, 2.65); ax.set_ylim(-2.65, 2.65); ax.set_aspect('equal')

def sonar_layout():                                                     # butir 1: tata letak 16 sonar
    p = pd.read_csv(os.path.join(LOG, 'pose_sonar.csv'))
    fig, ax = plt.subplots(figsize=(5.2, 4.6))
    ax.add_patch(Rectangle((-0.30, -0.21), 0.52, 0.42, color='#e9e3d6', zorder=1))  # badan (perkiraan, relatif sumbu roda)
    for s in (-1, 1):                                                   # roda
        ax.add_patch(Rectangle((-GEO['r'], s * GEO['L'] / 2 - 0.025), 2 * GEO['r'], 0.05, color=HITAM, zorder=2))
    for _, r in p.iterrows():                                           # sinar sonar
        a = math.radians(r.arah_deg)
        ax.plot([r.x_m, r.x_m + 0.35 * math.cos(a)], [r.y_m, r.y_m + 0.35 * math.sin(a)], color=EMAS, lw=1.2)
        ax.plot(r.x_m, r.y_m, 'o', color=HITAM, ms=3)
        ax.text(r.x_m + 0.43 * math.cos(a), r.y_m + 0.43 * math.sin(a), str(int(r.sonar)), ha='center', va='center', fontsize=8)
    ax.plot(0, 0, '+', color=MERAH, ms=12, mew=2); ax.annotate('', xy=(0.25, 0), xytext=(0, 0), arrowprops=dict(arrowstyle='->', color=MERAH))
    ax.set_xlim(-0.8, 0.8); ax.set_ylim(-0.7, 0.7); ax.set_aspect('equal'); ax.set_xlabel('x robot (m)'); ax.set_ylabel('y robot (m)')
    ax.set_title('16 sonar relatif titik tengah sumbu roda (+ merah)')
    save(fig, 'sonar_tata_letak.png')

def sonar_test():                                                       # butir 3
    d = pd.read_csv(os.path.join(LOG, 'uji_sonar.csv'))
    peta = json.load(open(os.path.join(LOG, 'peta_uji_sonar.json')))
    fig, ax = plt.subplots(1, 2, figsize=(10, 4.4))
    draw_map(ax[0], peta)
    ax[0].scatter(d.xw, d.yw, c=d.galat_permukaan_m * 1000, cmap='YlOrBr', s=22, edgecolor=HITAM, lw=0.4, zorder=5)
    ax[0].plot(0, 0, 'k+', ms=10); ax[0].set_xlim(-1.6, 2.0); ax[0].set_ylim(-1.6, 1.4); ax[0].set_title('Titik sonar (12 arah robot), warna = galat')
    ax[1].hist(d.galat_permukaan_m * 1000, bins=20, color=EMAS, edgecolor=HITAM, label='model sumbu sonar')
    ax[1].hist(d.galat_titik_asli_m * 1000, bins=3, color=HITAM, label='titik pantul asli')
    ax[1].set_xlabel('jarak titik ke permukaan rintangan (mm)'); ax[1].set_ylabel('jumlah titik'); ax[1].legend()
    save(fig, 'sonar_uji.png')
    return dict(n=len(d), mean=float(d.galat_permukaan_m.mean() * 1000), median=float(d.galat_permukaan_m.median() * 1000),
                max=float(d.galat_permukaan_m.max() * 1000), asli_max=float(d.galat_titik_asli_m.max() * 1000))

def goto_goal():                                                        # butir 2
    s = pd.read_csv(os.path.join(LOG, 'langkah_goal.csv'))
    peta = json.load(open(os.path.join(LOG, 'peta_skenario_goal.json')))['1']
    fig = plt.figure(figsize=(10, 4.2))
    ax = fig.add_subplot(1, 2, 1); draw_map(ax, peta['peta'], peta)
    ax.plot(s.x, s.y, color=EMAS, lw=2); ax.set_title('Lintasan go-to-goal, skenario 1')
    ax2 = fig.add_subplot(2, 2, 2); ax2.plot(s.t, s.v, color=HITAM); ax2.set_ylabel('v (m/s)')
    ax3 = fig.add_subplot(2, 2, 4); ax3.plot(s.t, s.w, color=EMAS); ax3.set_ylabel(r'$\omega$ (rad/s)'); ax3.set_xlabel('waktu (s)')
    for a in (ax2, ax3):
        for tt in s.t[s.target.diff() != 0][1:]:
            a.axvline(tt, color=ABU, ls='--', lw=0.8)
    save(fig, 'goto_goal.png')

COMBOS = [('apf_setA', 'APF, set A'), ('bug2_setA', 'APF + Bug2, set A'), ('apf_setB', 'APF, set B'), ('bug2_setB', 'APF + Bug2, set B')]  # 2 algoritma x 2 set parameter

def scenarios():                                                        # butir 4, 5, 7
    maps = json.load(open(os.path.join(LOG, 'peta_skenario_bug2_setB.json')))  # peta (sama untuk semua kombinasi)
    st = {c: pd.read_csv(os.path.join(LOG, f'langkah_{c}.csv')) for c, _ in COMBOS}  # log per langkah
    for setp in ('A', 'B'):                                             # gambar lintasan per set parameter
        for part, nos in (('a', range(1, 6)), ('b', range(6, 11))):    # 5 skenario per gambar
            fig, axs = plt.subplots(1, 5, figsize=(13, 3.2))
            for ax, no in zip(axs, nos):
                sc = maps[str(no)]
                draw_map(ax, sc['peta'], sc)
                for a, c, lw, ls in ((f'apf_set{setp}', ABU, 1.4, '--'), (f'bug2_set{setp}', EMAS, 2.0, '-')):
                    s = st[a][st[a].skenario == no]
                    ax.plot(s.x, s.y, color=c, lw=lw, ls=ls, zorder=6, label='APF' if a.startswith('apf') else 'APF + Bug2')
                    f = s[s['mode'] == 'FOLLOW']
                    if a.startswith('bug2') and len(f):
                        ax.plot(f.x, f.y, '.', color=MERAH, ms=1.6, zorder=7)
                ax.set_title(f"{no}. {sc['nama']}", fontsize=7.5); ax.set_xticks([]); ax.set_yticks([])
            axs[0].legend(fontsize=7, loc='lower left')
            save(fig, f'lintasan_set{setp}_{part}.png')
    k = pd.concat([pd.read_csv(os.path.join(LOG, f'skenario_{c}.csv')).assign(kombinasi=c, label=lab) for c, lab in COMBOS])
    fig, ax = plt.subplots(1, 3, figsize=(12.5, 3.4))
    x = np.arange(1, 11)
    cols = [ABU, '#d9b26a', '#5a5e66', EMAS]                            # warna batang per kombinasi
    for i, ((c, lab), col) in enumerate(zip(COMBOS, cols)):
        s = k[k.kombinasi == c].set_index('skenario').reindex(x)
        off = (i - 1.5) * 0.2                                           # geser batang
        ax[0].bar(x + off, s.waktu_s, 0.2, color=col, edgecolor=HITAM, lw=0.4, label=lab)
        ax[1].bar(x + off, s.panjang_m, 0.2, color=col, edgecolor=HITAM, lw=0.4)
        ax[2].bar(x + off, s.jarak_aman_m * 100, 0.2, color=col, edgecolor=HITAM, lw=0.4)
        for xx, ok in zip(x, s.tuntas):
            if ok == 0:
                ax[0].text(xx + off, 4, 'x', ha='center', color=MERAH, fontsize=8, fontweight='bold')
    ax[0].set_ylabel('waktu tempuh (s)'); ax[1].set_ylabel('panjang lintasan (m)'); ax[2].set_ylabel('jarak aman minimum (cm)')
    for a in ax: a.set_xticks(x); a.set_xlabel('skenario')
    ax[0].legend(fontsize=7); ax[0].set_title('x merah = tidak tuntas (waktu habis 180 s)', fontsize=8)
    save(fig, 'kpi_skenario.png')
    return k
def main():
    res = {'sonar': sonar_test(), 'geometri': {kk: v for kk, v in GEO.items() if kk != 'sonar'}}
    sonar_layout()
    goto_goal()
    k = scenarios()
    k.to_csv(os.path.join(LOG, 'ringkasan_skenario.csv'), index=False)
    summ = []
    for a, lab in COMBOS:
        s = k[k.kombinasi == a]
        u = s[s.skenario.isin([6, 7, 9])]
        summ.append(dict(kombinasi=a, label=lab, tuntas=int(s.tuntas.sum()), tabrakan=int(s.tabrakan.sum()), buntu_tuntas=int(u.tuntas.sum()),
                         waktu_rata=float(s[s.tuntas == 1].waktu_s.mean()), panjang_rata=float(s[s.tuntas == 1].panjang_m.mean()),
                         jarak_aman_min=float(s.jarak_aman_m.min())))
    res['kpi'] = summ
    sim = os.path.join(LOG, 'simulink_vs_coppelia.csv')
    if os.path.exists(sim):
        res['simulink'] = pd.read_csv(sim).to_dict('records')
    json.dump(res, open(os.path.join(LOG, 'ringkasan.json'), 'w'), indent=1, default=float)
    print(pd.DataFrame(summ).round(3).to_string())

if __name__ == '__main__':
    main()
