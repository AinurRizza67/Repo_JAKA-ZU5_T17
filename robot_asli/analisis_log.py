import sys, csv, glob, os                                 # ringkas log CSV gerak: rata-rata data sendi saat robot diam di tiap titik
import numpy as np                                        # pakai: py -3.12 analisis_log.py log/*.csv

DIAM = 0.05                                               # robot dianggap diam bila semua |kecepatan| < 0,05 deg/s
MIN_DIAM = 2.0                                            # potongan diam minimal 2 s supaya dihitung sebagai titik
SENDI = range(1, 7)

def read_log(path):                                       # baca CSV jadi dict kolom -> array
    with open(path, newline="", encoding="utf-8") as f:
        baris = list(csv.reader(f))
    kepala, isi = baris[0], np.array(baris[1:], float)
    return {k: isi[:, i] for i, k in enumerate(kepala)}

def column(d, kunci, j):                                  # kolom sendi j, mis. column(d, "torsi", 2)
    return next(v for k, v in d.items() if k.startswith("J%d %s " % (j, kunci)))

def still_segments(d):                                    # daftar (awal, akhir) indeks saat robot diam
    w = np.max([np.abs(column(d, "kecepatan", j)) for j in SENDI], axis=0)
    t, diam, hasil, mulai = d["waktu (s)"], w < DIAM, [], None
    for i, x in enumerate(np.r_[diam, False]):
        if x and mulai is None:
            mulai = i
        elif not x and mulai is not None:
            if t[i - 1] - t[mulai] >= MIN_DIAM:
                hasil.append((mulai, i))
            mulai = None
    return hasil

def summarize(path):                                      # satu baris ringkasan per titik diam
    d = read_log(path)
    rows = []
    for n, (a, b) in enumerate(still_segments(d)):
        tengah = a + (b - a) // 2                         # paruh kedua saja: torsi port 10000 sudah diperbarui
        r = {"berkas": os.path.basename(path), "titik": n + 1, "lama diam (s)": round(d["waktu (s)"][b - 1] - d["waktu (s)"][a], 2)}
        for j in SENDI:
            r["J%d torsi (Nm)" % j] = round(float(column(d, "torsi", j)[tengah:b].mean()), 3)
        for j in SENDI:
            r["J%d arus (A)" % j] = round(float(column(d, "arus", j)[tengah:b].mean()), 3)
        for sumbu in ("X", "Y", "Z"):
            r["TCP %s (mm)" % sumbu] = round(float(d["TCP %s (mm)" % sumbu][a:b].mean()), 2)
        rows.append(r)
    energi = sum(float(column(d, "energi", j)[-1]) for j in SENDI)            # energi listrik total di akhir log (J)
    energi_mek = sum(float(column(d, "energi_mek", j)[-1]) for j in SENDI)    # energi mekanik total (J)
    return rows, energi, energi_mek, float(d["waktu (s)"][-1])

if __name__ == "__main__":
    berkas = [p for pola in sys.argv[1:] for p in glob.glob(pola)] or glob.glob("log/*.csv")
    semua = []
    for path in berkas:
        rows, e, em, durasi = summarize(path)
        print("%s: %d titik diam, durasi %.1f s, energi listrik %.1f J, energi mekanik %.1f J" % (os.path.basename(path), len(rows), durasi, e, em))
        for r in rows:
            print("  titik %d (%.1f s): torsi J2 %.2f, J3 %.2f, J4 %.2f Nm | TCP %.1f, %.1f, %.1f" % (
                r["titik"], r["lama diam (s)"], r["J2 torsi (Nm)"], r["J3 torsi (Nm)"], r["J4 torsi (Nm)"], r["TCP X (mm)"], r["TCP Y (mm)"], r["TCP Z (mm)"]))
            r.update({"energi listrik berkas (J)": round(e, 2), "energi mekanik berkas (J)": round(em, 2), "durasi berkas (s)": round(durasi, 2)})
            semua.append(r)
    if semua:
        with open("ringkasan_log.csv", "w", newline="", encoding="utf-8") as f:
            tulis = csv.DictWriter(f, fieldnames=list(semua[0].keys()))
            tulis.writeheader()
            tulis.writerows(semua)
        print("tersimpan: ringkasan_log.csv (%d baris)" % len(semua))
