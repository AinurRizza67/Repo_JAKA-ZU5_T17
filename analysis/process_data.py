# Olah data log pengujian menjadi nilai kriteria K1, K2, K3, K5.
# Jalankan dari folder repo:  py -3.12 analysis/process_data.py
# Data dibaca dari data_pengujian/<payload>/*.csv (satu CSV = satu siklus), hasil ke analysis/results/.
import csv, glob, json, os, re, sys
import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.join(REPO, "robot_program"))
import robot_control as k                              # FK, IK, payload_arm dari program kendali yang sama

DATA = os.path.join(REPO, "data_pengujian")
HASIL = os.path.join(REPO, "analysis", "results")
PAYLOAD = {"0kg": 0.0, "1kg": 1.0, "2kg": 2.0, "3kg": 3.0, "5kg": 5.0}   # massa hasil timbangan (kg), ubah bila timbangan berbeda
TARGET = {"T1": (450, 150, 150), "T2": (450, -150, 250)}   # titik uji 1 dan 2 (mm), Z T2 250 agar beban tidak menyentuh meja
TOOL_Z = 100                                              # TCP_OFFSET di JAKA App (mm)
G = 9.81                                                  # percepatan gravitasi (m/s^2)
BATAS = {"K1": 3.0, "K2": 0.10, "K3_rata": 0.05, "K3_maks": 0.10, "K5": 400.0}   # batas lulus kriteria

k.TOOL = np.eye(4); k.TOOL[2, 3] = TOOL_Z


def read(path):                                           # CSV log ke dict kolom numpy
    with open(path, encoding="utf-8") as f:
        r = list(csv.reader(f))
    a = np.array([[float(x) for x in row] for row in r[1:]])
    return {h: a[:, i] for i, h in enumerate(r[0])}


def col(d, nama):                                         # array (n, 6) untuk J1..J6
    return np.column_stack([next(v for h, v in d.items() if h.startswith("J%d %s (" % (j + 1, nama))) for j in range(6)])


def segments(d):                                          # potongan baris saat semua sendi diam (titik uji 1 lalu 2)
    diam = np.abs(col(d, "kecepatan")).max(axis=1) < 0.05
    seg, mulai = [], None
    for i, s in enumerate(diam):
        if s and mulai is None:
            mulai = i
        if (not s or i == len(diam) - 1) and mulai is not None:
            akhir = i if s else i - 1
            if mulai > 0:                                 # diam di awal log (sebelum berangkat) dilewati
                seg.append((mulai, akhir))
            mulai = None
    return seg


def hold_torque(d, a, b):                                 # torsi diam: buang 2 s pertama (nilai port 10000 masih dari fase gerak)
    t = d["waktu (s)"]
    pilih = [i for i in range(a, b + 1) if t[i] - t[a] >= 2.0]
    return col(d, "torsi")[pilih].mean(axis=0)


def analyze(path):                                        # satu siklus: posisi, sudut, torsi di tiap titik, energi
    d = read(path)
    t, q = d["waktu (s)"], col(d, "sudut")
    tcp = np.column_stack([d[n] for n in k.NAMA_TCP[:3]])
    T0, q_ref = k.fk(list(q[0])), list(q[0])              # orientasi awal dipakai untuk semua titik, sama seperti program
    titik = {}
    for (nama, xyz), (a, b) in zip(TARGET.items(), segments(d)):
        if np.linalg.norm(tcp[a] - np.array(xyz)) > 5:    # berhenti di tengah (mis. collision 5 kg), bukan di titik uji
            break
        Tt = T0.copy(); Tt[:3, 3] = xyz
        q_cmd, _ = k.ik(Tt, q_ref)                         # sudut perintah hasil IK
        q_ref = q_cmd
        titik[nama] = {"tcp": tcp[a], "q_cmd": np.round(q_cmd, 3), "q_act": q[a],
                       "tau": hold_torque(d, a, b), "b": k.payload_arm(list(q[a]))}
    E = np.round(col(d, "energi")[-1])                    # energi dinolkan saat Jalankan, baris akhir = energi satu siklus (J, dibulatkan seperti laporan)
    return {"file": os.path.basename(path), "durasi": float(t[-1]), "titik": titik, "energi": E, "daya_rata": float(E.sum() / round(t[-1], 2))}


def cycle_number(path):                                   # urutkan berkas berdasarkan angka di nama berkas
    angka = re.findall(r"(\d+)", os.path.basename(path))
    return int(angka[-1]) if angka else 0


def main():
    os.makedirs(HASIL, exist_ok=True)
    semua = {}
    for nama in PAYLOAD:
        berkas = sorted(glob.glob(os.path.join(DATA, nama, "*.csv")), key=cycle_number)
        siklus = [analyze(f) for f in berkas]
        tuntas = [h for h in siklus if len(h["titik"]) == len(TARGET)]
        if len(tuntas) < len(siklus):
            print("%s: %d log tidak tuntas (gerak terhenti sebelum titik uji 2), tidak dipakai untuk K1-K3" % (nama, len(siklus) - len(tuntas)))
        if tuntas:
            semua[nama] = tuntas
        elif siklus:                                      # hanya ada log tidak tuntas: K5 saja, sebagai catatan
            h = siklus[0]
            print("%s: daya rata-rata log tidak tuntas %.1f W, energi %.0f J dalam %.2f s" % (nama, h["daya_rata"], h["energi"].sum(), h["durasi"]))
    baris = []
    for nama, siklus in semua.items():
        e = [np.linalg.norm(h["titik"][t]["tcp"] - np.array(TARGET[t])) for h in siklus for t in TARGET]
        rmse = float(np.sqrt(np.mean(np.square(e))))                                  # K1
        rp = []
        for t in TARGET:                                                              # K2 menurut ISO 9283
            P = np.array([h["titik"][t]["tcp"] for h in siklus])
            l = np.linalg.norm(P - P.mean(axis=0), axis=1)
            rp.append(l.mean() + 3 * l.std(ddof=1) if len(P) > 1 else np.nan)
        dq = np.round(np.array([np.abs(np.round(h["titik"][t]["q_act"], 2) - h["titik"][t]["q_cmd"]) for h in siklus for t in TARGET]), 3)   # K3, 3 desimal seperti laporan
        P_rata = float(np.mean([h["daya_rata"] for h in siklus]))                    # K5
        E_rata = float(np.mean([h["energi"].sum() for h in siklus]))
        baris.append({
            "payload": nama, "siklus": len(siklus), "durasi_rata_s": round(float(np.mean([h["durasi"] for h in siklus])), 2),
            "K1_rmse_mm": round(rmse, 2), "K2_rp_mm": round(float(np.nanmax(rp)), 3) if len(siklus) > 1 else "",
            "K3_rata_deg": round(float(dq.mean()), 4), "K3_maks_deg": round(float(dq.max()), 3),
            "K5_energi_J": round(E_rata, 0), "K5_daya_W": round(P_rata, 1),
        })
    with open(os.path.join(HASIL, "ringkasan_kriteria.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(baris[0])); w.writeheader(); w.writerows(baris)
    detail = {n: [{"file": h["file"], "durasi": h["durasi"], "energi_J": h["energi"].round(2).tolist(), "daya_rata_W": round(h["daya_rata"], 2),
                   "titik": {t: {kk: np.round(v, 4).tolist() for kk, v in p.items()} for t, p in h["titik"].items()}} for h in s] for n, s in semua.items()}
    with open(os.path.join(HASIL, "detail_per_siklus.json"), "w", encoding="utf-8") as f:
        json.dump(detail, f, indent=1)
    return baris


def status(nilai, batas):
    return "-" if nilai == "" else ("LULUS" if nilai <= batas else "BELUM")


if __name__ == "__main__":
    hasil = main()
    print("%-6s %6s %10s %9s %12s %11s %9s %10s %10s" % ("Beban", "Siklus", "Durasi(s)", "K1 RMSE", "K2 RP", "K3 rata", "K3 maks", "K5 P (W)", "K5 E (J)"))
    for b in hasil:
        print("%-6s %6d %10.2f %6.2f mm %9s mm %9.4f° %8.3f° %10.1f %10.0f" % (
            b["payload"], b["siklus"], b["durasi_rata_s"], b["K1_rmse_mm"], "%.3f" % b["K2_rp_mm"] if b["K2_rp_mm"] != "" else "-",
            b["K3_rata_deg"], b["K3_maks_deg"], b["K5_daya_W"], b["K5_energi_J"]))
    print("\nStatus (batas: K1 <= 3 mm, K2 <= 0,10 mm, K3 <= 0,05°/0,10°, K5 <= 400 W pada 5 kg)")
    for b in hasil:
        k5 = status(b["K5_daya_W"], BATAS["K5"]) if b["payload"] == "5kg" else "-"
        print("%-6s K1 %-6s K2 %-6s K3 %-6s K5 %s" % (b["payload"], status(b["K1_rmse_mm"], BATAS["K1"]), status(b["K2_rp_mm"], BATAS["K2"]),
              "LULUS" if b["K3_rata_deg"] <= BATAS["K3_rata"] and b["K3_maks_deg"] <= BATAS["K3_maks"] else "BELUM", k5))
    print("\nTersimpan: analysis/results/ringkasan_kriteria.csv dan detail_per_siklus.json")
