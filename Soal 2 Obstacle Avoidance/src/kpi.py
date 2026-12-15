"""Tabel KPI dari logs/skenario.csv (batch terakhir yang lengkap).

    python src\\kpi.py
"""
import csv

from go_to_goal import ROOT, tambah_csv

ALGORITMA = ("apf", "apf_bug2")


def main():
    with open(ROOT / "logs" / "skenario.csv", newline="") as f:
        data = list(csv.DictReader(f))
    lengkap = [b for b in sorted({r["batch"] for r in data})
               if len({r["run"] for r in data if r["batch"] == b}) == 20]
    batch = lengkap[-1]

    hasil = {}  # (skenario, algoritma) -> ringkasan
    for r in data:
        if r["batch"] != batch:
            continue
        h = hasil.setdefault((int(r["skenario"]), r["algoritma"]),
                             {"ket": r["keterangan"], "sukses": True, "tabrak": 0,
                              "waktu": 0.0, "panjang": 0.0, "jarak": 1e9})
        h["sukses"] &= r["status"] == "berhasil"
        h["tabrak"] += r["status"] == "gagal_tabrakan"
        h["waktu"] += float(r["waktu_s"])
        h["panjang"] += float(r["panjang_m"])
        h["jarak"] = min(h["jarak"], float(r["jarak_min_m"]))

    nomor = sorted({n for n, _ in hasil})
    baris = []
    print(f"batch {batch}")
    for n in nomor:
        for a in ALGORITMA:
            h = hasil[n, a]
            baris.append([batch, n, h["ket"], a, "berhasil" if h["sukses"] else "gagal",
                          f"{h['waktu']:.1f}", f"{h['panjang']:.2f}", f"{h['jarak'] * 1000:.0f}"])
            print(f"S{n:02d} {a:8} {baris[-1][4]:8} {h['waktu']:6.1f} s {h['panjang']:6.2f} m "
                  f"{h['jarak'] * 1000:4.0f} mm  {h['ket']}")

    # waktu dan panjang hanya adil dibandingkan pada skenario yang diselesaikan keduanya
    sama = [n for n in nomor if all(hasil[n, a]["sukses"] for a in ALGORITMA)]
    print(f"\nskenario yang diselesaikan keduanya: {sama}")
    for a in ALGORITMA:
        semua = [hasil[n, a] for n in nomor]
        print(f"{a:8}: berhasil {sum(h['sukses'] for h in semua)}/{len(nomor)}, "
              f"tabrakan {sum(h['tabrak'] for h in semua)}, "
              f"rata-rata {sum(hasil[n, a]['waktu'] for n in sama) / len(sama):.1f} s dan "
              f"{sum(hasil[n, a]['panjang'] for n in sama) / len(sama):.2f} m, "
              f"jarak aman min {min(h['jarak'] for h in semua) * 1000:.0f} mm")

    (ROOT / "logs" / "kpi_skenario.csv").unlink(missing_ok=True)  # turunan, boleh dibuat ulang
    tambah_csv(ROOT / "logs" / "kpi_skenario.csv",
               ["batch", "skenario", "keterangan", "algoritma", "hasil", "waktu_s",
                "panjang_m", "jarak_min_mm"], baris)


if __name__ == "__main__":
    main()
