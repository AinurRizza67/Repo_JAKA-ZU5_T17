import os, sys, time, csv                                 # cek penyebab galat FK, hanya membaca (robot tidak digerakkan)
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import skenario_kontrol as k

NOMINAL = [(0, 90, 120.15), (430, 0, 0), (368.5, 0, 0), (0, 90, -114), (0, -90, 113.5), (0, 0, 107)]   # DH nominal ZU5 (URDF/STEP)

def error_pair():                                         # (galat FK tabel controller, galat FK tabel nominal) dalam mm
    q, tcp = list(k.data["sudut"]), np.array(k.data["tcp"][:3])
    p_ctrl = k.fk(q)[:3, 3]                                # tabel dari get_dh_param + tool
    p_nom = (k.frame(q, NOMINAL, np.eye(4), [0] * 6)[6] @ k.TOOL)[:3, 3]   # tabel nominal + tool yang sama
    return q, tcp, float(np.linalg.norm(p_ctrl - tcp)), float(np.linalg.norm(p_nom - tcp)), p_ctrl - tcp

if __name__ == "__main__":
    k.connect(sys.argv[1] if len(sys.argv) > 1 else None)
    time.sleep(1.0)
    print("tool (x y z rx ry rz):", [round(v, 3) for v in k.data["tool"]])
    print("basis dari controller:\n", np.round(k.BASIS, 4))
    print("Gerakkan robot dari JAKA App ke pose berbeda, lalu tekan Enter untuk mencatat. Ketik q lalu Enter untuk selesai.")
    hasil = []
    while input("> ").strip().lower() != "q":
        q, tcp, e_ctrl, e_nom, selisih = error_pair()
        hasil.append([round(v, 3) for v in q + list(tcp) + [e_ctrl, e_nom] + list(selisih)])
        print("q =", [round(v, 2) for v in q], "| galat tabel controller %.2f mm | galat tabel nominal %.2f mm | dx dy dz =" % (e_ctrl, e_nom), np.round(selisih, 2))
    k.disconnect()
    with open("cek_galat_fk.csv", "w", newline="") as f:
        csv.writer(f).writerows([["J1", "J2", "J3", "J4", "J5", "J6", "TCP x", "TCP y", "TCP z", "galat controller", "galat nominal", "dx", "dy", "dz"]] + hasil)
    print("tersimpan: cek_galat_fk.csv")
    # Cara membaca: galat nominal kecil dan galat controller besar = TCP di JAKA App dihitung dengan model nominal.
    # Kedua galat besar tetapi dx dy dz tetap = offset tool / user frame. Berubah-ubah tanpa pola = tabel atau urutan rotasi.
