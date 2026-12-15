import os, shutil, filecmp                                # salin program yang benar-benar dipakai dari folder kerja ke repo ini
                                                          # pakai: py -3.12 sinkron.py   (jalankan sebelum git add / commit / push)
REPO = os.path.dirname(os.path.abspath(__file__))
KERJA = os.path.dirname(REPO)                             # folder "Robot Arm Semester 5"

PETA = [                                                  # (asal di folder kerja, tujuan di repo)
    ("Program/JAKA_Asli/robot_control.py", "robot_program/robot_control.py"),
    ("Program/JAKA_Asli/control_ui.py", "robot_program/control_ui.py"),
    ("Program/JAKA_Asli/requirements.txt", "robot_program/requirements.txt"),
    ("Program/JAKA_Asli/Read tutorial.txt", "robot_program/Read tutorial.txt"),
    ("Program/JAKA_Asli/arsip/robot_tiruan.py", "robot_program/arsip/robot_tiruan.py"),
    ("Program/CoppeliaSim/Inverse_Kinematics_ver1.py", "simulasi_coppeliasim/Inverse_Kinematics_ver1.py"),
    ("Program/CoppeliaSim/Inverse_Kinematics_ver2.py", "simulasi_coppeliasim/Inverse_Kinematics_ver2.py"),
    ("Program/CoppeliaSim/sim_total.py", "simulasi_coppeliasim/sim_total.py"),
    ("Program/CoppeliaSim/Manual_code.py", "simulasi_coppeliasim/Manual_code.py"),
    ("Program/CoppeliaSim/JAKA_ZU5.ttt", "simulasi_coppeliasim/JAKA_ZU5.ttt"),
    ("MATLAB/build_jaka_simscape.m", "matlab_simscape/build_jaka_simscape.m"),
    ("MATLAB/robotJAKA_sim.slx", "matlab_simscape/robotJAKA_sim.slx"),
    ("STL Links", "STL Links"),                           # mesh tiap link, dipanggil build_jaka_simscape.m lewat ../STL Links
    ("Tugas Butir PJBL/Soal 2 Obstacle Avoidance/Program/soal2_obstacle_avoidance.py", "Soal 2 Obstacle Avoidance/Program/soal2_obstacle_avoidance.py"),
    ("Tugas Butir PJBL/Soal 2 Obstacle Avoidance/Program/analisis_soal2.py", "Soal 2 Obstacle Avoidance/Program/analisis_soal2.py"),
    ("Tugas Butir PJBL/Soal 2 Obstacle Avoidance/Program/bangun_scene.py", "Soal 2 Obstacle Avoidance/Program/bangun_scene.py"),
    ("Tugas Butir PJBL/Soal 2 Obstacle Avoidance/Program/scene_soal2.ttt", "Soal 2 Obstacle Avoidance/Program/scene_soal2.ttt"),
    ("Tugas Butir PJBL/Soal 2 Obstacle Avoidance/Program/jalankan_semua.ps1", "Soal 2 Obstacle Avoidance/Program/jalankan_semua.ps1"),
    ("Tugas Butir PJBL/Soal 2 Obstacle Avoidance/Simulink", "Soal 2 Obstacle Avoidance/Simulink"),
    ("Tugas Butir PJBL/Soal 2 Obstacle Avoidance/Log", "Soal 2 Obstacle Avoidance/Log"),
    ("Tugas Butir PJBL/Soal 2 Obstacle Avoidance/Laporan/Laporan Soal 2 Obstacle Avoidance.pdf", "Soal 2 Obstacle Avoidance/Laporan/Laporan Soal 2 Obstacle Avoidance.pdf"),
    ("Tugas Butir PJBL/Soal 2 Obstacle Avoidance/Panduan Simulasi Soal 2.pdf", "Soal 2 Obstacle Avoidance/Panduan Simulasi Soal 2.pdf"),
    ("Tugas Butir PJBL/Alat Rekap Log/buat_rekap_log.py", "Alat Rekap Log/buat_rekap_log.py"),
    ("Dokumen_Tim/Kontrol_JAKA_Asli/Program Kendali JAKA ZU5.pdf", "dokumen/Program Kendali JAKA ZU5.pdf"),
    ("Dokumen_Tim/Manual_Book/Manual Book Pengoperasian JAKA ZU5 PjBL T17.pdf", "dokumen/Manual Book Pengoperasian JAKA ZU5 PjBL T17.pdf"),
    ("Dokumen_Tim/Manual_Book/Manual Book Pengoperasian JAKA ZU5 PjBL T17.docx", "dokumen/Manual Book Pengoperasian JAKA ZU5 PjBL T17.docx"),
    ("Dokumen_Tim/Usulan Kriteria Keberhasilan PjBL T17.pdf", "dokumen/Usulan Kriteria Keberhasilan PjBL T17.pdf"),
    ("Dokumen_Tim/Skenario_Pengujian_PjBL_T17_JAKA_ZU5.docx", "dokumen/Skenario Pengujian PjBL T17 JAKA ZU5.docx"),
    ("Dokumen_Tim/Daftar_Periksa_Demo/Daftar Periksa Pengujian dan Demo Akhir PjBL T17.pdf", "dokumen/Daftar Periksa Pengujian dan Demo Akhir PjBL T17.pdf"),
    ("Dokumen_Tim/Daftar_Periksa_Demo/Daftar Periksa Pengujian dan Demo Akhir PjBL T17.docx", "dokumen/Daftar Periksa Pengujian dan Demo Akhir PjBL T17.docx"),
    ("Dokumen_Tim/Laporan_PjBL/Laporan PjBL T17 AI.pdf", "laporan/Laporan Akhir PjBL T17 (V1 Perhitungan di Bab 3).pdf"),
    ("Dokumen_Tim/Laporan_PjBL/Laporan PjBL T17 (V1 Perhitungan di Bab 3).docx", "laporan/Laporan Akhir PjBL T17 (V1 Perhitungan di Bab 3).docx"),
    ("Dokumen_Tim/Laporan_PjBL/Laporan PjBL T17 ori.pdf", "laporan/Laporan Akhir PjBL T17 (V2 Bab 2 Tetap).pdf"),
    ("Dokumen_Tim/Laporan_PjBL/Laporan PjBL T17 (V2 Bab 2 Tetap).docx", "laporan/Laporan Akhir PjBL T17 (V2 Bab 2 Tetap).docx"),
    ("Dokumen_Tim/Manual_Book/gambar_readme", "gambar"),  # tangkapan layar antarmuka (robot tiruan) dan foto robot untuk README
]                                                         # data_pengujian/ dan analysis/ ditulis langsung di repo ini (bukan salinan)

def copy_one(asal, tujuan):                               # salin satu berkas bila baru atau berubah, kembalikan True bila disalin
    if os.path.exists(tujuan) and filecmp.cmp(asal, tujuan, shallow=False):
        return False
    os.makedirs(os.path.dirname(tujuan), exist_ok=True)
    shutil.copy2(asal, tujuan)
    return True

if __name__ == "__main__":
    salin = sama = 0
    for asal, tujuan in PETA:
        a, t = os.path.join(KERJA, asal), os.path.join(REPO, tujuan)
        if not os.path.exists(a):
            print("TIDAK ADA:", asal)
            continue
        pasangan = [(a, t)] if os.path.isfile(a) else [
            (os.path.join(akar, f), os.path.join(t, os.path.relpath(os.path.join(akar, f), a)))
            for akar, folder, berkas in os.walk(a) for f in berkas if "__pycache__" not in akar]
        for x, y in pasangan:
            if copy_one(x, y):
                salin += 1
                print("disalin:", os.path.relpath(y, REPO))
            else:
                sama += 1
    print("%d berkas disalin, %d sudah sama" % (salin, sama))
