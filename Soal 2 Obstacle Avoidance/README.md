# Tugas Tambahan PjBL Proyek 3 · Soal 2: Obstacle Avoidance of Mobile Robot

Robot Pioneer P3DX di CoppeliaSim bergerak ke tiga target berurutan sambil menghindari rintangan, termasuk jalan buntu berbentuk U. Hasil akhir: **APF+Bug2 menyelesaikan 10 dari 10 skenario tanpa tabrakan**, sedangkan APF saja 5 dari 10 (target soal minimal 8 dari 10). Penjelasan lengkap ada di `Laporan Tugas Tambahan Soal 2_T-17.pdf` (docx juga tersedia).

## Isi folder

| Folder / berkas | Isi |
|---|---|
| `src/robot.py` | Satu-satunya kelas yang memanggil simulator (ZMQ Remote API) |
| `src/go_to_goal.py` | Pose control ke beberapa target berurutan |
| `src/persepsi.py` | Bacaan 16 sonar menjadi titik rintangan di frame robot dan dunia |
| `src/apf.py` | Artificial Potential Field (gaya tarik ke target + gaya tolak dari titik sonar) |
| `src/bug2.py` | APF + lolos jalan buntu gaya Bug2 (susur dinding, kembali di m-line) |
| `src/jalankan_apf.py` | Menjalankan navigasi ke semua target, setiap percobaan dicatat ke CSV |
| `src/skenario.py`, `src/kpi.py` | Uji 10 skenario x 2 algoritma dan tabel KPI |
| `src/gambar_skenario.py` | Gambar lintasan 10 skenario untuk laporan |
| `src/cek_koneksi.py`, `baca_geometri.py`, `uji_gerak_sonar.py`, `uji_persepsi.py`, `ekspor_target.py` | Uji koneksi, geometri robot, gerak dan sonar, persepsi, ekspor target untuk Simulink |
| `scene/` | Arena CoppeliaSim (`arena_soal2.ttt`, `arena_u.ttt`, `arena_tanpa_rintangan.ttt`, `arena_dasar.ttt`) dan skrip pembuatnya |
| `simulink/` | Model unicycle + go-to-goal (`gotogoal_unicycle.slx`), `buat_model.m`, `bandingkan.m` |
| `logs/` | Semua log percobaan (CSV + grafik), termasuk yang gagal, dan `kpi_skenario.csv` |
| `docs/logbook.md` | Catatan kegiatan tiap tahap beserta hasil dan kendala |

## Cara menjalankan

Kebutuhan: CoppeliaSim 4.10, Python 3.12 dengan `coppeliasim-zmqremoteapi-client` dan `matplotlib`, MATLAB/Simulink (untuk bagian Simulink).

```
py -3.12 -m pip install coppeliasim-zmqremoteapi-client matplotlib
```

1. Buka CoppeliaSim, lalu buka `scene/arena_soal2.ttt`.
2. Dari folder ini (`Soal 2 Obstacle Avoidance`), jalankan:

```
py -3.12 src\cek_koneksi.py                 cek koneksi Python ke CoppeliaSim
py -3.12 src\jalankan_apf.py                navigasi APF ke 3 target
py -3.12 src\jalankan_apf.py --bug2         navigasi APF + Bug2
py -3.12 src\jalankan_apf.py --bug2 --scene arena_u     uji jalan buntu U
py -3.12 src\skenario.py                    10 skenario x 2 algoritma (hasil ke logs/skenario.csv)
py -3.12 src\kpi.py                         tabel KPI dari batch terakhir
```

3. Simulink: buka MATLAB di folder `simulink`, jalankan `bandingkan` (model dibuat otomatis oleh `buat_model` bila belum ada) untuk membandingkan lintasan Simulink dengan log CoppeliaSim.

## Hasil KPI (batch 20261213-211145)

| Algoritma | Skenario selesai | Tabrakan |
|---|---|---|
| APF | 5 dari 10 (gagal S05, S06, S08 sampai S10: timeout 120 s) | 0 |
| APF + Bug2 | 10 dari 10 | 0 |

Rincian waktu tempuh, panjang lintasan, dan jarak aman minimum tiap skenario ada di `logs/kpi_skenario.csv`.
