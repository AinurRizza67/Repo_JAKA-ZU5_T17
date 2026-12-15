# Logbook Proyek 3 - Soal 2: Obstacle Avoidance of Mobile Robot

| Tanggal | Anggota | Kegiatan | Hasil / kendala |
|---|---|---|---|
| 2026-12-13 | | Tahap 0: folder proyek, pasang Git, repositori | |
| 2026-12-13 | | Tahap 1: arena 5x5 m, baca geometri P3DX dan 16 sonar dari scene | r = 0.0975 m, L = 0.3310 m. Kendala: parameter folder model salah, diganti path aplikasi |
| 2026-12-13 | | Analisis repositori dosen (Coppelia_MObjectFollower); tambah set_velocity, read_sonar, pose di kelas Robot; uji gerak | v 0.2 -> 0.1999 m/s, w 0.5 -> 0.4999 rad/s. Rumus matriks dan L=0.28 dari repo tidak dipakai |
| 2026-12-13 | | Tata letak arena disesuaikan dengan gambar soal (2 tanaman, 3 target). Tahap 2: go-to-goal pose control, K_rho=0.8, K_alpha=2.0 | 3/3 target tercapai di arena tanpa rintangan, galat <= 50 mm. Sonar/tabrakan memakai mesh pot radius 0.15 m |
| 2026-12-13 | | Tahap 3: bacaan sonar -> titik di frame robot dan dunia (persepsi.py), uji dengan robot berputar di 2 posisi | 847 titik, galat median 60 mm, persentil-95 165 mm, maks 196 mm. Titik membentuk busur (lebar kerucut sonar). Jangkauan terbaca maks 1.00 m |
| 2026-12-13 | | Tahap 4: APF murni (K_rep=0.02, d0=0.5 m) di arena dengan 2 tanaman | 3/3 target, tanpa tabrakan, jarak aman minimum 187 mm. Belum diuji pada jalan buntu |
| 2026-12-13 | | Tahap 5: arena_u (rintangan U) dan lolos jalan buntu gaya Bug2 | APF saja: macet, timeout 120 s. APF+Bug2: 3/3 target, Target1 52.1 s, jarak aman min 168 mm, tanpa tabrakan. Di arena_soal2 hasil APF+Bug2 sama dengan APF |
| 2026-12-13 | | Tahap 6: model Simulink unicycle + go-to-goal, dibandingkan dengan CoppeliaSim | Bentuk lintasan selisih RMS 8 mm (maks 13 mm); selisih pada waktu yang sama RMS 169 mm (maks 330 mm) karena respons motor tidak dimodelkan |
| 2026-12-13 | | Tahap 7: 10 skenario x 2 algoritma (skenario.py, kpi.py), batch 20261213-211145 | APF 5/10, APF+Bug2 10/10, tabrakan 0. Gagal APF: S05, S06, S08-S10 (timeout 120 s). Kendala: percobaan pertama terputus karena scene dimuat sebelum simulasi berhenti; Robot.stop() kini menunggu |
