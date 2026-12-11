# PjBL T-17: Pengukuran Konsumsi Energi dan Torsi Motor JAKA ZU5 dengan Variasi Payload

Repositori kelompok PjBL T-17, Teknologi Rekayasa Otomasi, DTEO FV ITS. Isinya hanya program dan berkas yang dipakai proyek.

| Folder | Isi | Cara menjalankan |
|---|---|---|
| `robot_asli/` | Program kendali robot JAKA ZU5 asli: FK, IK (CGA + koreksi), TCP JSON port 10001/10000, Modbus TCP port 6502, log CSV, energi | `py -3.12 -m pip install -r requirements.txt` lalu `py -3.12 ui_kontrol.py` (lihat `Read tutorial.txt`) |
| `robot_asli/analisis_log.py` | Ringkasan log CSV per titik diam (torsi, arus, TCP, energi) | `py -3.12 analisis_log.py log/*.csv` |
| `robot_asli/arsip/` | `robot_tiruan.py` (latihan tanpa robot, IP 127.0.0.1), `cek_galat_fk.py` (diagnosis galat FK, hanya membaca) | lihat `Read tutorial.txt` |
| `simulasi_coppeliasim/` | Scene JAKA ZU5 dari model SolidWorks, IK ver1 (jurnal Wang dkk.) dan ver2 (kelompok), `sim_total.py` (blok diagram penuh) | buka CoppeliaSim 4.10, lalu `python sim_total.py` |
| `matlab_simscape/` + `STL Links/` | Model Simscape Multibody dari mesh STL | jalankan `build_jaka_simscape.m` di MATLAB |
| `Soal 2 Obstacle Avoidance/` + `Alat Rekap Log/` | Tugas tambahan PjBL Proyek 3 Soal 2 (Obstacle Avoidance P3DX): program, Simulink, log, laporan. Nama folder dipertahankan karena dipakai path di skrip | lihat `Panduan Simulasi Soal 2.pdf` |
| `dokumen/` | Penjelasan program kendali (penurunan FK, IK, protokol, cara pakai) | |

Kebutuhan: Python 3.12, numpy, matplotlib, pymodbus (robot asli), coppeliasim-zmqremoteapi-client (simulasi), MATLAB R2026b dengan Simscape Multibody. Program **tidak** memakai JAKA SDK.

## Memperbarui repositori

Folder kerja tim tetap menjadi sumber utama. Sebelum commit, salin versi terbaru:

```
py -3.12 sinkron.py
git add -A
git commit -m "pesan perubahan"
git push
```

Daftar berkas yang disalin ada di `PETA` dalam `sinkron.py`. Tambahkan baris di sana jika ada program baru yang harus ikut.

## Keselamatan robot

Program tidak pernah menyalakan atau meng-enable robot; Power On dan Enable dilakukan manusia dari JAKA App. Pastikan e-stop dalam jangkauan dan mulai dengan kecepatan 10 sampai 15 derajat per detik.

## Anggota

Lean Fitrah Nanda (2040241030), Ainur Rizza (2040241049), Naomi Salwa Maulidia (2040241079), Yuannadi Ilham Almajidi (2040241082), Alviandar Situmorang (2040241110). Pembimbing: Slamet Budiprayitno, S.T., M.T.
