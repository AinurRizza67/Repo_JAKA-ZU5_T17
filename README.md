# Implementasi Pengukuran Konsumsi Energi dan Torsi Motor pada Robotic Manipulator dengan Variasi Payload

**PjBL Semester 5 Kelompok T17 · Robot JAKA ZU5**
Program Studi Sarjana Terapan Teknologi Rekayasa Otomasi, Departemen Teknik Elektro Otomasi, Fakultas Vokasi, ITS

![Robot JAKA ZU5 dan laptop program kendali saat pengujian](gambar/foto_pengujian.jpg)

| Anggota | NRP |
|---|---|
| Lean Fitrah Nanda | 2040241030 |
| Ainur Rizza | 2040241049 |
| Naomi Salwa Maulidia | 2040241079 |
| Yuannadi Ilham Almajidi | 2040241082 |
| Alviandar Situmorang | 2040241110 |

Dosen pembimbing: Slamet Budiprayitno, S.T., M.T.

---

## 1. Latar Belakang

Robot manipulator dipakai di industri untuk memindahkan material dan merakit dengan cepat serta teliti. Saat beban (payload) yang dibawa berubah, torsi yang harus diberikan motor setiap sendi dan energi listrik yang diserap robot juga berubah. Hubungan ini perlu diukur supaya kinerja robot, batas aman motor, dan biaya energinya dapat diketahui.

Proyek ini memakai robot kolaboratif **JAKA ZU5** (6 sendi, payload maksimum 5 kg). Kelompok membuat model matematis (forward kinematics, inverse kinematics, Jacobian, model torsi dan energi), menyimulasikannya di MATLAB/Simscape dan CoppeliaSim, lalu membuat program kendali sendiri yang menggerakkan robot asli, membaca sudut, arus, tegangan, dan torsi setiap sendi, serta mencatatnya ke berkas log. Robot diuji pada rute *pick-and-place* yang sama dengan variasi payload 0, 1, 3, dan 5 kg.

## 2. Tujuan Singkat

1. Menggerakkan robot JAKA ZU5 asli dari program sendiri berbasis forward dan inverse kinematics.
2. Mengukur torsi motor, arus, tegangan, daya, dan energi setiap sendi pada variasi payload.
3. Menilai kinerja dengan lima kriteria keberhasilan:

| Kode | Kriteria | Target |
|---|---|---|
| K1 | Galat posisi TCP (RMSE) | ≤ 3 mm untuk setiap payload |
| K2 | Repeatabilitas posisi (ISO 9283, 10 siklus) | ≤ 0,10 mm |
| K3 | Galat sudut sendi terhadap hasil IK | rata-rata ≤ 0,05°, maksimum ≤ 0,10° |
| K5 | Daya listrik rata-rata satu siklus pada payload 5 kg | ≤ 400 W |
| K8 | Ketepatan estimasi massa payload dari torsi sendi | ≤ 0,3 kg |

## 3. Isi Folder Repositori

```
Repo_JAKA-ZU5_T17/
├── README.md                     panduan ini
├── robot_program/                PROGRAM KENDALI robot JAKA ZU5 asli (Python + Tkinter)
│   ├── control_ui.py             jendela kendali (program yang dijalankan)
│   ├── robot_control.py          FK, IK, komunikasi controller, log, energi, estimasi payload
│   ├── requirements.txt          daftar pustaka Python
│   ├── Read tutorial.txt         tutorial singkat berbentuk teks
│   └── arsip/robot_tiruan.py     robot palsu untuk latihan tanpa robot (IP 127.0.0.1)
├── data_pengujian/               DATA LOG HASIL PENGUJIAN (satu CSV = satu siklus)
│   ├── 0kg/                      tanpa beban (acuan) + grafik/
│   ├── 1kg/                      payload 1 kg, 10 siklus + grafik/
│   ├── 3kg/                      payload 3 kg (diisi setelah pengujian)
│   └── 5kg/                      payload 5 kg (diisi setelah pengujian)
├── analysis/process_data.py      menghitung K1, K2, K3, K5, K8 dari data_pengujian (angka resmi laporan)
├── laporan/                      Laporan Akhir PjBL (docx dan pdf)
├── dokumen/                      Manual Book, penjelasan program, kriteria, skenario, daftar periksa demo
├── gambar/                       foto robot dan tangkapan layar antarmuka untuk README
├── simulasi_coppeliasim/         scene JAKA ZU5 dan program simulasi IK/blok diagram (CoppeliaSim 4.10)
├── matlab_simscape/ + STL Links/ model Simscape Multibody dari mesh STL tiap link
├── Soal 2 Obstacle Avoidance/    tugas tambahan PjBL Proyek 3: robot P3DX menghindari rintangan (APF + Bug2),
│                                 program, scene, Simulink, log, laporan; lihat README di dalamnya
└── sinkron.py                    menyalin versi terbaru dari folder kerja tim ke repo ini
```

## 4. Mengambil dan Memperbarui Repositori (git)

Pengambilan pertama (clone):

```
git clone https://github.com/AinurRizza67/Repo_JAKA-ZU5_T17.git
cd Repo_JAKA-ZU5_T17
```

Memperbarui ke versi terbaru (pull), dijalankan di dalam folder repo:

```
git pull origin main
```

Bila muncul konflik karena berkas lokal diubah, simpan dulu perubahan sendiri (`git stash`), jalankan `git pull origin main`, lalu kembalikan (`git stash pop`). Tanpa git, repo juga bisa diunduh dari halaman GitHub lewat **Code > Download ZIP**, lalu diekstrak.

## 5. Menjalankan Program

### 5.1 Persiapan (sekali saja, butuh internet)

1. Pasang **Python 3.12** dari python.org (centang *Add python.exe to PATH*; Tkinter ikut terpasang).
2. Buka PowerShell di folder `robot_program`, lalu pasang pustaka:
   ```
   py -3.12 -m pip install -r requirements.txt
   py -3.12 -c "import tkinter, numpy, matplotlib, pymodbus; print('SIAP')"
   ```
   Program **tidak** memakai JAKA SDK. Komunikasi memakai TCP JSON (port 10001 perintah, 10000 torsi) dan Modbus TCP (port 6502).

### 5.2 Latihan tanpa robot (robot tiruan)

```
py -3.12 arsip\robot_tiruan.py      (terminal 1, tunggu "mock siap")
py -3.12 control_ui.py              (terminal 2)
```

Isi IP `127.0.0.1`, klik **Hubungkan**.

> **Keterangan ilustrasi:** semua tangkapan layar antarmuka di README ini diambil saat program terhubung ke **robot tiruan** (IP 127.0.0.1). Angka sudut, arus, torsi, suhu, dan energinya hanya angka buatan untuk ilustrasi, bukan data robot asli. Data robot asli ada di `data_pengujian/`.

![Jendela kendali setelah terhubung (ilustrasi, robot tiruan)](gambar/ui_terhubung.png)

### 5.3 Menyambung ke robot asli

1. Nyalakan controller, pastikan tombol **emergency stop** dalam jangkauan.
2. Sambungkan laptop ke jaringan robot (kabel LAN atau Wi-Fi cabinet). Atur IP laptop manual ke `10.5.5.50`, subnet `255.255.255.0`. Cek dengan `ping 10.5.5.100`.
3. Di **JAKA App**: Power On, lalu Enable. Program sengaja tidak menyalakan atau meng-enable robot.
4. Jalankan `py -3.12 control_ui.py`, biarkan IP `10.5.5.100`, klik **Hubungkan**.
5. Sebelum bergerak, periksa baris atas: Power 1, Enable 1, Galat FK di bawah 1 mm, tegangan sekitar 48 V.

![Foto robot JAKA ZU5 dan cabinet controller di laboratorium](gambar/foto_robot_lab.jpg)

### 5.4 Prosedur pengujian satu siklus

| Langkah | Di antarmuka | Hasil |
|---|---|---|
| 1 | Kotak **Home**: klik **Ke Home** | Robot ke pose Home (X −421,34; Y 246,79; Z 358,25 mm) |
| 2 | Kotak **Data log gerak**: Selang `0.5`, centang **Simpan otomatis** | Setiap gerakan tersimpan ke `robot_program/log/` |
| 3 | Kotak **Gerak titik**: isi `450, 150, 150` lalu **Tambah**; isi `450, -150, 250` lalu **Tambah** | Daftar titik pick dan place |
| 4 | Klik **Cek** | Muncul "semua titik terjangkau" (robot belum bergerak) |
| 5 | Kecepatan `15`, klik **Jalankan**, jawab Yes | Robot ke pick, diam 5 s, ke place, diam 5 s |
| 6 | Jendela grafik muncul otomatis; simpan dengan ikon disket | Grafik sudut, torsi, arus, suhu, daya, energi |
| 7 | Pindahkan CSV dari `robot_program/log/` ke `data_pengujian/<payload>/` | Data siap diolah |

![Daftar titik dan hasil Cek (ilustrasi, robot tiruan)](gambar/fitur_titik.png)

![Jendela grafik setelah satu siklus (ilustrasi, robot tiruan)](gambar/jendela_grafik.png)

Tombol **STOP** atau tombol **Esc** menghentikan gerak dari program, tetapi **bukan pengganti emergency stop**.

### 5.5 Mengolah data menjadi nilai kriteria

Dari folder utama repo:

```
py -3.12 analysis/process_data.py
```

Keluaran yang diharapkan dengan data saat ini (0 kg dan 1 kg):

```
Beban  Siklus  Durasi(s)   K1 RMSE        K2 RP     K3 rata   K3 maks   K5 P (W)      K8 m rata      K8 galat
0kg         1      21.49   2.36 mm         - mm    0.0031°    0.005°      174.9           - kg          - kg
1kg        10      21.49   2.36 mm     0.000 mm    0.0036°    0.018°      207.5        0.93 kg       0.15 kg
```

Hasil juga disimpan di `analysis/results/ringkasan_kriteria.csv` dan `detail_per_siklus.json`. Setelah CSV 3 kg dan 5 kg dimasukkan ke foldernya, jalankan ulang perintah yang sama. Massa hasil timbangan dapat diubah di bagian `PAYLOAD` pada awal `process_data.py`.

## 6. Penjelasan Program Utama

| Program | Fungsi |
|---|---|
| `robot_program/control_ui.py` | Jendela kendali Tkinter: koneksi dan status, gerak per sendi, gerak ke titik XYZ (dicek IK dan batas sendi dulu), Home, tabel data enam sendi, log CSV, estimasi payload, jendela grafik |
| `robot_program/robot_control.py` | Inti perhitungan dan komunikasi: membaca tabel DH dari controller, forward kinematics, inverse kinematics analitik (CGA) dengan koreksi, Jacobian, membaca Modbus 10 kali per detik, menghitung daya V·I dan energi, mencatat log, estimasi massa payload dari selisih torsi |
| `robot_program/arsip/robot_tiruan.py` | Robot palsu yang meniru port controller, untuk latihan dan pengujian program tanpa robot |
| `analysis/process_data.py` | Menghitung K1 (RMSE), K2 (RP ISO 9283), K3 (galat sudut), K5 (energi dan daya per siklus), K8 (estimasi massa) dari `data_pengujian/` |
| `simulasi_coppeliasim/sim_total.py` | Simulasi blok diagram penuh di CoppeliaSim (buka `JAKA_ZU5.ttt` lebih dulu) |
| `simulasi_coppeliasim/Inverse_Kinematics_ver1.py`, `ver2.py` | Pengujian IK di CoppeliaSim: versi jurnal Wang dkk. dan versi penurunan kelompok |
| `matlab_simscape/build_jaka_simscape.m` | Membangun model Simscape Multibody JAKA ZU5 dari mesh di `STL Links/` |

Penjelasan rinci, penurunan rumus, dan cara pakai bergambar ada di `dokumen/Manual Book Pengoperasian JAKA ZU5 PjBL T17.pdf` dan `dokumen/Program Kendali JAKA ZU5.pdf`.

## 7. Keselamatan

- Power On dan Enable hanya dari JAKA App oleh operator; satu orang siaga di emergency stop.
- Program memeriksa batas sendi dan tinggi minimum TCP sebelum mengirim gerak.
- Mulai dengan kecepatan 10 sampai 15 °/s. Pastikan area kerja kosong.
- Payload maksimum 5 kg **termasuk dudukan**. Isi massa payload di JAKA App sebelum pengujian.

## 8. Memperbarui Repositori dari Folder Kerja Tim

```
py -3.12 sinkron.py
git add -A
git commit -m "pesan perubahan"
git push
```
