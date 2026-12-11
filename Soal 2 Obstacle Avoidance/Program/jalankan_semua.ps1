# Soal 2 Obstacle Avoidance: menjalankan ulang SELURUH pengerjaan         # CoppeliaSim harus sudah menyala (port 23000)
# Penulis: Ainur Rizza                                                  # pakai: .\jalankan_semua.ps1

$ErrorActionPreference = 'Stop'                                         # berhenti bila ada langkah yang gagal
Set-Location $PSScriptRoot                                              # bekerja dari folder Program

python bangun_scene.py                                                  # scene baru dari model bawaan
python soal2_obstacle_avoidance.py --uji-arah                           # butir 1
python soal2_obstacle_avoidance.py --skenario 1 --algoritma goal        # butir 2
python soal2_obstacle_avoidance.py --uji-sonar                          # butir 3
python soal2_obstacle_avoidance.py --skenario semua --algoritma apf --label setA --k-rep 0.05 --d0 0.55  # butir 4 dan 7, set A
python soal2_obstacle_avoidance.py --skenario semua --algoritma bug2 --label setA --k-rep 0.05 --d0 0.55 # butir 5 dan 7, set A
python soal2_obstacle_avoidance.py --skenario semua --algoritma apf --label setB   # set B (bawaan program)
python soal2_obstacle_avoidance.py --skenario semua --algoritma bug2 --label setB
Push-Location ..\Simulink; matlab -batch "soal2_simulink"; Pop-Location  # butir 6
python analisis_soal2.py                                              # KPI dan grafik
python '..\..\Alat Rekap Log\buat_rekap_log.py' 2                       # rekap log Excel (Log\Rekap Log Soal 2.xlsx)
