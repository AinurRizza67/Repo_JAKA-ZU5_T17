# Rekap log Soal 1-3 ke satu berkas Excel per soal: rapi, ada daftar isi dan kamus kolom  # py -3.12 buat_rekap_log.py [1 2 3]
# Penulis: Ainur Rizza                                                  # CSV asli tidak diubah (tetap bukti percobaan)

import os                                                               # path
import sys                                                              # argumen
import pandas as pd                                                     # baca CSV
from openpyxl.styles import Alignment, Font, PatternFill                # gaya sel
from openpyxl.utils import get_column_letter                            # nomor kolom -> huruf
from kamus_log import BERKAS, KELOMPOK, KOLOM, info_berkas              # arti berkas dan kolom

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))      # folder Tugas Butir PJBL
SOAL = {1: 'Soal 1 Pick and Place', 2: 'Soal 2 Obstacle Avoidance', 3: 'Soal 3 Sorting Robot'}
HEAD = PatternFill('solid', fgColor='1D1F23')                           # latar kepala tabel (gelap)
F_HEAD = Font(name='Arial', bold=True, color='FFFFFF')                  # huruf kepala
F_ISI = Font(name='Arial', size=10)                                     # huruf isi
F_JUDUL = Font(name='Arial', bold=True, size=14)                        # judul lembar


def gaya(ws, lebar_maks=45):                                            # rapikan satu lembar
    for c in ws[1]:
        c.fill, c.font = HEAD, F_HEAD
        c.alignment = Alignment(vertical='center', wrap_text=True)
    for row in ws.iter_rows(min_row=2):
        for c in row:
            c.font = F_ISI
            if isinstance(c.value, float):
                c.number_format = '0.0000' if abs(c.value) < 10 else '0.00'  # angka kecil 4 desimal
    for i, col in enumerate(ws.columns, 1):                             # lebar kolom mengikuti isi
        n = max(len(str(c.value)) if c.value is not None else 0 for c in list(col)[:300])
        ws.column_dimensions[get_column_letter(i)].width = min(max(10, n + 2), lebar_maks)
    ws.freeze_panes = 'A2'                                              # kepala tetap terlihat
    ws.auto_filter.ref = ws.dimensions                                  # tombol saring


def baca(path):                                                         # CSV atau TXT satu angka
    if path.endswith('.txt'):
        return pd.DataFrame({'nilai': [open(path, encoding='utf8').read().strip()]})
    return pd.read_csv(path)


def rekap(no):
    log = os.path.join(ROOT, SOAL[no], 'Log')
    out = os.path.join(log, 'Rekap Log Soal %d.xlsx' % no)
    files = sorted((f for f in os.listdir(log) if f.endswith(('.csv', '.txt')) and os.path.isfile(os.path.join(log, f))),
                   key=lambda f: (info_berkas(no, f)[0], f))            # urut per kelompok
    daftar, nama_lembar = [], {}
    for f in files:
        kel, butir, isi = info_berkas(no, f)
        lembar = os.path.splitext(f)[0][:31]                            # nama lembar Excel maks 31 huruf
        nama_lembar[f] = lembar
        n = len(baca(os.path.join(log, f)))
        daftar.append([KELOMPOK[kel], f, lembar, butir, n, isi])
    for f in sorted(os.listdir(log)):                                   # JSON: dicatat di daftar saja
        if f.endswith('.json'):
            kel, butir, isi = info_berkas(no, f)
            daftar.append([KELOMPOK[kel], f, '(tidak ditampilkan, format JSON)', butir, '', isi])
    with pd.ExcelWriter(out, engine='openpyxl') as xw:
        baca_saya = [
            ['Rekap Log %s' % SOAL[no]], [''],
            ['Berkas ini hanya salinan rapi. Data asli tetap di berkas CSV di folder yang sama (dibuat otomatis oleh program, termasuk percobaan gagal).'],
            ['Cara membaca: mulai dari lembar "Daftar Berkas", baca kelompok 1 (hasil utama), lalu buka lembar berkas yang ingin dilihat.'],
            ['Arti setiap kolom ada di lembar "Kamus Kolom". Tombol saring di baris kepala bisa dipakai, misalnya menyaring berhasil = 0.'],
            [''],
            ['Kenapa CSV tampak berantakan bila dibuka langsung di Excel?'],
            ['Excel berbahasa Indonesia memakai titik koma sebagai pemisah kolom dan koma sebagai desimal, sedangkan CSV program memakai koma dan titik.'],
            ['Akibatnya semua kolom masuk ke satu sel. Pakai rekap ini, atau di Excel: Data > From Text/CSV > Delimiter: Comma.'],
            [''],
            ['Folder Log/arsip berisi log rekaman video lama dan uji coba; tidak dipakai di laporan.'],
        ]
        pd.DataFrame(baca_saya).to_excel(xw, sheet_name='Baca Saya', index=False, header=False)
        pd.DataFrame(daftar, columns=['Kelompok', 'Berkas', 'Lembar', 'Butir', 'Jumlah baris', 'Isi']).to_excel(xw, sheet_name='Daftar Berkas', index=False)
        kol = []
        for f in files:
            for c in baca(os.path.join(log, f)).columns:
                kol.append([f, c, KOLOM[no].get(c, 'jumlah langkah bertabrakan' if c == 'nilai' else '')])
        pd.DataFrame(kol, columns=['Berkas', 'Kolom', 'Arti (satuan)']).to_excel(xw, sheet_name='Kamus Kolom', index=False)
        for f in files:
            baca(os.path.join(log, f)).to_excel(xw, sheet_name=nama_lembar[f], index=False)
        wb = xw.book
        ws = wb['Baca Saya']
        ws.column_dimensions['A'].width = 140
        for r in ws.iter_rows():
            for c in r:
                c.font = F_ISI
        ws['A1'].font = F_JUDUL
        ws['A7'].font = Font(name='Arial', bold=True)
        for name in wb.sheetnames[1:]:
            gaya(wb[name], 90 if name in ('Daftar Berkas', 'Kamus Kolom') else 45)
        for row in wb['Daftar Berkas'].iter_rows(min_row=2):
            row[5].alignment = Alignment(wrap_text=True, vertical='top')
    kosong = [k for k in kol if not k[2]]
    print('%s: %d lembar data, kolom tanpa arti: %s' % (out, len(files), kosong or 'tidak ada'))
    return daftar


if __name__ == '__main__':
    for no in [int(x) for x in sys.argv[1:]] or [1, 2, 3]:
        rekap(no)
