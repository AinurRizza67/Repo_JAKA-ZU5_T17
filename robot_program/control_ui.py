import os
import time
import threading                                          # gerak titik jalan di thread terpisah agar UI tidak macet
import queue                                              # antrean pesan dari thread gerak ke UI
import tkinter as tk                                      # jalankan: py -3.12 control_ui.py (Python 3.12)
from tkinter import ttk, messagebox, filedialog           # ttk untuk tabel dan tab, messagebox untuk dialog, filedialog untuk simpan log
import matplotlib
matplotlib.use("TkAgg")                                   # grafik ditampilkan di jendela tkinter
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
import robot_control as k                                 # logika robot, harus di folder yang sama

try:                                                      # teks tajam di layar Windows dengan skala > 100%
    import ctypes
    ctypes.windll.shcore.SetProcessDpiAwareness(1)
except Exception:
    pass

# Style
FONT = ("Times New Roman", 12)                            # huruf biasa
FONT_B = ("Times New Roman", 12, "bold")                  # huruf judul kotak dan kepala tabel
MATLAB = ["#0072BD", "#D95319", "#EDB120", "#7E2F8E", "#77AC30", "#4DBEEE"]   # warna garis bawaan MATLAB
matplotlib.rcParams.update({"font.family": "Times New Roman", "font.size": 10, "axes.grid": True, "grid.color": "#d9d9d9",
                            "axes.prop_cycle": matplotlib.cycler(color=MATLAB), "xtick.direction": "in", "ytick.direction": "in",
                            "xtick.top": True, "ytick.right": True, "lines.linewidth": 1.2, "axes.linewidth": 0.8})   # gaya plot MATLAB
FOLDER_LOG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "log")   # tempat simpan otomatis log gerak

def button(induk, teks, perintah, **gaya):                # tombol kotak polos (tanpa sudut membulat)
    return tk.Button(induk, text=teks, command=perintah, font=FONT, relief="solid", bd=1, padx=8, **gaya)

# Main Window
root = tk.Tk()                                            # jendela utama
root.title("Control JAKA")
root.option_add("*Font", FONT)                            # semua widget memakai Times New Roman
pesan = queue.Queue()                                     # pesan dari thread gerak ke UI
sibuk = False                                             # True saat gerak titik berjalan

atas = tk.Frame(root, padx=8, pady=6)                     # baris atas: IP, Hubungkan, status, STOP
atas.pack(fill="x")
tk.Label(atas, text="IP").pack(side="left")
isi_ip = tk.Entry(atas, width=14)                         # kotak isian IP robot
isi_ip.insert(0, k.ROBOT_IP)                              # isi awal 10.5.5.100
isi_ip.pack(side="left", padx=4)
button(atas, "Hubungkan", lambda: connect()).pack(side="left")
label_status = tk.Label(atas, text="belum terhubung", font=FONT)   # power, enable, e-stop, galat FK
label_status.pack(side="left", padx=12)
button(atas, "STOP", lambda: stop(), bg="#c00000", fg="white", activebackground="#900000", width=10).pack(side="right")   # tombol berhenti merah

badan = tk.Frame(root, padx=8)                            # badan: kiri (kontrol) dan kanan (tabel)
badan.pack(fill="both", expand=True)
kiri = tk.Frame(badan)
kiri.pack(side="left", fill="y")
kanan = tk.Frame(badan)
kanan.pack(side="left", fill="both", expand=True, padx=(12, 0))

kotak_sendi = tk.LabelFrame(kiri, text="Gerak sendi", font=FONT_B, padx=6, pady=6)   # kotak gerak per sendi
kotak_sendi.pack(fill="x")
sendi = tk.IntVar(value=5)                                # sendi terpilih, awal J5
baris = tk.Frame(kotak_sendi)                             # baris 1: pilihan J1..J6
baris.pack(anchor="w")
for j in range(1, 7):
    tk.Radiobutton(baris, text="J%d" % j, variable=sendi, value=j).pack(side="left")
baris = tk.Frame(kotak_sendi)                             # baris 2: besar langkah dan kecepatan
baris.pack(anchor="w", pady=4)
tk.Label(baris, text="Langkah (°)").pack(side="left")
isi_langkah = tk.Entry(baris, width=6)                    # derajat per tekan
isi_langkah.insert(0, "5")
isi_langkah.pack(side="left", padx=4)
tk.Label(baris, text="Kecepatan (°/s)").pack(side="left")
isi_kec_sendi = tk.Entry(baris, width=6)                  # kecepatan sendi
isi_kec_sendi.insert(0, "10")
isi_kec_sendi.pack(side="left", padx=4)
baris = tk.Frame(kotak_sendi)                             # baris 3: tombol - dan +
baris.pack(anchor="w")
button(baris, "  -  ", lambda: jog(-1)).pack(side="left")
button(baris, "  +  ", lambda: jog(1)).pack(side="left", padx=4)
tk.Label(baris, text="(panah kiri / kanan)").pack(side="left")

kotak_titik = tk.LabelFrame(kiri, text="Gerak titik (mm)", font=FONT_B, padx=6, pady=6)   # kotak gerak ke titik xyz
kotak_titik.pack(fill="x", pady=8)
baris = tk.Frame(kotak_titik)                             # baris 1: isian X, Y, Z
baris.pack(anchor="w")
isi_xyz = []                                              # tiga kotak isian X, Y, Z
for nama in "XYZ":
    tk.Label(baris, text=nama).pack(side="left")
    e = tk.Entry(baris, width=7)
    e.pack(side="left", padx=(2, 6))
    isi_xyz.append(e)
baris = tk.Frame(kotak_titik)                             # baris 2: tombol pengelola daftar titik
baris.pack(anchor="w", pady=4)
button(baris, "Ambil TCP", lambda: take_tcp()).pack(side="left")              # salin posisi TCP sekarang ke isian
button(baris, "Tambah", lambda: add_point()).pack(side="left", padx=4)        # masukkan isian ke daftar
button(baris, "Hapus", lambda: delete_point()).pack(side="left")              # hapus titik terpilih
button(baris, "Kosongkan", lambda: daftar.delete(0, "end")).pack(side="left", padx=4)   # hapus semua titik
daftar = tk.Listbox(kotak_titik, height=8, font=FONT, relief="solid", bd=1)  # daftar titik berurutan
daftar.pack(fill="x")
baris = tk.Frame(kotak_titik)                             # baris 3: kecepatan, Cek, Jalankan
baris.pack(anchor="w", pady=4)
tk.Label(baris, text="Kecepatan (°/s)").pack(side="left")
isi_kec_titik = tk.Entry(baris, width=6)                  # kecepatan sendi saat gerak titik
isi_kec_titik.insert(0, "15")
isi_kec_titik.pack(side="left", padx=4)
button(baris, "Cek", lambda: check_points()).pack(side="left")                # uji IK semua titik tanpa gerak
tombol_jalan = button(baris, "Jalankan", lambda: run())                       # mulai gerak titik
tombol_jalan.pack(side="left", padx=4)

kotak_home = tk.LabelFrame(kiri, text="Home", font=FONT_B, padx=6, pady=6)    # pose awal yang disepakati
kotak_home.pack(fill="x")
baris = tk.Frame(kotak_home)                              # baris 1: tombol Home
baris.pack(anchor="w")
button(baris, "Ke Home", lambda: home()).pack(side="left")                    # gerak sendi ke HOME, tidak dicatat ke log
button(baris, "Jadikan pose ini Home", lambda: set_home()).pack(side="left", padx=4)
baris = tk.Frame(kotak_home)                              # baris 2: koordinat TCP Home (mm, derajat)
baris.pack(anchor="w", pady=(4, 0))
isi_home = []                                             # enam isian X, Y, Z, RX, RY, RZ
for nama in ("X", "Y", "Z", "RX", "RY", "RZ"):
    tk.Label(baris, text=nama).pack(side="left")
    e = tk.Entry(baris, width=7)
    e.pack(side="left", padx=(1, 3))
    isi_home.append(e)
button(kotak_home, "Simpan koordinat Home", lambda: set_home_tcp()).pack(anchor="w", pady=(4, 0))
pulang = tk.BooleanVar(value=False)                       # centang = otomatis ke Home setelah tiap Jalankan selesai
tk.Checkbutton(kotak_home, text="Kembali ke Home setelah Jalankan", variable=pulang).pack(anchor="w")
label_home = tk.Label(kotak_home, text="", font=FONT, anchor="w")             # sudut Home sekarang
label_home.pack(fill="x")

gaya = ttk.Style()                                        # gaya tabel data sendi
gaya.theme_use("clam")
gaya.configure("Treeview", font=FONT, rowheight=26)
gaya.configure("Treeview.Heading", font=FONT_B)
KOLOM = [("sudut", "Sudut (°)"), ("suhu", "Suhu (°C)"), ("tegangan", "Tegangan (V)"), ("arus", "Arus (A)"),
         ("torsi", "Torsi (Nm)"), ("daya", "P listrik (W)"), ("energi", "E listrik (J)"),
         ("daya_mek", "P mekanik (W)"), ("energi_mek", "E mekanik (J)")]   # (kunci di k.data, judul kolom)
tabel = ttk.Treeview(kanan, columns=[c for c, _ in KOLOM], height=6)          # tabel 6 baris (J1..J6)
tabel.heading("#0", text="Sendi")
tabel.column("#0", width=60, anchor="center")
for c, judul in KOLOM:
    tabel.heading(c, text=judul)
    tabel.column(c, width=108, anchor="e")                # angka rata kanan
for j in range(6):
    tabel.insert("", "end", iid=str(j), text="J%d" % (j + 1), values=[""] * len(KOLOM))
tabel.pack(fill="x")
label_tcp = tk.Label(kanan, text="TCP  X -  Y -  Z -  RX -  RY -  RZ -", font=FONT, anchor="w")   # pose TCP dari controller
label_tcp.pack(fill="x", pady=6)
button(kanan, "Reset energi", k.reset_energy).pack(anchor="w")                # nolkan energi kumulatif

kotak_log = tk.LabelFrame(kanan, text="Data log gerak", font=FONT_B, padx=6, pady=6)   # log tercatat tiap robot bergerak
kotak_log.pack(fill="x", pady=8)
baris = tk.Frame(kotak_log)                               # baris 1: selang, simpan otomatis, simpan manual
baris.pack(anchor="w")
tk.Label(baris, text="Selang (s)").pack(side="left")
pilih_selang = ttk.Combobox(baris, values=["0.1", "0.5", "1"], width=4, state="readonly", font=FONT)   # selang antar baris log
pilih_selang.set("0.1")
pilih_selang.pack(side="left", padx=4)
pilih_selang.bind("<<ComboboxSelected>>", lambda e: set_interval())
simpan_otomatis = tk.BooleanVar(value=False)              # centang = tiap gerakan langsung disimpan ke folder log
tk.Checkbutton(baris, text="Simpan otomatis", variable=simpan_otomatis).pack(side="left", padx=8)
button(baris, "Simpan log terakhir", lambda: save_last_log()).pack(side="left")   # pilih sendiri nama dan tempat berkas
label_log = tk.Label(kotak_log, text="log: belum ada gerakan", font=FONT, anchor="w")   # status log
label_log.pack(fill="x", pady=(4, 0))

kotak_beban = tk.LabelFrame(kanan, text="Estimasi payload", font=FONT_B, padx=6, pady=6)   # massa beban dari selisih torsi
kotak_beban.pack(fill="x")
baris = tk.Frame(kotak_beban)                             # baris 1: dua tombol
baris.pack(anchor="w")
button(baris, "Simpan acuan (tanpa beban)", lambda: payload_step(k.save_reference)).pack(side="left")
button(baris, "Hitung massa", lambda: payload_step(payload_text)).pack(side="left", padx=4)
label_beban = tk.Label(kotak_beban, text="1. robot diam tanpa beban: Simpan acuan  2. pasang beban, pose sama: Hitung massa", font=FONT, anchor="w")
label_beban.pack(fill="x", pady=(4, 0))

label_pesan = tk.Label(root, text="", font=FONT, anchor="w", padx=8, pady=4, relief="sunken", bd=1)   # baris pesan di bawah
label_pesan.pack(fill="x", side="bottom")

# Actions
def report(teks):                                         # tulis pesan, aman dipanggil dari thread mana saja
    pesan.put(teks)

def connect():                                            # tombol Hubungkan
    try:
        k.connect(isi_ip.get().strip())
        home_text()                                       # koordinat Home dihitung ulang dengan DH dan tool controller
        report("terhubung, DH dari controller dimuat")
    except Exception as e:
        messagebox.showerror("Koneksi", str(e))

def stop():                                               # tombol STOP dan tombol Esc
    k.stop_diminta = True                                 # menghentikan antrean titik
    if k.terhubung:
        k.stop()                                          # stop_program ke controller
        report("STOP dikirim")

def to_number(entry, nama):                               # baca isian sebagai angka
    try:
        return float(entry.get())
    except ValueError:
        raise ValueError("%s harus angka" % nama)

def jog(arah):                                            # tombol - / + : arah = -1 atau 1
    if not k.terhubung or sibuk:                          # diabaikan saat gerak titik berjalan
        return
    try:
        report(k.move_joint(sendi.get(), arah * to_number(isi_langkah, "Langkah"), to_number(isi_kec_sendi, "Kecepatan")))
    except Exception as e:
        report(str(e))

def take_tcp():                                           # tombol Ambil TCP
    for e, v in zip(isi_xyz, k.data["tcp"][:3]):
        e.delete(0, "end")
        e.insert(0, "%.2f" % v)

def add_point():                                          # tombol Tambah
    try:
        x, y, z = (to_number(e, n) for e, n in zip(isi_xyz, "XYZ"))
    except ValueError as e:
        report(str(e))
        return
    daftar.insert("end", "%.2f, %.2f, %.2f" % (x, y, z))

def delete_point():                                       # tombol Hapus
    for i in reversed(daftar.curselection()):
        daftar.delete(i)

def read_list():                                          # isi daftar jadi [(x, y, z), ...]
    return [tuple(float(v) for v in baris.split(",")) for baris in daftar.get(0, "end")]

def check_points():                                       # tombol Cek: IK semua titik tanpa menggerakkan robot
    if not daftar.size():
        return report("daftar titik kosong")
    q, info = k.plan_points(read_list())
    report("semua titik terjangkau" if q else "ditolak: " + info)

def run():                                                # tombol Jalankan
    global sibuk
    if not k.terhubung or sibuk or not daftar.size():
        return
    if not (k.data["power"] and k.data["enable"]):        # power on / enable tetap manual dari JAKA App
        return report("robot belum power on / enable (nyalakan dari JAKA App)")
    try:
        titik, kec = read_list(), to_number(isi_kec_titik, "Kecepatan")
    except ValueError as e:
        return report(str(e))
    if not messagebox.askyesno("Jalankan", "Gerak ke %d titik. Tombol e-stop sudah dalam jangkauan?" % len(titik)):   # konfirmasi keselamatan
        return
    sibuk = True
    tombol_jalan.config(state="disabled")                 # cegah tekan dua kali

    def worker():                                         # isi thread: gerak semua titik lalu kirim data grafik
        global sibuk
        try:
            if k.run_points(titik, kec, report):          # grafik hanya muncul setelah semua titik tercapai
                pesan.put(("grafik", list(k.rekam), titik))
                if pulang.get():                          # tunggu log siklus ditutup dulu agar gerak Home tidak ikut tercatat
                    t0 = time.time()
                    while k.log_aktif and time.time() - t0 < 5:
                        time.sleep(0.1)
                    k.go_home(kec, report)
        except Exception as e:
            report("galat: %s" % e)
        sibuk = False
    threading.Thread(target=worker, daemon=True).start()

def home_text():                                          # isi kotak koordinat dan tulis sudut Home di bawah tombol
    q, pesan = k.home_angles()                            # sudut dari IK koordinat Home (atau sudut HOME)
    pose = k.HOME_TCP or k.matrix_to_rpy(k.fk(k.HOME))
    for e, v in zip(isi_home, pose):
        e.delete(0, "end")
        e.insert(0, "%.2f" % v)
    sudut = "tidak terjangkau (%s)" % pesan if q is None else "(" + ", ".join("%.2f" % v for v in q) + ")°"
    label_home.config(text="Home: " + ("koordinat TCP" if k.HOME_TCP else "sudut sendi") + ", sudut " + sudut)

def set_home():                                           # tombol Jadikan pose ini Home: sudut + TCP sekarang ke home.json (permanen)
    if not k.terhubung:
        return report("belum terhubung")
    if not messagebox.askyesno("Home", "Jadikan pose sekarang sebagai Home (disimpan permanen)?\n(" + ", ".join("%.2f" % v for v in k.data["sudut"]) + ")°"):
        return
    k.save_home(k.data["sudut"], k.data["tcp"])
    home_text()
    report("Home disimpan ke home.json, dipakai juga saat program dibuka lagi")

def set_home_tcp():                                       # tombol Simpan koordinat Home: dari enam isian, dicek IK dulu
    try:
        pose = [to_number(e, n) for e, n in zip(isi_home, ("X", "Y", "Z", "RX", "RY", "RZ"))]
    except ValueError as e:
        return report(str(e))
    q, pesan = k.ik(k.rpy_to_matrix(*pose), k.HOME)
    if q is None:
        return report("koordinat Home ditolak: %s" % pesan)
    k.save_home(q, pose)
    home_text()
    report("koordinat Home disimpan ke home.json")

def home():                                               # tombol Ke Home: gerak sendi ke HOME di thread
    global sibuk
    if not k.terhubung or sibuk:
        return
    if not (k.data["power"] and k.data["enable"]):
        return report("robot belum power on / enable (nyalakan dari JAKA App)")
    try:
        kec = to_number(isi_kec_titik, "Kecepatan")
    except ValueError as e:
        return report(str(e))
    if not messagebox.askyesno("Ke Home", "Robot bergerak ke Home lewat gerak sendi. Jalur aman dan tombol e-stop dalam jangkauan?"):
        return
    sibuk = True
    tombol_jalan.config(state="disabled")

    def worker():
        global sibuk
        try:
            k.go_home(kec, report)
        except Exception as e:
            report("galat: %s" % e)
        sibuk = False
    threading.Thread(target=worker, daemon=True).start()

def set_interval():                                       # pilihan Selang (s) untuk log
    k.LOG_INTERVAL = float(pilih_selang.get())

def log_name():                                           # nama berkas log dari waktu gerakan dimulai
    return time.strftime("gerak_%Y%m%d_%H%M%S.csv", time.localtime(k.log_t0))

def write_log(path):                                      # simpan log ke path lalu tampilkan hasilnya
    try:
        label_log.config(text="tersimpan %d baris: %s" % (k.save_log(path), path))
    except OSError as e:
        label_log.config(text="gagal simpan log: %s" % e)

def save_last_log():                                      # tombol Simpan log terakhir
    if not k.log or k.log_aktif:
        return label_log.config(text="belum ada gerakan selesai untuk disimpan")
    path = filedialog.asksaveasfilename(defaultextension=".csv", initialfile=log_name(), filetypes=[("CSV", "*.csv")])
    if path:
        write_log(path)

def payload_text():                                       # hasil estimate_payload jadi satu baris teks
    m, per_sendi = k.estimate_payload()
    rinci = "  ".join("J%d %.2f" % (j, v) for j, v in per_sendi.items())
    return "massa payload %.2f kg   (menurut tiap sendi: %s kg)" % (m, rinci)

def payload_step(fungsi):                                 # jalankan Simpan acuan / Hitung massa di thread (butuh 6 s)
    if not k.terhubung or sibuk:
        return
    label_beban.config(text="mengambil torsi %d detik, robot jangan digerakkan..." % k.LAMA_SAMPEL)
    def worker():
        try:
            pesan.put(("beban", fungsi()))
        except Exception as e:
            pesan.put(("beban", "gagal: %s" % e))
    threading.Thread(target=worker, daemon=True).start()

def on_key(event):                                        # panah kiri/kanan = gerak sendi, tidak aktif saat mengetik
    if isinstance(event.widget, tk.Entry):
        return
    jog(1 if event.keysym == "Right" else -1)

root.bind("<Left>", on_key)
root.bind("<Right>", on_key)
root.bind("<Escape>", lambda e: stop())                   # Esc = STOP

# Plot (gaya MATLAB, muncul setelah gerak titik)
def plot(rekam, titik):                                   # jendela grafik dengan dua tab
    if len(rekam) < 2:
        return report("data rekaman terlalu sedikit")
    t = [r["waktu"] - rekam[0]["waktu"] for r in rekam]   # waktu mulai dari 0 s
    tanda = [ti for ti, r in zip(t, rekam) if "titik" in r]   # saat tiap titik tercapai (garis putus-putus)
    jendela = tk.Toplevel(root)
    jendela.title("Grafik gerak titik")
    tab = ttk.Notebook(jendela)
    tab.pack(fill="both", expand=True)

    fig = Figure(figsize=(13, 6), facecolor="white")      # tab 1: data sendi, 2 x 4 grafik
    isi = [("sudut", "Sudut sendi (°)"), ("torsi", "Torsi (Nm)"), ("arus", "Arus (A)"), ("suhu", "Suhu (°C)"),
           ("daya", "Daya listrik V·I (W)"), ("energi", "Energi listrik (J)"),
           ("daya_mek", "Daya mekanik τ·ω (W)"), ("energi_mek", "Energi mekanik (J)")]
    for n, (kunci, judul) in enumerate(isi):
        ax = fig.add_subplot(2, 4, n + 1)
        for j in range(6):                                # satu garis per sendi
            ax.plot(t, [r[kunci][j] for r in rekam], label="J%d" % (j + 1))
        for x in tanda:
            ax.axvline(x, color="k", ls="--", lw=0.6)
        ax.set_title(judul)
        ax.set_xlabel("waktu (s)")
        two_decimals(ax)
    fig.axes[0].legend(loc="best", fontsize=8)
    fig.tight_layout()
    add_tab(tab, fig, "Data sendi")

    fig3 = Figure(figsize=(10, 6), facecolor="white")     # tab 2: lintasan TCP
    grid = fig3.add_gridspec(1, 2, width_ratios=[1.2, 1], wspace=0.35)
    ax = fig3.add_subplot(grid[0], projection="3d")       # kiri: lintasan 3D dan titik target
    ax.plot(*[[r["tcp"][i] for r in rekam] for i in range(3)], color=MATLAB[0], label="lintasan TCP")
    ax.scatter(*zip(*titik), color=MATLAB[1], s=40, label="titik target")
    ax.set_xlabel("X (mm)"); ax.set_ylabel("Y (mm)"); ax.set_zlabel("Z (mm)")
    ax.legend(loc="best", fontsize=8)
    two_decimals(ax)
    ax = fig3.add_subplot(grid[1])                        # kanan: X, Y, Z terhadap waktu
    for i, nama in enumerate("XYZ"):
        ax.plot(t, [r["tcp"][i] for r in rekam], label=nama)
    for x in tanda:
        ax.axvline(x, color="k", ls="--", lw=0.6)
    ax.set_title("Posisi TCP (mm)")
    ax.set_xlabel("waktu (s)")
    ax.legend(loc="best", fontsize=8)
    two_decimals(ax)
    add_tab(tab, fig3, "Lintasan TCP")

def two_decimals(ax):                                     # angka posisi kursor di toolbar grafik: 2 angka di belakang koma
    ax.fmt_xdata = ax.fmt_ydata = ax.fmt_zdata = lambda v: "%.2f" % v

def add_tab(tab, fig, judul):                             # figure + toolbar (zoom, geser, simpan) di satu tab
    halaman = tk.Frame(tab)
    tab.add(halaman, text=judul)
    kanvas = FigureCanvasTkAgg(fig, master=halaman)
    NavigationToolbar2Tk(kanvas, halaman).update()
    kanvas.get_tk_widget().pack(fill="both", expand=True)
    kanvas.draw()

# Update Loop (tiap 200 ms)
def refresh():                                            # perbarui pesan, tabel, TCP, status
    while not pesan.empty():
        p = pesan.get()
        if isinstance(p, tuple) and p[0] == "beban":      # ("beban", teks) dari estimasi payload
            label_beban.config(text=p[1])
        elif isinstance(p, tuple):                        # ("grafik", rekam, titik) dari worker
            plot(p[1], p[2])
            tombol_jalan.config(state="normal")
        else:
            label_pesan.config(text=p)                    # pesan teks biasa
    if not sibuk:
        tombol_jalan.config(state="normal")
    if k.terhubung:
        d = k.data                                        # data terbaru dari Modbus dan JSON
        for j in range(6):
            tabel.item(str(j), values=["%.2f" % d[kunci][j] for kunci, _ in KOLOM])   # semua angka 2 angka di belakang koma
        label_tcp.config(text="TCP  X %.2f  Y %.2f  Z %.2f  RX %.2f  RY %.2f  RZ %.2f" % tuple(d["tcp"]))
        label_status.config(text="Power %d   Enable %d   E-stop %d   Galat FK %.2f mm" % (d["power"], d["enable"], d["estop"], k.fk_error()))
    if k.log_siap:                                        # satu gerakan selesai: simpan otomatis atau tunggu tombol
        k.log_siap = False
        if simpan_otomatis.get():
            os.makedirs(FOLDER_LOG, exist_ok=True)
            write_log(os.path.join(FOLDER_LOG, log_name()))
        else:
            label_log.config(text="gerakan selesai, %d baris (belum disimpan)" % len(k.log))
    elif k.log_aktif:
        label_log.config(text="merekam gerakan: %d baris" % len(k.log))
    root.after(200, refresh)                              # panggil lagi 200 ms kemudian

home_text()
refresh()
root.protocol("WM_DELETE_WINDOW", lambda: (k.disconnect(), root.destroy()))   # tutup koneksi saat jendela ditutup
root.mainloop()
