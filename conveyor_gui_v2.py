"""
GUI Tkinter (tema gelap "Nebula") untuk simulasi sistem penggerak konveyor rantai
pertambangan (motor induksi FOC + gearbox planet 2 tingkat + torque limiter +
sproket/rantai + Adaptive PID gain scheduling).

Fitur baru dibanding conveyor_gui.py:
  * tema gelap penuh (ttk + matplotlib + gnuplot), banner animasi, grafik dengan efek glow
  * tab GNUplot: kurva halus (Gaussian) dan envelope atas/bawah, dengan lebar jendela
    yang dapat diatur
  * tab GNUplot: kontrol zoom X / zoom Y / geser (slider, kotak t awal-akhir, roda
    mouse, seret mouse, tombol "Fokus gangguan" dan "Reset zoom")

Cara pakai:
    1. Simpan kode model sebagai  conveyor_model.py  (satu folder dengan file ini)
    2. pip install numpy scipy matplotlib   (dan install gnuplot)
    3. python conveyor_gui_v2.py
"""
from __future__ import annotations

import csv
import math
import os
import queue
import shutil
import subprocess
import tempfile
import threading
import traceback
from dataclasses import replace
from pathlib import Path
import tkinter as tk
from tkinter import filedialog, font as tkfont, messagebox, ttk

import numpy as np
import matplotlib

matplotlib.use("TkAgg")
from matplotlib import patheffects  # noqa: F401  (disiapkan bila ingin efek tambahan)
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
from matplotlib.figure import Figure
from scipy.ndimage import gaussian_filter1d, maximum_filter1d, minimum_filter1d
from simscape_gui_bridge import run_simscape_job
from conveyor_3d_view import Conveyor3DView

try:
    from conveyor_model import CONFIGS, SCENARIOS, Params, metrics, simulate
except ImportError as exc:  # pragma: no cover
    _r = tk.Tk()
    _r.withdraw()
    messagebox.showerror(
        "Model tidak ditemukan",
        "Tidak dapat mengimpor 'conveyor_model.py'.\n"
        "Simpan kode model sebagai conveyor_model.py di folder yang sama "
        f"dengan file ini.\n\nDetail: {exc}",
    )
    raise SystemExit(1)


# --------------------------------------------------------------------------
# Tema
# --------------------------------------------------------------------------
THEME = dict(
    bg="#0b0e1c", panel="#131830", panel2="#1b2142", edge="#2a3260",
    fg="#e8ebff", muted="#8b93bd", accent="#7c5cff", accent_hi="#9479ff",
    accent2="#22d3ee", grid="#2a3158", good="#4ade80", warn="#fbbf24",
)
CFG_COLORS = {"A": "#ff5d73", "B": "#38bdf8", "C": "#4ade80"}

matplotlib.rcParams.update({
    "figure.facecolor": THEME["bg"], "savefig.facecolor": THEME["bg"],
    "axes.facecolor": THEME["panel"], "axes.edgecolor": THEME["edge"],
    "axes.labelcolor": THEME["muted"], "axes.titlecolor": THEME["fg"],
    "axes.spines.top": False, "axes.spines.right": False,
    "text.color": THEME["fg"], "xtick.color": THEME["muted"], "ytick.color": THEME["muted"],
    "grid.color": THEME["grid"], "legend.facecolor": THEME["panel2"],
    "legend.edgecolor": THEME["edge"], "legend.labelcolor": THEME["fg"],
})


def apply_theme(root: tk.Tk):
    """Pasang tema gelap ttk. Mengembalikan (font_ui, font_mono)."""
    th = THEME
    fams = set(tkfont.families(root))
    ui = next((f for f in ("Segoe UI", "Inter", "SF Pro Text", "Helvetica Neue",
                           "Ubuntu", "DejaVu Sans") if f in fams), None)
    mono = next((f for f in ("Cascadia Mono", "Consolas", "Menlo", "DejaVu Sans Mono",
                             "Courier New") if f in fams), "Courier")
    for name in ("TkDefaultFont", "TkTextFont", "TkMenuFont", "TkHeadingFont"):
        f = tkfont.nametofont(name)
        f.configure(size=10)
        if ui:
            f.configure(family=ui)
    ui = ui or tkfont.nametofont("TkDefaultFont").actual("family")

    root.configure(bg=th["bg"])
    root.option_add("*TCombobox*Listbox.background", th["panel2"])
    root.option_add("*TCombobox*Listbox.foreground", th["fg"])
    root.option_add("*TCombobox*Listbox.selectBackground", th["accent"])
    root.option_add("*TCombobox*Listbox.selectForeground", "#ffffff")
    root.option_add("*TCombobox*Listbox.borderWidth", 0)

    st = ttk.Style(root)
    st.theme_use("clam")
    st.configure(".", background=th["bg"], foreground=th["fg"], fieldbackground=th["panel2"],
                 bordercolor=th["edge"], lightcolor=th["panel"], darkcolor=th["panel"],
                 troughcolor=th["panel"], focuscolor=th["accent"], insertcolor=th["fg"])
    st.configure("TFrame", background=th["bg"])
    st.configure("TLabel", background=th["bg"], foreground=th["fg"])
    st.configure("Muted.TLabel", foreground=th["muted"])
    st.configure("Value.TLabel", foreground=th["accent2"], font=(ui, 10, "bold"))
    st.configure("TLabelframe", background=th["bg"], bordercolor=th["edge"], relief="solid")
    st.configure("TLabelframe.Label", background=th["bg"], foreground=th["accent2"],
                 font=(ui, 10, "bold"))

    st.configure("TButton", background=th["panel2"], foreground=th["fg"], bordercolor=th["edge"],
                 padding=(10, 5), relief="flat", focusthickness=0)
    st.map("TButton", background=[("active", th["edge"]), ("disabled", th["panel"])],
           foreground=[("disabled", th["muted"])])
    st.configure("Accent.TButton", background=th["accent"], foreground="#ffffff",
                 font=(ui, 10, "bold"), padding=(12, 8), bordercolor=th["accent"])
    st.map("Accent.TButton", background=[("active", th["accent_hi"]), ("disabled", "#3b3470")],
           foreground=[("disabled", "#9a94c8")])

    st.configure("TEntry", fieldbackground=th["panel2"], foreground=th["fg"],
                 insertcolor=th["fg"], bordercolor=th["edge"], padding=4)
    st.map("TEntry", bordercolor=[("focus", th["accent"])])
    st.configure("TCombobox", fieldbackground=th["panel2"], background=th["panel2"],
                 foreground=th["fg"], arrowcolor=th["fg"], bordercolor=th["edge"],
                 selectbackground=th["panel2"], selectforeground=th["fg"], padding=4)
    st.map("TCombobox", fieldbackground=[("readonly", th["panel2"])],
           foreground=[("readonly", th["fg"])],
           selectbackground=[("readonly", th["panel2"])],
           selectforeground=[("readonly", th["fg"])],
           bordercolor=[("focus", th["accent"])])
    st.configure("TCheckbutton", background=th["bg"], foreground=th["fg"],
                 indicatorcolor=th["panel2"], indicatormargin=4)
    st.map("TCheckbutton", indicatorcolor=[("selected", th["accent"])],
           background=[("active", th["bg"])])

    st.configure("TNotebook", background=th["bg"], borderwidth=0, tabmargins=(2, 6, 2, 0))
    st.configure("TNotebook.Tab", background=th["panel"], foreground=th["muted"],
                 padding=(16, 8), borderwidth=0, font=(ui, 10))
    st.map("TNotebook.Tab", background=[("selected", th["panel2"]), ("active", th["edge"])],
           foreground=[("selected", th["fg"])])

    st.configure("Treeview", background=th["panel"], fieldbackground=th["panel"],
                 foreground=th["fg"], rowheight=30, borderwidth=0)
    st.map("Treeview", background=[("selected", th["accent"])],
           foreground=[("selected", "#ffffff")])
    st.configure("Treeview.Heading", background=th["panel2"], foreground=th["accent2"],
                 relief="flat", font=(ui, 10, "bold"), padding=6)
    st.map("Treeview.Heading", background=[("active", th["edge"])])

    for o in ("Vertical", "Horizontal"):
        st.configure(f"{o}.TScrollbar", background=th["panel2"], troughcolor=th["bg"],
                     bordercolor=th["bg"], arrowcolor=th["muted"], relief="flat")
        st.map(f"{o}.TScrollbar", background=[("active", th["edge"])])
    st.configure("Horizontal.TProgressbar", troughcolor=th["panel"], background=th["accent2"],
                 bordercolor=th["panel"], lightcolor=th["accent2"], darkcolor=th["accent2"])
    st.configure("Horizontal.TScale", background=th["bg"], troughcolor=th["panel2"],
                 bordercolor=th["edge"], lightcolor=th["accent"], darkcolor=th["accent"])
    st.map("Horizontal.TScale", background=[("active", th["accent_hi"])])
    return ui, mono


def _mix(c1: str, c2: str, f: float) -> str:
    a = [int(c1[i:i + 2], 16) for i in (1, 3, 5)]
    b = [int(c2[i:i + 2], 16) for i in (1, 3, 5)]
    return "#" + "".join(f"{int(x + (y - x) * f):02x}" for x, y in zip(a, b))


class Header(tk.Canvas):
    """Banner gradien dengan gelombang sinus beranimasi (lebih cepat saat simulasi berjalan)."""

    WAVES = [(14, 0.030, "#7c5cff", 1.0), (10, 0.046, "#22d3ee", -1.4), (7, 0.071, "#f472b6", 2.1)]

    def __init__(self, parent, title, subtitle, ui_font):
        super().__init__(parent, height=70, highlightthickness=0, bg=THEME["bg"])
        self.title_txt, self.sub_txt, self.ui = title, subtitle, ui_font
        self.phase, self.busy, self._lines = 0.0, False, []
        self.bind("<Configure>", self._layout)
        self._tick()

    def _layout(self, _ev=None):
        w, h = self.winfo_width(), self.winfo_height()
        self.delete("all")
        self._lines = []
        stops = ("#2a1b6e", "#10304a", THEME["bg"])
        for x in range(0, w, 4):
            f = x / max(w, 1) * 2
            c = _mix(stops[0], stops[1], f) if f < 1 else _mix(stops[1], stops[2], f - 1)
            self.create_rectangle(x, 0, x + 4, h, fill=c, outline=c)
        self.create_line(0, h - 1, w, h - 1, fill=THEME["accent"], width=2)
        self.create_text(22, 24, anchor="w", text=self.title_txt, fill="#ffffff",
                         font=(self.ui, 16, "bold"))
        self.create_text(22, 48, anchor="w", text=self.sub_txt, fill=THEME["muted"],
                         font=(self.ui, 9))
        for _amp, _fr, col, _off in self.WAVES:
            self._lines.append(self.create_line(0, 0, 0, 0, fill=col, width=2, smooth=True))

    def _tick(self):
        try:
            w, h = self.winfo_width(), self.winfo_height()
            if self._lines and w > 200:
                x0 = int(w * 0.50)
                self.phase += 0.16 if self.busy else 0.05
                gain = 1.5 if self.busy else 1.0
                for line, (amp, fr, _c, off) in zip(self._lines, self.WAVES):
                    pts = []
                    for x in range(x0, w, 8):
                        env = math.sin(math.pi * (x - x0) / (w - x0))
                        y = h / 2 + gain * amp * env * math.sin(x * fr + self.phase * off)
                        pts += [x, y]
                    self.coords(line, *pts)
            self.after(40, self._tick)
        except tk.TclError:
            pass


# --------------------------------------------------------------------------
# Penghalusan dan envelope
# --------------------------------------------------------------------------
def _odd_window(t, win_s, n):
    dt = float(np.median(np.diff(t))) if len(t) > 1 else 1.0
    w = max(3, int(round(win_s / max(dt, 1e-12))))
    if w % 2 == 0:
        w += 1
    cap = n if n % 2 else n - 1
    return max(1, min(w, cap))


def smooth_curve(t, y, win_s):
    """Penghalusan Gaussian (tanpa ringing pada loncatan beban)."""
    y = np.asarray(y, float)
    if len(y) < 5 or win_s <= 0:
        return y.copy()
    sigma = _odd_window(t, win_s, len(y)) / 4.0
    if sigma < 0.5:
        return y.copy()
    return gaussian_filter1d(y, sigma, mode="nearest")


def envelope(t, y, win_s):
    """Envelope atas/bawah: filter maks/min bergulir lalu dihaluskan."""
    y = np.asarray(y, float)
    if len(y) < 5 or win_s <= 0:
        return y.copy(), y.copy()
    w = _odd_window(t, win_s, len(y))
    hi = gaussian_filter1d(maximum_filter1d(y, size=w, mode="nearest"), w / 4.0, mode="nearest")
    lo = gaussian_filter1d(minimum_filter1d(y, size=w, mode="nearest"), w / 4.0, mode="nearest")
    return np.maximum(hi, y), np.minimum(lo, y)


# --------------------------------------------------------------------------
# Definisi parameter yang dapat diubah dari GUI: (atribut, label, jenis)
# --------------------------------------------------------------------------
PARAM_GROUPS = [
    ("Motor induksi", [
        ("Jm", "Inersia rotor Jm (kg·m²)", float),
        ("Bm", "Gesekan viskos Bm", float),
        ("psi_r_nom", "Fluks rotor nominal (Wb)", float),
        ("tau_i", "Konst. waktu loop arus (s)", float),
        ("T_motor_max_pu", "Batas torsi VFD (pu)", float),
    ]),
    ("Gearbox planet", [
        ("eta1", "Efisiensi tingkat 1", float),
        ("eta2", "Efisiensi tingkat 2", float),
        ("k_gb", "Kekakuan torsional (Nm/rad)", float),
        ("zeta_gb", "Rasio redaman gearbox", float),
        ("Jc", "Inersia carrier Jc (kg·m²)", float),
        ("k_mesh0", "Kekakuan meshing (N/m)", float),
        ("mesh_var", "Variasi kekakuan meshing", float),
        ("plan_err", "Kesalahan posisi e_j (m) [3 nilai]", tuple),
    ]),
    ("Torque limiter", [
        ("Tlim_pu", "Batas torsi (pu)", float),
        ("k_tl", "Kekakuan k_tl (Nm/rad)", float),
        ("c_tl", "Redaman c_tl (Nm·s/rad)", float),
    ]),
    ("Sproket & rantai", [
        ("Js", "Inersia sproket Js (kg·m²)", float),
        ("L", "Panjang konveyor L (m)", float),
        ("m_chain_per_m", "Massa rantai (kg/m)", float),
        ("EA", "Kekakuan aksial EA (N)", float),
        ("zeta_ch", "Rasio redaman rantai", float),
        ("F_pre", "Pra-tegangan (N)", float),
    ]),
    ("Beban material", [
        ("mdot", "Laju aliran material (kg/s)", float),
        ("mu_eff", "Koef. hambatan efektif μ", float),
        ("mu_static_gain", "Tambahan hambatan statis", float),
        ("alpha", "Sudut lintasan α (rad)", float),
    ]),
    ("Pengendali", [
        ("w_ref", "Referensi kecepatan (rad/s)", float),
        ("ramp_time", "Waktu ramp start (s)", float),
        ("tau_d", "Filter derivatif τd (s)", float),
        ("Kaw", "Gain anti-windup", float),
        ("Kp_tab", "Kp tabel (ρ=0, 0.5, 1)", tuple),
        ("Ki_tab", "Ki tabel (ρ=0, 0.5, 1)", tuple),
        ("Kd_tab", "Kd tabel (ρ=0, 0.5, 1)", tuple),
        ("w1", "Bobot w1 (error)", float),
        ("w2", "Bobot w2 (torsi beban)", float),
        ("w3", "Bobot w3 (tegangan rantai)", float),
        ("e_max", "e_max (rad/s)", float),
        ("tau_est", "Filter estimasi τ_est (s)", float),
    ]),
]

# Definisi grafik: (judul tab, jumlah kolom, [(judul, sumbu-y, kunci, skala)])
PLOT_TABS = [
    ("Torsi", 1, [
        ("Torsi elektromagnetik motor", "Te (Nm)", "Te", 1.0),
        ("Torsi gearbox sisi keluaran", "T_gb (Nm)", "T_gb", 1.0),
        ("Torsi diteruskan torque limiter", "T_tl (Nm)", "T_tl", 1.0),
    ]),
    ("Kecepatan", 1, [
        ("Kecepatan motor", "ω_m (rad/s)", "w_m", 1.0),
        ("Penyimpangan kecepatan", "e_ω (rad/s)", "e_w", 1.0),
        ("Slip relatif torque limiter", "ω_c − ω_s (rad/s)", "slip_rel", 1.0),
    ]),
    ("Rantai", 1, [
        ("Tegangan rantai maksimum", "F (kN)", "F_chain_max", 1e-3),
        ("Tegangan rantai di sproket (seg. 1)", "F (kN)", "F_chain_1", 1e-3),
        ("Kecepatan linear rantai", "v_c (m/s)", "v_chain", 1.0),
    ]),
    ("Beban Planet", 2, [
        ("Faktor distribusi beban Kγ", "Kγ", "Kgamma", 1.0),
        ("Gaya kontak planet 1", "F1 (N)", "F1", 1.0),
        ("Gaya kontak planet 2", "F2 (N)", "F2", 1.0),
        ("Gaya kontak planet 3", "F3 (N)", "F3", 1.0),
    ]),
    ("Adaptif & Energi", 2, [
        ("Indikator kondisi operasi ρ", "ρ", "rho", 1.0),
        ("Energi mekanis motor", "E (MJ)", "E_mech", 1e-6),
        ("Energi listrik", "E (MJ)", "E_elec", 1e-6),
        ("Energi disipasi slip limiter", "E (kJ)", "E_slip", 1e-3),
    ]),
]

METRIC_ROWS = [
    ("T_peak_gb_Nm", "Torsi puncak gearbox (Nm)"),
    ("T_peak_gb_pu", "Torsi puncak gearbox (pu torsi keluaran nominal)"),
    ("Te_peak_Nm", "Torsi puncak motor (Nm)"),
    ("F_chain_max_kN", "Tegangan rantai maksimum (kN)"),
    ("dev_speed_max_rad_s", "Penyimpangan kecepatan maks. (rad/s)"),
    ("dev_speed_rms_rad_s", "Penyimpangan kecepatan RMS (rad/s)"),
    ("K_gamma_max", "Kγ maksimum"),
    ("K_gamma_mean", "Kγ rata-rata"),
    ("t_recovery_s", "Waktu pemulihan (s)"),
    ("E_mech_MJ", "Energi mekanis (MJ)"),
    ("E_elec_MJ", "Energi listrik (MJ)"),
    ("E_slip_kJ", "Energi slip limiter (kJ)"),
]


# --------------------------------------------------------------------------
# Tab grafik (matplotlib)
# --------------------------------------------------------------------------
class PlotTab:
    def __init__(self, parent, title, ncols, panels):
        self.title, self.ncols, self.panels = title, ncols, panels
        self.fig = Figure(figsize=(8, 6), dpi=100, constrained_layout=True)
        self.canvas = FigureCanvasTkAgg(self.fig, master=parent)
        self.canvas.get_tk_widget().configure(bg=THEME["bg"], highlightthickness=0)
        self.toolbar = NavigationToolbar2Tk(self.canvas, parent)
        self._style_toolbar()
        self.toolbar.update()
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        self.draw_empty()

    def _style_toolbar(self):
        bg = THEME["panel"]
        for w in [self.toolbar, *self.toolbar.winfo_children()]:
            try:
                w.configure(background=bg)
            except tk.TclError:
                pass
            try:
                w.configure(foreground=THEME["muted"])
            except tk.TclError:
                pass

    def draw_empty(self):
        self.fig.clear()
        ax = self.fig.add_subplot(111)
        ax.text(0.5, 0.5, "✦  Jalankan simulasi untuk menampilkan grafik  ✦",
                ha="center", va="center", transform=ax.transAxes,
                color=THEME["muted"], fontsize=13)
        ax.set_axis_off()
        self.canvas.draw_idle()

    def draw(self, results, sc):
        self.fig.clear()
        n = len(self.panels)
        nrows = math.ceil(n / self.ncols)
        t_dist = sc.get("t_dist", 0.0)
        for i, (ttl, ylab, key, scale) in enumerate(self.panels):
            ax = self.fig.add_subplot(nrows, self.ncols, i + 1)
            ref_done = False
            for cfg_key, out, _m in results:
                col = CFG_COLORS.get(cfg_key)
                t, y = out["t"], np.asarray(out[key]) * scale
                ax.plot(t, y, color=col, lw=6, alpha=0.08, solid_capstyle="round")   # glow
                ax.plot(t, y, color=col, lw=3, alpha=0.14, solid_capstyle="round")
                ax.plot(t, y, color=col, lw=1.4, label=CONFIGS[cfg_key]["label"])
                if key == "w_m" and not ref_done:
                    ax.plot(t, out["w_ref"], color=THEME["fg"], ls="--", lw=0.9,
                            alpha=0.8, label="ω_ref")
                    ref_done = True
            if t_dist > 0:
                ax.axvline(t_dist, color=THEME["warn"], ls=":", lw=1.1, alpha=0.8)
            ax.set_title(ttl, fontsize=10, loc="left", fontweight="bold")
            ax.set_ylabel(ylab, fontsize=8)
            ax.tick_params(labelsize=8)
            ax.grid(True, alpha=0.5, lw=0.6)
            if i >= n - self.ncols:
                ax.set_xlabel("t (s)", fontsize=8)
            if i == 0:
                ax.legend(fontsize=7, loc="best", framealpha=0.85)
        self.canvas.draw_idle()


# --------------------------------------------------------------------------
# Tab GNUplot
# --------------------------------------------------------------------------
def _argb(hex_rgb: str, alpha_transparent: int) -> str:
    """Warna gnuplot '#AARRGGBB' (AA=00 buram, FF transparan penuh)."""
    return f"#{alpha_transparent:02x}{hex_rgb[1:]}"


class GnuplotTab:
    """GNUplot tidak bisa menggambar langsung ke widget Tk, jadi gnuplot dijalankan
    lewat subprocess, merender PNG sesuai ukuran panel, lalu PNG ditampilkan.
    Zoom, penghalusan, dan envelope dihitung di Python lalu dituangkan ke skrip."""

    MODES = {
        "Mentah": (True, False, False),
        "Mentah + halus": (True, True, False),
        "Halus saja": (False, True, False),
        "Mentah + envelope": (True, False, True),
        "Halus + envelope": (False, True, True),
    }
    ZX_MAX, ZY_MAX = 40.0, 20.0

    def __init__(self, parent):
        self.tmp = tempfile.TemporaryDirectory(prefix="conveyor_gp_")
        self.exe = shutil.which("gnuplot")
        self.results = None
        self.sc = None
        self._img = None
        self._after = None
        self._last_size = (0, 0)
        self._sync = False
        self._drag = None
        self.zx, self.zy, self.pan, self._T_prev = 1.0, 1.0, 0.0, None

        # ---------------- baris 1: grup, tampilan, aksi
        bar = ttk.Frame(parent)
        bar.pack(fill=tk.X, padx=6, pady=(6, 2))
        ttk.Label(bar, text="Grup").pack(side=tk.LEFT)
        self.group_cb = ttk.Combobox(bar, values=[t for t, _, _ in PLOT_TABS],
                                     state="readonly", width=15)
        self.group_cb.current(0)
        self.group_cb.pack(side=tk.LEFT, padx=(4, 10))
        self.group_cb.bind("<<ComboboxSelected>>", lambda e: self.render())
        ttk.Label(bar, text="Tampilan").pack(side=tk.LEFT)
        self.mode_cb = ttk.Combobox(bar, values=list(self.MODES), state="readonly", width=18)
        self.mode_cb.current(1)
        self.mode_cb.pack(side=tk.LEFT, padx=(4, 10))
        self.mode_cb.bind("<<ComboboxSelected>>", lambda e: self.render())
        ttk.Button(bar, text="⟳ Render", command=self.render).pack(side=tk.LEFT, padx=2)
        ttk.Button(bar, text="Simpan PNG…", command=self.save_png).pack(side=tk.LEFT, padx=2)
        ttk.Button(bar, text="Ekspor .plt + data…", command=self.export_script).pack(side=tk.LEFT, padx=2)
        ttk.Button(bar, text="Pilih gnuplot…", command=self.pick_exe).pack(side=tk.LEFT, padx=2)
        self.msg = ttk.Label(bar, style="Muted.TLabel")
        self.msg.pack(side=tk.LEFT, padx=8)

        # ---------------- baris 2-4: kontrol halus / envelope / zoom
        ctl = ttk.LabelFrame(parent, text="Penghalusan, envelope & zoom")
        ctl.pack(fill=tk.X, padx=6, pady=4)
        for c in (1, 4, 7):
            ctl.columnconfigure(c, weight=1)

        self.win_var = tk.DoubleVar(value=0.20)
        self.zx_var = tk.DoubleVar(value=0.0)
        self.zy_var = tk.DoubleVar(value=0.0)
        self.pan_var = tk.DoubleVar(value=0.0)
        self.win_lbl, self.zx_lbl, self.zy_lbl = (tk.StringVar() for _ in range(3))
        self.t0_var, self.t1_var = tk.StringVar(), tk.StringVar()

        def scale(col, row, label, var, lo, hi, cmd, lbl):
            ttk.Label(ctl, text=label).grid(row=row, column=col, sticky="w", padx=(8, 4), pady=3)
            ttk.Scale(ctl, from_=lo, to=hi, variable=var, command=cmd).grid(
                row=row, column=col + 1, sticky="ew", padx=2)
            ttk.Label(ctl, textvariable=lbl, style="Value.TLabel", width=7).grid(
                row=row, column=col + 2, sticky="w", padx=(2, 8))

        scale(0, 0, "Jendela halus/envelope", self.win_var, 0.02, 2.0, self._on_win, self.win_lbl)
        scale(0, 1, "Zoom X", self.zx_var, 0, 100, self._on_zx, self.zx_lbl)
        scale(3, 1, "Geser", self.pan_var, 0, 1, self._on_pan, tk.StringVar())
        scale(6, 1, "Zoom Y", self.zy_var, 0, 100, self._on_zy, self.zy_lbl)

        row = ttk.Frame(ctl)
        row.grid(row=2, column=0, columnspan=9, sticky="ew", padx=6, pady=(2, 6))
        ttk.Label(row, text="t awal").pack(side=tk.LEFT)
        ttk.Entry(row, textvariable=self.t0_var, width=8).pack(side=tk.LEFT, padx=(4, 8))
        ttk.Label(row, text="t akhir").pack(side=tk.LEFT)
        ttk.Entry(row, textvariable=self.t1_var, width=8).pack(side=tk.LEFT, padx=(4, 8))
        ttk.Button(row, text="Terapkan", command=self.apply_range).pack(side=tk.LEFT, padx=2)
        ttk.Button(row, text="Fokus gangguan", command=self.focus_dist).pack(side=tk.LEFT, padx=2)
        ttk.Button(row, text="Reset zoom", command=self.reset_zoom).pack(side=tk.LEFT, padx=2)
        ttk.Label(row, style="Muted.TLabel",
                  text="roda mouse = zoom X · Ctrl+roda = zoom Y · seret = geser · klik ganda = reset"
                  ).pack(side=tk.LEFT, padx=12)
        for e in row.winfo_children():
            if isinstance(e, ttk.Entry):
                e.bind("<Return>", lambda _e: self.apply_range())

        # ---------------- area gambar
        self.holder = tk.Frame(parent, bg=THEME["bg"])
        self.holder.pack(fill=tk.BOTH, expand=True)
        self.label = tk.Label(self.holder, anchor="nw", bg=THEME["bg"], fg=THEME["muted"],
                              font=("TkDefaultFont", 12), justify="left", cursor="crosshair")
        self.label.place(x=0, y=0)
        self.holder.bind("<Configure>", self._on_resize)
        self.label.bind("<MouseWheel>", self._on_wheel)
        self.label.bind("<Button-4>", self._on_wheel)
        self.label.bind("<Button-5>", self._on_wheel)
        self.label.bind("<ButtonPress-1>", self._drag_start)
        self.label.bind("<B1-Motion>", self._drag_move)
        self.label.bind("<Double-Button-1>", lambda e: self.reset_zoom())
        self._update_labels()
        self._refresh_msg()

    # ------------------------------------------------------------- util umum
    def _refresh_msg(self):
        if self.exe:
            self.msg.config(text=f"gnuplot: {self.exe}")
        else:
            self.msg.config(text="gnuplot tidak ditemukan di PATH – install gnuplot "
                                 "atau klik 'Pilih gnuplot…'")

    def pick_exe(self):
        path = filedialog.askopenfilename(title="Pilih executable gnuplot")
        if path:
            self.exe = path
            self._refresh_msg()
            self.render()

    def _on_resize(self, ev):
        lw, lh = self._last_size
        if abs(ev.width - lw) < 8 and abs(ev.height - lh) < 8:
            return
        self._last_size = (ev.width, ev.height)
        self._schedule(300)

    def _schedule(self, delay=120):
        if self._after:
            self.holder.after_cancel(self._after)
        self._after = self.holder.after(delay, self.render)

    def set_results(self, results, sc):
        self.results, self.sc = results, sc
        T = self._T()
        if self._T_prev is None or abs(T - self._T_prev) > 1e-6:
            self.zx, self.zy, self.pan = 1.0, 1.0, 0.0
        self._T_prev = T
        self._sync_ui()
        self.render()

    def _group(self):
        return self.group_cb.current(), *PLOT_TABS[self.group_cb.current()][1:]

    # ------------------------------------------------------------ zoom state
    def _T(self):
        if not self.results:
            return 1.0
        return float(np.asarray(self.results[0][1]["t"])[-1])

    def _view(self):
        T = self._T()
        width = T / self.zx
        t0 = self.pan * (T - width)
        return t0, t0 + width

    def _set_view(self, t0, t1):
        T = self._T()
        width = min(max(t1 - t0, T / self.ZX_MAX), T)
        self.zx = T / width
        t0 = min(max(t0, 0.0), T - width)
        self.pan = t0 / (T - width) if T - width > 1e-12 else 0.0

    def _update_labels(self):
        self.win_lbl.set(f"{self.win_var.get():.2f} s")
        self.zx_lbl.set(f"×{self.zx:.1f}")
        self.zy_lbl.set(f"×{self.zy:.1f}")
        t0, t1 = self._view()
        self.t0_var.set(f"{t0:.3f}")
        self.t1_var.set(f"{t1:.3f}")

    def _sync_ui(self):
        self._sync = True
        try:
            self.zx_var.set(100 * math.log(self.zx) / math.log(self.ZX_MAX))
            self.zy_var.set(100 * math.log(self.zy) / math.log(self.ZY_MAX))
            self.pan_var.set(self.pan)
            self._update_labels()
        finally:
            self._sync = False

    # kontrol
    def _on_win(self, _v):
        self.win_lbl.set(f"{self.win_var.get():.2f} s")
        if not self._sync:
            self._schedule()

    def _on_zx(self, v):
        if self._sync or not self.results:
            return
        t0, t1 = self._view()
        c = (t0 + t1) / 2
        T = self._T()
        self.zx = self.ZX_MAX ** (float(v) / 100)
        w = T / self.zx
        self._set_view(c - w / 2, c + w / 2)
        self._sync_ui()
        self._schedule()

    def _on_zy(self, v):
        if self._sync:
            return
        self.zy = self.ZY_MAX ** (float(v) / 100)
        self._update_labels()
        self._schedule()

    def _on_pan(self, v):
        if self._sync or not self.results:
            return
        self.pan = float(v)
        self._update_labels()
        self._schedule()

    def apply_range(self):
        if not self.results:
            return
        try:
            t0, t1 = float(self.t0_var.get()), float(self.t1_var.get())
        except ValueError:
            messagebox.showerror("Zoom", "t awal / t akhir harus berupa angka.")
            return
        if t1 <= t0:
            messagebox.showerror("Zoom", "t akhir harus lebih besar dari t awal.")
            return
        self._set_view(t0, t1)
        self._sync_ui()
        self.render()

    def reset_zoom(self):
        self.zx, self.zy, self.pan = 1.0, 1.0, 0.0
        self._sync_ui()
        if self.results:
            self.render()

    def focus_dist(self):
        if not self.results:
            return
        T = self._T()
        td = self.sc.get("t_dist", 0.0)
        width = max(T / 8, 0.5)
        t0 = td - 0.25 * width if td > 0 else 0.0
        self._set_view(t0, t0 + width)
        self._sync_ui()
        self.render()

    def _on_wheel(self, ev):
        if not self.results:
            return
        up = ev.num == 4 or getattr(ev, "delta", 0) > 0
        f = 1.25 if up else 1 / 1.25
        if ev.state & 0x4:                      # Ctrl -> zoom Y
            self.zy = min(max(self.zy * f, 1.0), self.ZY_MAX)
        else:
            t0, t1 = self._view()
            wd = max(self.label.winfo_width(), 1)
            frac = min(max((ev.x / wd - 0.09) / 0.89, 0.0), 1.0)   # perkiraan area plot
            ta = t0 + frac * (t1 - t0)
            T = self._T()
            self.zx = min(max(self.zx * f, 1.0), self.ZX_MAX)
            w = T / self.zx
            self._set_view(ta - frac * w, ta - frac * w + w)
        self._sync_ui()
        self._schedule()

    def _drag_start(self, ev):
        self._drag = (ev.x, self._view()[0]) if self.results else None

    def _drag_move(self, ev):
        if not self._drag or self.zx <= 1.0001:
            return
        x0, t_start = self._drag
        t0, t1 = self._view()
        wd = max(self.label.winfo_width(), 1)
        dt = -(ev.x - x0) / (0.89 * wd) * (t1 - t0)
        self._set_view(t_start + dt, t_start + dt + (t1 - t0))
        self._sync_ui()
        self._schedule(150)

    # --------------------------------------------------------- data + skrip
    def _prepare(self, panels, directory, prefix=""):
        raw_on, sm_on, env_on = self.MODES[self.mode_cb.get()]
        win = float(self.win_var.get())
        t0, t1 = self._view()
        agg = {key: [np.inf, -np.inf] for _, _, key, _ in panels}
        files = {}
        for k, out, _ in self.results:
            t = np.asarray(out["t"])
            vis = (t >= t0 - 1e-9) & (t <= t1 + 1e-9)
            if not vis.any():
                vis = np.ones_like(t, bool)
            cols, idx = [t], {}
            for _, _, key, scale in panels:
                y = np.asarray(out[key]) * scale
                sm = smooth_curve(t, y, win)
                hi, lo = envelope(t, y, win)
                base = len(cols) + 1
                idx[key] = (base, base + 1, base + 2, base + 3)
                cols += [y, sm, hi, lo]
                used = []
                if raw_on:
                    used.append(y)
                if sm_on:
                    used.append(sm)
                if env_on:
                    used += [hi, lo]
                if key == "w_m":
                    idx["w_ref"] = len(cols) + 1
                    cols.append(np.asarray(out["w_ref"]))
                    used.append(np.asarray(out["w_ref"]))
                for a in used:
                    agg[key][0] = min(agg[key][0], float(np.nanmin(a[vis])))
                    agg[key][1] = max(agg[key][1], float(np.nanmax(a[vis])))
            path = Path(directory) / f"{prefix}{k}.dat"
            np.savetxt(path, np.column_stack(cols), header=f"konfigurasi {k}", comments="# ")
            files[k] = (path.as_posix(), idx)
        ranges = []
        for _, _, key, _ in panels:
            lo, hi = agg[key]
            span = hi - lo
            if not np.isfinite(span) or span < 1e-12 * max(1.0, abs(hi)):
                span = max(abs(hi) * 0.1, 1e-6)
            center, half = (lo + hi) / 2, (span / 2 + 0.08 * span) / self.zy
            ranges.append((center - half, center + half))
        return files, ranges, (t0, t1)

    def _script(self, panels, ncols, files, ranges, view, png, term):
        raw_on, sm_on, env_on = self.MODES[self.mode_cb.get()]
        th = THEME
        n = len(panels)
        nrows = math.ceil(n / ncols)
        t_dist = self.sc.get("t_dist", 0.0)
        first = self.results[0][0]
        L = ["set encoding utf8", f"set terminal {term}", f'set output "{png}"',
             f'set border lc rgb "{th["edge"]}"',
             f'set grid lc rgb "{th["grid"]}" lw 1',
             f'set xtics textcolor rgb "{th["muted"]}"',
             f'set ytics textcolor rgb "{th["muted"]}"',
             'set format y "%.4g"', "set lmargin 11", "set rmargin 3",
             f"set xrange [{view[0]:.6g}:{view[1]:.6g}]",
             f"set multiplot layout {nrows},{ncols}"]
        for i, (ttl, ylab, key, _scale) in enumerate(panels):
            L.append(f'set title "{ttl}" textcolor rgb "{th["fg"]}" font ",11"')
            L.append(f'set ylabel "{ylab}" textcolor rgb "{th["muted"]}"')
            L.append(f'set xlabel "t (s)" textcolor rgb "{th["muted"]}"' if i >= n - ncols
                     else "unset xlabel")
            L.append(f"set yrange [{ranges[i][0]:.6g}:{ranges[i][1]:.6g}]")
            if t_dist > 0 and view[0] <= t_dist <= view[1]:
                L.append(f"set arrow 1 from {t_dist},graph 0 to {t_dist},graph 1 "
                         f'nohead dashtype 3 lc rgb "{th["warn"]}"')
            else:
                L.append("unset arrow")
            L.append(f'set key top right textcolor rgb "{th["fg"]}" nobox' if i == 0 else "unset key")
            parts = []
            for k, _, _ in self.results:
                path, idx = files[k]
                c_raw, c_sm, c_hi, c_lo = idx[key]
                col, label = CFG_COLORS[k], CONFIGS[k]["label"]
                if env_on:
                    parts.append(f'"{path}" using 1:{c_hi}:{c_lo} with filledcurves '
                                 f'fillstyle transparent solid 0.14 noborder lc rgb "{col}" notitle')
                    for c in (c_hi, c_lo):
                        parts.append(f'"{path}" using 1:{c} with lines lw 0.9 dashtype 3 '
                                     f'lc rgb "{col}" notitle')
                if raw_on:
                    colr = _argb(col, 0x90) if sm_on else col
                    ttl_s = "notitle" if sm_on else f'title "{label}"'
                    if not sm_on:
                        parts.append(f'"{path}" using 1:{c_raw} with lines lw 7 '
                                     f'lc rgb "{_argb(col, 0xE6)}" notitle')   # glow
                    parts.append(f'"{path}" using 1:{c_raw} with lines lw {1.0 if sm_on else 1.8} '
                                 f'lc rgb "{colr}" {ttl_s}')
                if sm_on:
                    parts.append(f'"{path}" using 1:{c_sm} with lines lw 8 '
                                 f'lc rgb "{_argb(col, 0xE6)}" notitle')       # glow
                    parts.append(f'"{path}" using 1:{c_sm} with lines lw 2.6 '
                                 f'lc rgb "{col}" title "{label}"')
            if key == "w_m":
                path, idx = files[first]
                parts.append(f'"{path}" using 1:{idx["w_ref"]} with lines lw 1 dashtype 2 '
                             f'lc rgb "{th["fg"]}" title "ω_ref"')
            L.append("plot " + ", \\\n     ".join(parts))
        L += ["unset multiplot", "unset output"]
        return "\n".join(L) + "\n"

    def _terms(self, w, h):
        bg = THEME["bg"]
        return (f'pngcairo size {w},{h} noenhanced font "Sans,10" background "{bg}"',
                f'png size {w},{h} noenhanced background "{bg}"')

    def _run(self, panels, ncols, files, ranges, view, png: Path, w, h):
        err = ""
        kw = {"creationflags": subprocess.CREATE_NO_WINDOW} if os.name == "nt" else {}
        for term in self._terms(w, h):
            if png.exists():
                png.unlink()
            script = self._script(panels, ncols, files, ranges, view, png.as_posix(), term)
            try:
                r = subprocess.run([self.exe], input=script.encode("utf-8"),
                                   capture_output=True, timeout=60, **kw)
            except Exception as exc:
                return False, str(exc)
            err = r.stderr.decode("utf-8", "replace").strip()
            if png.exists() and png.stat().st_size > 0 \
                    and "unknown or ambiguous terminal" not in err:
                return True, ""
        return False, err[-300:] or "gnuplot tidak menghasilkan gambar."

    # ----------------------------------------------------------------- aksi
    def render(self):
        self._after = None
        if not self.results or not self.exe:
            return
        w = max(self.holder.winfo_width(), 400)
        h = max(self.holder.winfo_height(), 300)
        gi, ncols, panels = self._group()
        d = Path(self.tmp.name)
        files, ranges, view = self._prepare(panels, d, prefix=f"grup{gi + 1}_")
        ok, err = self._run(panels, ncols, files, ranges, view, d / "plot.png", w, h)
        if not ok:
            self.label.configure(image="", text=f"Gagal merender dengan gnuplot:\n{err}")
            return
        self._img = tk.PhotoImage(file=str(d / "plot.png"))
        self.label.configure(image=self._img, text="")

    def _ready(self):
        if not self.exe:
            messagebox.showinfo("GNUplot", "gnuplot belum ditemukan. Klik 'Pilih gnuplot…'.")
            return False
        if not self.results:
            messagebox.showinfo("GNUplot", "Belum ada hasil simulasi.")
            return False
        return True

    def save_png(self):
        if not self._ready():
            return
        dest = filedialog.asksaveasfilename(defaultextension=".png", filetypes=[("PNG", "*.png")])
        if not dest:
            return
        gi, ncols, panels = self._group()
        d = Path(self.tmp.name)
        files, ranges, view = self._prepare(panels, d, prefix=f"grup{gi + 1}_")
        out = d / "export.png"
        ok, err = self._run(panels, ncols, files, ranges, view, out, 1600, 1000)
        if ok:
            shutil.copy(out, dest)
        else:
            messagebox.showerror("GNUplot", err)

    def export_script(self):
        if not self._ready():
            return
        folder = filedialog.askdirectory(title="Folder tujuan skrip + data")
        if not folder:
            return
        gi, ncols, panels = self._group()
        files, ranges, view = self._prepare(panels, folder, prefix=f"grup{gi + 1}_")
        rel = {k: (Path(p).name, idx) for k, (p, idx) in files.items()}
        script = self._script(panels, ncols, rel, ranges, view, f"grup{gi + 1}.png",
                              self._terms(1400, 1000)[0])
        (Path(folder) / f"grup{gi + 1}.plt").write_text(script, encoding="utf-8")
        messagebox.showinfo("GNUplot", f"Tersimpan di {folder}\nJalankan: gnuplot grup{gi + 1}.plt")


# --------------------------------------------------------------------------
# Aplikasi utama
# --------------------------------------------------------------------------
class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Simulasi Penggerak Konveyor Rantai – Planetary Gear Adaptif")
        self.geometry("1440x880")
        self.minsize(1150, 700)
        self.ui_font, self.mono_font = apply_theme(self)

        self.defaults = Params()
        self.vars: dict[str, tk.StringVar] = {}
        self.queue: queue.Queue = queue.Queue()
        self.last = None   # (P, sc, results)
        self.running = False

        self.header = Header(self, "Simulasi Penggerak Konveyor Rantai",
                             "Motor induksi FOC · Gearbox planet 2 tingkat · Torque limiter · "
                             "Adaptive PID gain scheduling", self.ui_font)
        self.header.pack(side=tk.TOP, fill=tk.X)
        self._build_status()
        self._build_left()
        self._build_right()
        self.reset_params()
        self.on_scenario()
        self.show_info(self.defaults)
        self.bind("<F5>", lambda e: self.run())
        self.bind("<Control-r>", lambda e: self.run())

    # ---------------------------------------------------------------- UI kiri
    def _build_left(self):
        outer = ttk.Frame(self, width=370)
        outer.pack(side=tk.LEFT, fill=tk.Y, padx=(8, 0), pady=8)
        outer.pack_propagate(False)

        ctl = ttk.LabelFrame(outer, text="Simulasi")
        ctl.pack(fill=tk.X)

        ttk.Label(ctl, text="Skenario").grid(row=0, column=0, sticky="w", padx=6, pady=3)
        self.scen_var = tk.StringVar()
        names = [f"{k}. {v['name']}" for k, v in SCENARIOS.items()]
        self.scen_cb = ttk.Combobox(ctl, textvariable=self.scen_var, values=names,
                                    state="readonly", width=32)
        self.scen_cb.current(0)
        self.scen_cb.grid(row=0, column=1, sticky="ew", padx=6, pady=3)
        self.scen_cb.bind("<<ComboboxSelected>>", lambda e: self.on_scenario())

        self.scen_info = ttk.Label(ctl, text="", style="Muted.TLabel", wraplength=340)
        self.scen_info.grid(row=1, column=0, columnspan=2, sticky="w", padx=6)

        cf = ttk.Frame(ctl)
        cf.grid(row=2, column=0, columnspan=2, sticky="w", padx=6, pady=4)
        self.cfg_vars = {}
        for k, c in CONFIGS.items():
            v = tk.BooleanVar(value=True)
            self.cfg_vars[k] = v
            row = ttk.Frame(cf)
            row.pack(anchor="w")
            tk.Label(row, text="●", fg=CFG_COLORS.get(k, THEME["fg"]), bg=THEME["bg"]).pack(side=tk.LEFT)
            ttk.Checkbutton(row, text=c["label"], variable=v).pack(side=tk.LEFT)

        ttk.Label(ctl, text="Langkah keluaran dt (s)").grid(row=3, column=0, sticky="w", padx=6)
        self.dt_var = tk.StringVar(value="0.002")
        ttk.Entry(ctl, textvariable=self.dt_var, width=10).grid(row=3, column=1, sticky="w", padx=6, pady=2)
        ttk.Label(ctl, text="Metode integrasi").grid(row=4, column=0, sticky="w", padx=6)
        self.method_var = tk.StringVar(value="LSODA")
        ttk.Combobox(ctl, textvariable=self.method_var, values=["LSODA", "Radau", "BDF"],
                     state="readonly", width=10).grid(row=4, column=1, sticky="w", padx=6, pady=2)

        bf = ttk.Frame(ctl)
        bf.grid(row=5, column=0, columnspan=2, sticky="ew", padx=6, pady=(8, 4))
        self.run_btn = ttk.Button(bf, text="▶  Jalankan", style="Accent.TButton", command=self.run)
        self.run_btn.pack(side=tk.LEFT, expand=True, fill=tk.X)
        ttk.Button(bf, text="Reset parameter", command=self.reset_params).pack(
            side=tk.LEFT, expand=True, fill=tk.X, padx=(6, 0))
        bf2 = ttk.Frame(ctl)
        bf2.grid(row=6, column=0, columnspan=2, sticky="ew", padx=6, pady=(0, 8))
        ttk.Button(bf2, text="Ekspor CSV", command=self.export_csv).pack(side=tk.LEFT, expand=True, fill=tk.X)
        ttk.Button(bf2, text="Ekspor metrik", command=self.export_metrics).pack(
            side=tk.LEFT, expand=True, fill=tk.X, padx=(6, 0))
        self.simscape_btn = ttk.Button(
            ctl, text="Verify with Simscape plant (MATLAB R2026b)",
            command=self.run_simscape)
        self.simscape_btn.grid(row=7, column=0, columnspan=2, sticky="ew",
                               padx=6, pady=(0, 8))
        ctl.columnconfigure(1, weight=1)

        # --- parameter (scrollable)
        pf = ttk.LabelFrame(outer, text="Parameter model")
        pf.pack(fill=tk.BOTH, expand=True, pady=(8, 0))
        canvas = tk.Canvas(pf, highlightthickness=0, bg=THEME["bg"])
        sb = ttk.Scrollbar(pf, orient="vertical", command=canvas.yview)
        inner = ttk.Frame(canvas)
        inner.bind("<Configure>", lambda e: canvas.configure(scrollregion=canvas.bbox("all")))
        win = canvas.create_window((0, 0), window=inner, anchor="nw")
        canvas.bind("<Configure>", lambda e: canvas.itemconfigure(win, width=e.width))
        canvas.configure(yscrollcommand=sb.set)
        canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        sb.pack(side=tk.RIGHT, fill=tk.Y)

        def _wheel(ev):
            canvas.yview_scroll(int(-1 * (ev.delta / 120)) if ev.delta else
                                (1 if ev.num == 5 else -1), "units")
        canvas.bind("<Enter>", lambda e: (canvas.bind_all("<MouseWheel>", _wheel),
                                          canvas.bind_all("<Button-4>", _wheel),
                                          canvas.bind_all("<Button-5>", _wheel)))
        canvas.bind("<Leave>", lambda e: (canvas.unbind_all("<MouseWheel>"),
                                          canvas.unbind_all("<Button-4>"),
                                          canvas.unbind_all("<Button-5>")))

        self.kinds = {}
        for gtitle, items in PARAM_GROUPS:
            g = ttk.LabelFrame(inner, text=gtitle)
            g.pack(fill=tk.X, padx=2, pady=4)
            g.columnconfigure(1, weight=1)
            for r, (attr, label, kind) in enumerate(items):
                ttk.Label(g, text=label).grid(row=r, column=0, sticky="w", padx=6, pady=2)
                v = tk.StringVar()
                self.vars[attr] = v
                self.kinds[attr] = kind
                ttk.Entry(g, textvariable=v, width=16).grid(row=r, column=1, sticky="ew", padx=6)

    # --------------------------------------------------------------- UI kanan
    def _build_right(self):
        right = ttk.Frame(self)
        right.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=8, pady=8)
        self.nb = ttk.Notebook(right)
        self.nb.pack(fill=tk.BOTH, expand=True)

        self.plot_tabs = []
        for title, ncols, panels in PLOT_TABS:
            f = ttk.Frame(self.nb)
            self.nb.add(f, text=title)
            self.plot_tabs.append(PlotTab(f, title, ncols, panels))

        gf = ttk.Frame(self.nb)
        self.nb.add(gf, text="GNUplot")
        self.gp_tab = GnuplotTab(gf)

        mf = ttk.Frame(self.nb)
        self.nb.add(mf, text="Metrik")
        self.tree = ttk.Treeview(mf, show="headings", height=14)
        self.tree.pack(fill=tk.BOTH, expand=True, padx=8, pady=8)
        self.tree.tag_configure("odd", background=THEME["panel"])
        self.tree.tag_configure("even", background=THEME["panel2"])
        self.metric_note = ttk.Label(mf, text="", style="Muted.TLabel")
        self.metric_note.pack(anchor="w", padx=10, pady=(0, 8))

        vf = ttk.Frame(self.nb)
        self.nb.add(vf, text="Animasi 3D")
        self.view3d = Conveyor3DView(vf)

        inf = ttk.Frame(self.nb)
        self.nb.add(inf, text="Parameter turunan")
        self.info = tk.Text(inf, font=(self.mono_font, 11), state="disabled", wrap="none",
                            bg=THEME["panel"], fg=THEME["fg"], insertbackground=THEME["fg"],
                            relief="flat", padx=14, pady=12, highlightthickness=0)
        self.info.pack(fill=tk.BOTH, expand=True, padx=8, pady=8)

    def _build_status(self):
        bar = ttk.Frame(self)
        bar.pack(side=tk.BOTTOM, fill=tk.X)
        self.status = tk.StringVar(value="Siap.  (F5 / Ctrl+R = jalankan)")
        ttk.Label(bar, textvariable=self.status, style="Muted.TLabel").pack(side=tk.LEFT, padx=10, pady=4)
        self.pb = ttk.Progressbar(bar, mode="indeterminate", length=180)
        self.pb.pack(side=tk.RIGHT, padx=10, pady=4)

    # ------------------------------------------------------------- parameter
    @staticmethod
    def _fmt(val):
        if isinstance(val, tuple):
            return ", ".join(f"{x:g}" for x in val)
        return f"{val:g}"

    def reset_params(self):
        for attr, v in self.vars.items():
            v.set(self._fmt(getattr(self.defaults, attr)))
        self.dt_var.set("0.002")

    def read_params(self) -> Params:
        over = {}
        for attr, v in self.vars.items():
            raw = v.get().strip()
            kind = self.kinds[attr]
            try:
                if kind is tuple:
                    val = tuple(float(s) for s in raw.replace(";", ",").split(",") if s.strip())
                    need = len(getattr(self.defaults, attr))
                    if len(val) != need:
                        raise ValueError(f"harus berisi {need} nilai")
                else:
                    val = kind(raw)
            except ValueError as exc:
                raise ValueError(f"Parameter '{attr}': nilai '{raw}' tidak valid ({exc}).")
            over[attr] = val
        if over["w1"] + over["w2"] + over["w3"] <= 0:
            raise ValueError("Bobot w1+w2+w3 harus > 0.")
        return replace(self.defaults, **over)   # __post_init__ dijalankan ulang

    def show_info(self, P: Params):
        lines = [
            f"Rasio reduksi tingkat 1 (i1)  : {P.i1:.3f}",
            f"Rasio reduksi tingkat 2 (i2)  : {P.i2:.3f}",
            f"Rasio total (i_total)         : {P.itot:.3f}",
            f"Efisiensi total               : {P.eta:.4f}",
            f"Jari-jari pitch sproket Rp    : {P.Rp:.4f} m",
            f"Kecepatan rantai nominal      : {P.vc_nom:.3f} m/s",
            f"Massa rantai                  : {P.m_chain:.0f} kg",
            f"Massa material                : {P.m_mat:.0f} kg",
            f"Massa total                   : {P.m_tot:.0f} kg",
            f"Gaya hambat dasar F0          : {P.F0/1e3:.2f} kN",
            f"Torsi keluaran nominal        : {P.T_out_nom:.0f} Nm",
            f"Batas torque limiter Tlim     : {P.Tlim:.0f} Nm",
            f"Torsi nominal motor           : {P.Tn_motor:.1f} Nm",
            f"Batas torsi VFD               : {P.T_motor_max:.1f} Nm",
            f"Konstanta waktu rotor Tr      : {P.Tr*1e3:.1f} ms",
            f"Jumlah segmen rantai          : {P.n_seg}",
            f"Kekakuan segmen rantai        : {P.k_seg:.3e} N/m",
            f"Radius carrier                : {P.r_carrier:.4f} m",
        ]
        self.info.configure(state="normal")
        self.info.delete("1.0", tk.END)
        self.info.insert(tk.END, "\n".join(lines))
        self.info.configure(state="disabled")

    def on_scenario(self):
        sc = SCENARIOS[self.scenario_id()]
        start = "mulai dari diam dengan beban penuh" if sc["start_loaded"] else "mulai dari kondisi tunak"
        self.scen_info.config(text=f"Durasi {sc['T']:g} s · {start} · gangguan pada t = {sc['t_dist']:g} s")

    def scenario_id(self) -> int:
        return int(self.scen_var.get().split(".")[0])

    # -------------------------------------------------------------- simulasi
    def run(self):
        if self.running:
            return
        cfgs = [k for k, v in self.cfg_vars.items() if v.get()]
        if not cfgs:
            messagebox.showwarning("Konfigurasi", "Pilih minimal satu konfigurasi (A/B/C).")
            return
        try:
            P = self.read_params()
            dt = float(self.dt_var.get())
            if dt <= 0:
                raise ValueError("dt harus > 0.")
        except ValueError as exc:
            messagebox.showerror("Input tidak valid", str(exc))
            return

        self.show_info(P)
        self.running = True
        self.header.busy = True
        self.run_btn.state(["disabled"])
        self.pb.start(12)
        scen = self.scenario_id()
        method = self.method_var.get()
        threading.Thread(target=self._worker, args=(P, cfgs, scen, dt, method), daemon=True).start()
        self.after(100, self._poll)

    def _worker(self, P, cfgs, scen, dt, method):
        try:
            res = []
            sc = SCENARIOS[scen]
            for i, k in enumerate(cfgs, 1):
                self.queue.put(("status", f"Menjalankan konfigurasi {k} ({i}/{len(cfgs)}) …"))
                out, sc = simulate(P, k, scen, dt_out=dt, method=method)
                res.append((k, out, metrics(P, out, sc)))
            self.queue.put(("done", (P, sc, res)))
        except Exception:
            self.queue.put(("error", traceback.format_exc()))

    def _poll(self):
        try:
            while True:
                kind, payload = self.queue.get_nowait()
                if kind == "status":
                    self.status.set(payload)
                elif kind == "done":
                    self._finish()
                    self.last = payload
                    self.update_results(*payload)
                    return
                elif kind == "simscape_done":
                    self._finish()
                    self.status.set("Simscape selesai · hasil CSV tersedia.")
                    self.show_simscape_results(payload)
                    return
                elif kind == "simscape_error":
                    self._finish()
                    self.status.set("Simscape gagal.")
                    messagebox.showerror("Kesalahan Simscape", payload[-5000:])
                    return
                elif kind == "error":
                    self._finish()
                    self.status.set("Simulasi gagal.")
                    messagebox.showerror("Kesalahan simulasi", payload[-1500:])
                    return
        except queue.Empty:
            pass
        self.after(100, self._poll)

    def run_simscape(self):
        if self.running:
            return
        try:
            P = self.read_params()
        except Exception as exc:
            messagebox.showerror("Parameter", str(exc))
            return
        cfgs = [k for k, v in self.cfg_vars.items() if v.get()]
        self.running = True
        self.header.busy = True
        self.run_btn.state(["disabled"])
        self.simscape_btn.state(["disabled"])
        self.pb.start(12)
        self.status.set("Menjalankan Python lalu plant Simscape di MATLAB…")
        threading.Thread(target=self._simscape_worker,
                         args=(P, self.scenario_id(), cfgs), daemon=True).start()
        self.after(100, self._poll)

    def _simscape_worker(self, P, scen, cfgs):
        try:
            paths = run_simscape_job(Path(__file__).resolve().parent, P, scen, cfgs)
            self.queue.put(("simscape_done", paths))
        except Exception:
            self.queue.put(("simscape_error", traceback.format_exc()))

    def show_simscape_results(self, paths):
        try:
            win = tk.Toplevel(self)
            win.title("Python vs Simscape (torque replay)")
            win.geometry("1000x700")
            fig = Figure(figsize=(9, 6), dpi=100, constrained_layout=True)
            axes = fig.subplots(len(paths), 1, sharex=True, squeeze=False)[:, 0]
            for ax, (cfg, path) in zip(axes, paths.items()):
                d = np.genfromtxt(path, delimiter=",", names=True)
                err = np.abs(d["simscape_rad_s"] - d["python_rad_s"])
                ax.plot(d["time_s"], d["python_rad_s"], label="Python", lw=1)
                ax.plot(d["time_s"], d["simscape_rad_s"], "--", label="Simscape", lw=1)
                ax.set_title(f"Config {cfg}: max difference {np.nanmax(err):.4f} rad/s")
                ax.set_ylabel("sprocket (rad/s)")
                ax.grid(True, alpha=0.35)
            axes[0].legend()
            axes[-1].set_xlabel("Time (s)")
            canvas = FigureCanvasTkAgg(fig, master=win)
            canvas.draw()
            canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        except Exception as exc:
            messagebox.showerror("Simscape results", f"Could not display results:\n{exc}")

    def _finish(self):
        self.running = False
        self.header.busy = False
        self.pb.stop()
        self.run_btn.state(["!disabled"])
        if hasattr(self, "simscape_btn"):
            self.simscape_btn.state(["!disabled"])

    # ----------------------------------------------------------------- hasil
    def update_results(self, P, sc, results):
        if results:
            self.view3d.set_data(P, results)
        for tab in self.plot_tabs:
            tab.draw(results, sc)
        self.gp_tab.set_results(results, sc)

        cols = ["metric"] + [k for k, _, _ in results]
        self.tree.configure(columns=cols)
        self.tree.heading("metric", text="Metrik")
        self.tree.column("metric", width=380, anchor="w")
        for k, _, _ in results:
            self.tree.heading(k, text=CONFIGS[k]["label"])
            self.tree.column(k, width=190, anchor="e")
        self.tree.delete(*self.tree.get_children())
        for n, (key, label) in enumerate(METRIC_ROWS):
            row = [label]
            for _, _, m in results:
                v = m[key]
                row.append("—" if (isinstance(v, float) and math.isnan(v)) else f"{v:.4g}")
            self.tree.insert("", tk.END, values=row, tags=("even" if n % 2 else "odd",))
        self.metric_note.config(
            text="Waktu pemulihan '—' berarti kecepatan belum kembali ke pita ±2% hingga akhir simulasi.")
        self.status.set(f"Selesai · skenario {self.scenario_id()}: {sc['name']}")

    # ----------------------------------------------------------------- ekspor
    def export_csv(self):
        if not self.last:
            messagebox.showinfo("Ekspor", "Belum ada hasil simulasi.")
            return
        path = filedialog.asksaveasfilename(defaultextension=".csv", filetypes=[("CSV", "*.csv")])
        if not path:
            return
        _, _, results = self.last
        t = results[0][1]["t"]
        header = ["t"]
        columns = [t]
        for k, out, _ in results:
            for name, arr in out.items():
                if name == "t":
                    continue
                header.append(f"{k}_{name}")
                columns.append(np.asarray(arr))
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(header)
            for i in range(len(t)):
                w.writerow([c[i] for c in columns])
        self.status.set(f"Disimpan: {path}")

    def export_metrics(self):
        if not self.last:
            messagebox.showinfo("Ekspor", "Belum ada hasil simulasi.")
            return
        path = filedialog.asksaveasfilename(defaultextension=".csv", filetypes=[("CSV", "*.csv")])
        if not path:
            return
        _, _, results = self.last
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["metrik"] + [CONFIGS[k]["label"] for k, _, _ in results])
            for key, label in METRIC_ROWS:
                w.writerow([label] + [m[key] for _, _, m in results])
        self.status.set(f"Disimpan: {path}")


if __name__ == "__main__":
    App().mainloop()
