"""Embedded 3D replay. PRESCRIBED MOTION from the Python model, not a multibody solution."""
from __future__ import annotations
import time
import tkinter as tk
from tkinter import ttk
import numpy as np
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from scipy.integrate import cumulative_trapezoid
from planetary_kinematics import stage

PARTS = ("motor", "stage1", "stage2", "limiter", "output", "chain", "frame")
L = 1.6  # shortened visual centre distance (m)


class Conveyor3DView:
    def __init__(self, parent):
        self.parent, self.data, self.after_id = parent, None, None
        self.playing, self.now, self.results = False, 0.0, {}
        bar = ttk.Frame(parent); bar.pack(fill=tk.X, padx=6, pady=3)
        self.play_btn = ttk.Button(bar, text="Play", command=self.toggle); self.play_btn.pack(side=tk.LEFT)
        ttk.Button(bar, text="Reset camera", command=self.reset_camera).pack(side=tk.LEFT, padx=4)
        ttk.Label(bar, text="Config").pack(side=tk.LEFT)
        self.cfg = tk.StringVar()
        self.cfg_box = ttk.Combobox(bar, textvariable=self.cfg, width=3, state="readonly")
        self.cfg_box.pack(side=tk.LEFT, padx=4)
        self.cfg_box.bind("<<ComboboxSelected>>", lambda e: self._load())
        ttk.Label(bar, text="Speed ×").pack(side=tk.LEFT)
        self.speed = tk.StringVar(value="0.1")
        ttk.Combobox(bar, textvariable=self.speed, width=5,
                     values=("0.02", "0.05", "0.1", "0.25", "0.5", "1")).pack(side=tk.LEFT)
        self.show = {}
        opts = ttk.Frame(parent); opts.pack(fill=tk.X, padx=6)
        for p in PARTS:
            self.show[p] = tk.BooleanVar(value=True)
            ttk.Checkbutton(opts, text=p, variable=self.show[p], command=self.render).pack(side=tk.LEFT)
        self.scrub = ttk.Scale(parent, from_=0, to=1, command=self._on_scrub)
        self.scrub.pack(fill=tk.X, padx=6)
        self.status = tk.StringVar(value="Run a simulation to load the 3D replay.")
        ttk.Label(parent, textvariable=self.status).pack(anchor="w", padx=6)
        self.fig = Figure(figsize=(9, 6), dpi=90)
        self.ax = self.fig.add_axes([0, 0, 1, 1], projection="3d")
        self.canvas = FigureCanvasTkAgg(self.fig, master=parent)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        self.canvas.mpl_connect("scroll_event", self._zoom)
        self.lines = {}
        self.reset_camera()

    # ---- camera
    def reset_camera(self):
        self.ax.set_xlim(-0.6, L + 0.4); self.ax.set_ylim(-2.3, 0.7); self.ax.set_zlim(-0.8, 0.8)
        self.ax.set_box_aspect((2.6, 3.0, 1.6))
        self.ax.view_init(elev=20, azim=-35)
        self.ax.set_axis_off()
        self.canvas.draw_idle()

    def _zoom(self, ev):
        k = 0.85 if ev.button == "up" else 1 / 0.85
        for get, put in ((self.ax.get_xlim, self.ax.set_xlim), (self.ax.get_ylim, self.ax.set_ylim),
                         (self.ax.get_zlim, self.ax.set_zlim)):
            a, b = get(); c, h = (a + b) / 2, (b - a) / 2 * k
            put(c - h, c + h)
        self.canvas.draw_idle()

    # ---- data
    def set_data(self, P, results):
        self.stop()
        self.P = P
        self.results = {r[0]: r[1] for r in results}
        self.cfg_box.configure(values=list(self.results))
        self.cfg.set(list(self.results)[-1])
        self._load()

    def _load(self):
        out = self.results[self.cfg.get()]
        t = np.asarray(out["t"], float)
        integ = lambda w: cumulative_trapezoid(w, t, initial=0.0)
        self.data = dict(out=out, t=t, m=integ(out["w_m"]), s=integ(out["w_sprocket"]),
                         c=integ(out["w_sprocket"] + out["slip_rel"]))
        self.scrub.configure(to=t[-1])
        self.seek(0.0)

    def seek(self, t):
        self.now = float(np.clip(t, 0.0, self.data["t"][-1]))
        self.scrub.set(self.now)
        self.render()

    def _on_scrub(self, v):
        if self.data is not None and abs(float(v) - self.now) > 1e-6:
            self.now = float(v); self.render()

    # ---- geometry
    def _draw(self, key, part, x, y, z, color, lw=1.2):
        if key not in self.lines:
            self.lines[key], = self.ax.plot(x, y, z, color=color, lw=lw)
        ln = self.lines[key]
        ln.set_data_3d(x, y, z); ln.set_visible(self.show[part].get())

    def _gear(self, key, part, N, m, depth, ang, color, cx=0.0, cz=0.0, internal=False):
        a = ang + (np.arange(4 * N + 1) + 0.5) * 2 * np.pi / (4 * N)
        r = m * N / 2 + np.resize([-m, m, m, -m], 4 * N + 1) * (-0.8 if internal else 0.8)
        x, z = cx + r * np.cos(a), cz + r * np.sin(a)
        self._draw(key, part, x, np.full_like(x, depth), z, color)
        sx, sz = [cx, cx + 0.85 * r.min() * np.cos(ang)], [cz, cz + 0.85 * r.min() * np.sin(ang)]
        self._draw(key + "k", part, sx, [depth, depth], sz, color, 2)   # rotation marker

    def _stage(self, part, depth, th_sun, Ns, Nr):
        m = 0.8 / Nr
        th_c, th_p = stage(th_sun, Ns, Nr)
        Np = (Nr - Ns) // 2
        self._gear(part + "r", part, Nr, m, depth, 0.0, "#64748b", internal=True)
        self._gear(part + "s", part, Ns, m, depth, th_sun, "#f59e0b")
        n = self.P.np_planet
        for j in range(n):
            phi = th_c + 2 * np.pi * j / n
            cx, cz = m * (Ns + Np) / 2 * np.cos(phi), m * (Ns + Np) / 2 * np.sin(phi)
            self._gear(f"{part}p{j}", part, Np, m, depth, th_p + np.pi / Np, "#10b981", cx, cz)
            self._draw(f"{part}c{j}", part, [0, cx], [depth + .06] * 2, [0, cz], "#ef4444", 3)

    def _disc(self, key, part, r, depth, ang, color):
        a = np.linspace(0, 2 * np.pi, 49)
        self._draw(key, part, r * np.cos(a), np.full(49, depth), r * np.sin(a), color, 2)
        self._draw(key + "k", part, [0, r * np.cos(ang)], [depth] * 2, [0, r * np.sin(ang)], color, 3)

    def _path(self, s):
        r = self.P.Rp
        per = 2 * L + 2 * np.pi * r
        s = np.mod(s, per)
        arc = np.pi * r
        conds = [s < L, s < L + arc, s < 2 * L + arc, s >= 2 * L + arc]
        a1, a2 = np.pi / 2 + (s - L) / r, -np.pi / 2 + (s - 2 * L - arc) / r
        x = np.select(conds, [L - s, r * np.cos(a1), s - L - arc, L + r * np.cos(a2)])
        z = np.select(conds, [r + 0 * s, r * np.sin(a1), -r + 0 * s, r * np.sin(a2)])
        return x, z

    def render(self):
        d = self.data
        if d is None:
            return
        P, t, out = self.P, d["t"], d["out"]
        at = lambda v: float(np.interp(self.now, t, v))
        th_m, th_c, th_s = at(d["m"]), at(d["c"]), at(d["s"])
        for k, dy in enumerate((-2.25, -1.85)):
            self._disc(f"mot{k}", "motor", 0.3, dy, th_m, "#38bdf8")
        self._draw("mshaft", "motor", [0, 0], [-1.85, -1.5], [0, 0], "#38bdf8", 4)
        self._stage("stage1", -1.5, th_m, P.Ns1, P.Nr1)
        c1 = stage(th_m, P.Ns1, P.Nr1)[0]
        self._stage("stage2", -1.0, c1, P.Ns2, P.Nr2)
        self._disc("tl_in", "limiter", 0.22, -0.55, th_c, "#a855f7")
        self._disc("tl_out", "limiter", 0.18, -0.48, th_s, "#ec4899")
        self._draw("oshaft", "output", [0, 0], [-0.48, 0.5], [0, 0], "#e2e8f0", 4)
        for k, cx in enumerate((0.0, L)):
            for side, dy in enumerate((0.0, 0.45)):
                a = th_s + np.arange(4 * P.Z + 1) * 2 * np.pi / (4 * P.Z)
                r = P.Rp + np.resize([-.02, .015, .015, -.02], a.size)
                self._draw(f"sp{k}{side}", "output", cx + r * np.cos(a), np.full(a.size, dy),
                           r * np.sin(a), "#fbbf24", 1.6)
        travel = P.Rp * th_s
        per = 2 * L + 2 * np.pi * P.Rp
        n = int(per / P.pc)                      # links (visual spacing per/n, about one pitch)
        x, z = self._path(travel + np.arange(n + 1) * per / n)
        for side, dy in enumerate((0.0, 0.45)):
            self._draw(f"ch{side}", "chain", x, np.full(n + 1, dy), z, "#cbd5e1", 1)
            if f"ch{side}" in self.lines:
                self.lines[f"ch{side}"].set_marker("o"); self.lines[f"ch{side}"].set_markersize(3)
        for i in range(0, n, 4):
            self._draw(f"bar{i}", "chain", [x[i]] * 2, [0, 0.45], [z[i]] * 2, "#22d3ee", 3)
        for side, dy in enumerate((-0.08, 0.53)):
            self._draw(f"fr{side}", "frame", [0, L, L, 0, 0], [dy] * 5,
                       [-.35, -.35, -.55, -.55, -.35], "#475569", 2)
        i = min(np.searchsorted(t, self.now), len(t) - 1)
        self.status.set(
            f"t={self.now:6.3f}/{t[-1]:g} s | motor {out['w_m'][i]:.1f} rad/s | sprocket "
            f"{out['w_sprocket'][i]:.2f} rad/s | chain {out['v_chain'][i]:.3f} m/s | limiter "
            f"{out['T_tl'][i]/1e3:.1f} kNm | prescribed-motion view")
        self.canvas.draw_idle()

    # ---- playback
    def _tick(self):
        if not self.playing:
            return
        clock = time.perf_counter()
        try:
            rate = float(self.speed.get())
        except ValueError:
            rate = 0.1
        step, self._clock = (clock - self._clock) * rate, clock
        end = self.data["t"][-1]
        self.seek(0.0 if self.now >= end else self.now + step)
        self.after_id = self.parent.after(60, self._tick)

    def play(self):
        if self.data is None or self.playing:
            return
        self.playing, self._clock = True, time.perf_counter()
        self.play_btn.configure(text="Pause")
        self._tick()

    def stop(self):
        self.playing = False
        if self.after_id is not None:
            self.parent.after_cancel(self.after_id); self.after_id = None
        self.play_btn.configure(text="Play")

    def toggle(self):
        self.stop() if self.playing else self.play()
