from pathlib import Path
import shutil

root = Path(__file__).resolve().parent
gui = root / "conveyor_gui_v2.py"
if not gui.is_file():
    raise SystemExit("Run this script from the repository root.")
if not (root / "Simscape" / "Build_Simscape_Dinamika_Rotasi_R2026b.m").is_file():
    raise SystemExit("R2026b Simscape builder not found in ./Simscape.")

bridge_src = Path(__file__).with_name("simscape_gui_bridge.py")
runner_src = Path(__file__).with_name("run_simscape_gui.m")
(root / "simscape_gui_bridge.py").write_text(bridge_src.read_text(encoding="utf-8"), encoding="utf-8")
(root / "Simscape" / "run_simscape_gui.m").write_text(runner_src.read_text(encoding="utf-8"), encoding="utf-8")

src = gui.read_text(encoding="utf-8")
imp = "from scipy.ndimage import gaussian_filter1d, maximum_filter1d, minimum_filter1d"
if "from simscape_gui_bridge import run_simscape_job" not in src:
    if imp not in src:
        raise SystemExit("Import insertion point not found.")
    src = src.replace(imp, imp + "\\n\\nfrom simscape_gui_bridge import run_simscape_job", 1)

anchor = '''        ttk.Button(bf2, text="Ekspor metrik", command=self.export_metrics).pack(
            side=tk.LEFT, expand=True, fill=tk.X, padx=(6, 0))
        ctl.columnconfigure(1, weight=1)'''
replacement = '''        ttk.Button(bf2, text="Ekspor metrik", command=self.export_metrics).pack(
            side=tk.LEFT, expand=True, fill=tk.X, padx=(6, 0))
        self.simscape_btn = ttk.Button(
            ctl, text="Run Simscape physical plant (MATLAB R2026b)",
            command=self.run_simscape)
        self.simscape_btn.grid(row=7, column=0, columnspan=2, sticky="ew",
                               padx=6, pady=(0, 8))
        ctl.columnconfigure(1, weight=1)'''
if "def run_simscape(self):" not in src:
    if anchor not in src:
        raise SystemExit("GUI button insertion point not found.")
    src = src.replace(anchor, replacement, 1)

    poll_anchor = '''                elif kind == "error":
                    self._finish()
                    self.status.set("Simulasi gagal.")
                    messagebox.showerror("Kesalahan simulasi", payload[-1500:])
                    return'''
    poll_replacement = '''                elif kind == "simscape_done":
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
                    return'''
    if poll_anchor not in src:
        raise SystemExit("GUI queue-polling insertion point not found.")
    src = src.replace(poll_anchor, poll_replacement, 1)

    method_anchor = '''    def _finish(self):
        self.running = False
        self.header.busy = False
        self.pb.stop()
        self.run_btn.state(["!disabled"])

    # ----------------------------------------------------------------- hasil'''
    method_replacement = '''    def run_simscape(self):
        if self.running:
            return
        scen = self.scenario_id()
        if not messagebox.askyesno(
            "Simscape physical plant",
            "Run the separate Simscape plant?\\\\n\\\\n"
            "This prototype currently uses a 24 V brushed DC motor. It does not "
            "yet reproduce the Python 55 kW induction motor, FOC, PID variants, "
            "adaptive controller, or six-segment chain dynamics."):
            return
        self.running = True
        self.header.busy = True
        self.run_btn.state(["disabled"])
        self.simscape_btn.state(["disabled"])
        self.pb.start(12)
        self.status.set("Starting MATLAB R2026b Simscape…")
        threading.Thread(target=self._simscape_worker, args=(scen,), daemon=True).start()
        self.after(100, self._poll)

    def _simscape_worker(self, scen):
        try:
            csv_path, _log = run_simscape_job(Path(__file__).resolve().parent, scen)
            self.queue.put(("simscape_done", csv_path))
        except Exception:
            self.queue.put(("simscape_error", traceback.format_exc()))

    def show_simscape_results(self, csv_path):
        try:
            data = np.genfromtxt(csv_path, delimiter=",", names=True)
            t = np.asarray(data["time_s"], float)
            torque = np.asarray(data["motor_shaft_torque_Nm"], float)
            speed = np.asarray(data["conveyor_speed_rad_s"], float)
            if t.size < 2:
                raise ValueError("CSV contains fewer than two samples.")
            win = tk.Toplevel(self)
            win.title("Simscape physical-plant results")
            win.geometry("1000x700")
            fig = Figure(figsize=(9, 6), dpi=100, constrained_layout=True)
            ax1, ax2 = fig.subplots(2, 1, sharex=True)
            ax1.plot(t, torque, lw=1.2)
            ax1.set_ylabel("Motor shaft torque (N·m)")
            ax1.set_title("Simscape R2026b physical-plant output")
            ax1.grid(True, alpha=0.35)
            ax2.plot(t, speed, lw=1.2)
            ax2.set_ylabel("Conveyor speed (rad/s)")
            ax2.set_xlabel("Time (s)")
            ax2.grid(True, alpha=0.35)
            canvas = FigureCanvasTkAgg(fig, master=win)
            canvas.draw()
            canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
            ttk.Label(win, text=f"CSV: {csv_path}", style="Muted.TLabel").pack(
                anchor="w", padx=8, pady=5)
        except Exception as exc:
            messagebox.showerror("Simscape results", f"Could not display CSV results:\\\\n{exc}")

    def _finish(self):
        self.running = False
        self.header.busy = False
        self.pb.stop()
        self.run_btn.state(["!disabled"])
        if hasattr(self, "simscape_btn"):
            self.simscape_btn.state(["!disabled"])

    # ----------------------------------------------------------------- hasil'''
    if method_anchor not in src:
        raise SystemExit("GUI method insertion point not found.")
    src = src.replace(method_anchor, method_replacement, 1)

backup = gui.with_suffix(".py.pre_simscape_backup")
if not backup.exists():
    shutil.copy2(gui, backup)
gui.write_text(src, encoding="utf-8")
print("Patch applied. Backup:", backup.name)
print("Added simscape_gui_bridge.py and Simscape/run_simscape_gui.m")
