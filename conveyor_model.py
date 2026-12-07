from __future__ import annotations
from dataclasses import dataclass, field, replace
import numpy as np
from scipy.integrate import solve_ivp


# --------------------------------------------------------------------------
# Parameter
# --------------------------------------------------------------------------
@dataclass
class Params:
    # ---- Motor induksi 55 kW, 4 kutub, 50 Hz (model d-q, orientasi fluks rotor)
    Pn: float = 55e3
    p: int = 2                      # pasangan kutub
    fn: float = 50.0
    Rs: float = 0.0259
    Rr: float = 0.046
    Lm: float = 0.0345
    Lls: float = 0.0020
    Llr: float = 0.0020
    Jm: float = 1.2
    Bm: float = 0.05
    psi_r_nom: float = 0.95         # Wb, fluks rotor nominal
    tau_i: float = 2e-3             # konstanta waktu loop arus VFD (s)
    T_motor_max_pu: float = 2.2     # batas torsi VFD (x torsi nominal)
    w_rated: float = 154.0          # rad/s mekanis (1470 rpm)

    # ---- Gearbox planet 2 tingkat (ring tetap, sun=input, carrier=output)
    Ns1: int = 24
    Nr1: int = 96
    Ns2: int = 24
    Nr2: int = 96
    np_planet: int = 3
    eta1: float = 0.985
    eta2: float = 0.985
    k_gb: float = 4.0e7             # kekakuan torsional ekuivalen sisi keluaran (Nm/rad)
    zeta_gb: float = 0.05
    Jc: float = 60.0                # inersia carrier + planet (sisi keluaran) kg m2
    k_mesh0: float = 5.0e8          # kekakuan meshing per planet (N/m)
    mesh_var: float = 0.10          # amplitudo variasi kekakuan meshing
    c_mesh_ratio: float = 0.03
    plan_err: tuple = (0.0, 3.0e-6, 6.0e-6)   # kesalahan posisi planet e_j (m)
    mod2: float = 0.014             # modul tingkat 2 (m)
    Np2: int = 36

    # ---- Torque limiter
    Tlim_pu: float = 1.8            # batas torsi (x torsi keluaran nominal)
    k_tl: float = 1.5e7             # Nm/rad
    c_tl: float = 4.0e4             # Nm s/rad

    # ---- Sproket dan rantai
    pc: float = 0.126
    Z: int = 8
    Js: float = 40.0
    n_seg: int = 6
    L: float = 100.0
    m_chain_per_m: float = 40.0     # kg/m (rantai + scraper)
    EA: float = 2.0e8               # N (kekakuan aksial rantai)
    zeta_ch: float = 0.08
    F_pre: float = 5.0e3            # pra-tegangan sisi kendur (N)

    # ---- Beban material
    mdot: float = 150.0             # kg/s
    mu_eff: float = 0.25
    mu_static_gain: float = 0.30    # tambahan hambatan statis saat v~0 (30%)
    alpha: float = 0.0              # rad
    g: float = 9.81

    # ---- Pengendali
    w_ref: float = 154.0            # rad/s
    ramp_time: float = 1.5          # s, ramp referensi kecepatan saat start
    tau_d: float = 0.02
    Kaw: float = 50.0
    # tabel gain scheduling: rho = 0, 0.5, 1
    rho_pts: tuple = (0.0, 0.5, 1.0)
    Kp_tab: tuple = (60.0, 45.0, 25.0)
    Ki_tab: tuple = (240.0, 300.0, 350.0)
    Kd_tab: tuple = (1.0, 0.5, 0.0)
    w1: float = 0.5
    w2: float = 0.3
    w3: float = 0.2                 # bobot tegangan rantai (sesuai diagram alir)
    e_max: float = 40.0             # rad/s
    tau_est: float = 0.05           # filter estimasi torsi beban dan tegangan

    # ---- turunan
    def __post_init__(self):
        self.i1 = 1 + self.Nr1 / self.Ns1
        self.i2 = 1 + self.Nr2 / self.Ns2
        self.itot = self.i1 * self.i2
        self.Rp = self.pc / (2 * np.sin(np.pi / self.Z))
        self.Lr = self.Lm + self.Llr
        self.Ls = self.Lm + self.Lls
        self.Tr = self.Lr / self.Rr
        self.Tn_motor = self.Pn / self.w_rated
        self.T_motor_max = self.T_motor_max_pu * self.Tn_motor
        self.eta = self.eta1 * self.eta2
        self.m_chain = self.m_chain_per_m * self.L
        self.vc_nom = self.Rp * self.w_ref / self.itot
        self.m_mat = self.mdot * self.L / self.vc_nom       # m_mat = mdot L / vc
        self.m_tot = self.m_chain + self.m_mat
        self.F0 = self.mu_eff * self.m_tot * self.g * np.cos(self.alpha) \
            + self.m_tot * self.g * np.sin(self.alpha)
        self.T_out_nom = self.F0 * self.Rp              # torsi keluaran yg dibutuhkan
        self.Tlim = self.Tlim_pu * self.Tn_motor * self.itot * self.eta
        self.m_el = self.m_tot / self.n_seg
        self.k_seg = self.n_seg * self.EA / self.L
        self.c_seg = 2 * self.zeta_ch * np.sqrt(self.k_seg * self.m_el)
        self.c_gb = 2 * self.zeta_gb * np.sqrt(self.k_gb * 50.0)
        self.r_carrier = self.mod2 * (self.Ns2 + self.Np2) / 2
        self.T_chain_max_ref = 3.0 * self.F0


# --------------------------------------------------------------------------
# Skenario beban  (dF(t) dalam fraksi F0)
# --------------------------------------------------------------------------
def _smooth_step(t, t0, rise):
    x = np.clip((t - t0) / rise, 0.0, 1.0)
    return x * x * (3 - 2 * x)


SCENARIOS = {
    1: dict(name="Operasi tanpa gangguan", T=10.0, start_loaded=False,
            dF=lambda t: 0.0, t_dist=2.0),
    2: dict(name="Penyalaan dengan beban penuh", T=12.0, start_loaded=True,
            dF=lambda t: 0.0, t_dist=0.0),
    3: dict(name="Peningkatan beban bertahap", T=14.0, start_loaded=False,
            dF=lambda t: 0.6 * (_smooth_step(t, 3.0, 5.0)), t_dist=3.0),
    4: dict(name="Pembebanan mendadak", T=12.0, start_loaded=False,
            dF=lambda t: 0.7 * _smooth_step(t, 3.0, 0.02), t_dist=3.0),
    5: dict(name="Beban kejut berulang", T=14.0, start_loaded=False,
            dF=lambda t: 0.9 * sum(_smooth_step(t, 3.0 + 2.5 * j, 0.02)
                                   - _smooth_step(t, 3.3 + 2.5 * j, 0.02)
                                   for j in range(4)), t_dist=3.0),
}

CONFIGS = {
    "A": dict(label="A: PID tetap, tanpa limiter", limiter=False, adaptive=False),
    "B": dict(label="B: PID tetap + limiter", limiter=True, adaptive=False),
    "C": dict(label="C: Adaptive PID + limiter", limiter=True, adaptive=True),
}


# --------------------------------------------------------------------------
# Susunan vektor keadaan
# --------------------------------------------------------------------------
def _layout(N):
    names = ["psi_r", "ids", "iqs", "w_m", "psi_g", "w_c", "phi_tl", "th_s", "w_s"]
    names += [f"u{i}" for i in range(1, N + 1)] + [f"v{i}" for i in range(1, N + 1)]
    names += ["z_int", "yd", "TL_hat", "F_hat", "mesh_ph",
              "E_mech", "E_elec", "E_slip"]
    return {n: i for i, n in enumerate(names)}, len(names)


def gains(P: Params, rho):
    pts = P.rho_pts
    return (np.interp(rho, pts, P.Kp_tab),
            np.interp(rho, pts, P.Ki_tab),
            np.interp(rho, pts, P.Kd_tab))


def w_ref_profile(P: Params, t, start_loaded):
    if start_loaded:
        return P.w_ref * min(t / P.ramp_time, 1.0)
    return P.w_ref


def planet_forces(P: Params, T_out, mesh_ph):
    """Gaya kontak tiap planet (tingkat 2): hybrid quasi-statik dgn kekakuan
    meshing berubah terhadap waktu dan kesalahan posisi e_j."""
    n = P.np_planet
    e = np.array(P.plan_err[:n])
    ph = mesh_ph + 2 * np.pi * np.arange(n) * 0.37     # fase meshing berbeda tiap planet
    k = P.k_mesh0 * (1 + P.mesh_var * np.cos(ph))
    F_tot = abs(T_out) / P.r_carrier
    # kontak aktif bila delta > e_j  (iterasi pada himpunan kontak aktif)
    active = np.ones(n, bool)
    for _ in range(n):
        delta = (F_tot + np.sum(k[active] * e[active])) / np.sum(k[active])
        newact = delta > e
        if (newact == active).all():
            break
        active = newact if newact.any() else active
    F = np.where(active, k * np.clip(delta - e, 0, None), 0.0)
    return F


def make_rhs(P: Params, cfg: dict, sc: dict, Rt_scale=1.0):
    N = P.n_seg
    idx, nx = _layout(N)
    iu = np.array([idx[f"u{i}"] for i in range(1, N + 1)])
    iv = np.array([idx[f"v{i}"] for i in range(1, N + 1)])
    limiter = cfg["limiter"]
    adaptive = cfg["adaptive"]
    start_loaded = sc["start_loaded"]
    dF = sc["dF"]
    phi_lim = P.Tlim / P.k_tl
    k_tr_motor = 1.5 * P.p * (P.Lm / P.Lr)
    ids_nom = P.psi_r_nom / P.Lm
    T_est_max = P.T_motor_max

    def torque_chain(x):
        u0 = P.Rp * x[idx["th_s"]]
        v0 = P.Rp * x[idx["w_s"]]
        u = np.concatenate(([u0], x[iu]))
        v = np.concatenate(([v0], x[iv]))
        Tn = P.k_seg * (u[:-1] - u[1:]) + P.c_seg * (v[:-1] - v[1:])   # tegangan seg 1..N
        return Tn, u, v

    def rhs(t, x):
        psi_r, ids, iqs = x[idx["psi_r"]], x[idx["ids"]], x[idx["iqs"]]
        w_m, psi_g, w_c = x[idx["w_m"]], x[idx["psi_g"]], x[idx["w_c"]]
        phi, w_s = x[idx["phi_tl"]], x[idx["w_s"]]
        z, yd = x[idx["z_int"]], x[idx["yd"]]
        TL_hat, F_hat = x[idx["TL_hat"]], x[idx["F_hat"]]
        mesh_ph = x[idx["mesh_ph"]]

        # ---------- gearbox : torsi sisi keluaran
        kgb = P.k_gb * (1 + 0.04 * np.cos(mesh_ph))
        w_in_ratio = w_m / P.itot
        T_gb = kgb * psi_g + P.c_gb * (w_in_ratio - w_c)
        Tg_in = T_gb / (P.itot * P.eta) if T_gb >= 0 else T_gb * P.eta / P.itot

        # ---------- torque limiter (kopling k,c dengan batas Tlim, slip halus)
        dw = w_c - w_s
        Tstar = P.k_tl * phi + P.c_tl * dw
        if limiter:
            Ttl = np.clip(Tstar, -P.Tlim, P.Tlim)
            over = phi * np.sign(dw) - phi_lim
            s = 0.5 * (1 + np.tanh(over / (0.02 * phi_lim)))   # 1 = slip
            s = s if abs(dw) > 1e-9 else 0.0
            dphi = dw * (1 - s)
            P_slip = abs(Ttl * dw) * s
        else:
            Ttl = Tstar
            dphi = dw
            P_slip = 0.0

        # ---------- rantai
        Tn, u, v = torque_chain(x)
        v_el = v[1:]
        t_dist = dF(t)
        mu_boost = 1.0 + P.mu_static_gain * np.exp(-np.abs(v_el) / 0.05)
        Fres = (P.F0 * (1 + t_dist)) * Rt_scale
        f_i = (Fres / N) * np.tanh(v_el / 0.01) * mu_boost
        T_next = np.concatenate((Tn[1:], [0.0]))
        du = v_el
        dv = (Tn - T_next - f_i) / P.m_el

        # sproket: Js dw_s = Ttl - Rp * T1  (Ft - Fs, pra-tegangan saling meniadakan)
        dw_s = (Ttl - P.Rp * Tn[0]) / P.Js
        dth_s = w_s
        # carrier
        dw_c = (T_gb * (-1) + Ttl * (-1) * 0 + 0.0) / P.Jc   # placeholder replaced below
        dw_c = (T_gb - Ttl) / P.Jc
        dpsi_g = w_in_ratio - w_c

        # ---------- pengendali kecepatan (Adaptive PID gain scheduling)
        w_ref = w_ref_profile(P, t, start_loaded)
        e = w_ref - w_m
        rho = (P.w1 * min(abs(e) / P.e_max, 1.0)
               + P.w2 * min(abs(TL_hat) / T_est_max, 1.0)
               + P.w3 * min(abs(F_hat) / P.T_chain_max_ref, 1.0))
        rho = float(np.clip(rho, 0.0, 1.0))
        if adaptive:
            Kp, Ki, Kd = gains(P, rho)
        else:
            Kp, Ki, Kd = gains(P, 0.0)
        d_e = (e - yd) / P.tau_d
        u_pid = Kp * e + z + Kd * d_e
        Te_cmd = np.clip(u_pid, -P.T_motor_max, P.T_motor_max)
        dz = Ki * e + P.Kaw * (Te_cmd - u_pid)          # anti-windup (back-calculation)
        dyd = d_e

        # ---------- motor induksi FOC (arus d-q loop orde-1, fluks rotor)
        iq_ref = Te_cmd / (k_tr_motor * max(psi_r, 0.3))
        dids = (ids_nom - ids) / P.tau_i
        diqs = (iq_ref - iqs) / P.tau_i
        dpsi_r = (-psi_r + P.Lm * ids) / P.Tr
        Te = k_tr_motor * psi_r * iqs
        dw_m = (Te - Tg_in - P.Bm * w_m) / P.Jm

        # estimasi torsi beban (terukur di sisi poros motor) & tegangan rantai
        dTL = (Tg_in - TL_hat) / P.tau_est
        dF_hat = (Tn[0] - F_hat) / P.tau_est

        d_mesh = P.Ns2 * max(w_in_ratio * P.i2 / P.i2 * (P.i2 - 1) / (P.i2 - 1) - w_c, 0.0) \
            if False else P.Ns2 * abs(w_c) * (P.i2 - 1)

        # energi
        P_mech = Te * w_m
        P_cu = 1.5 * P.Rs * (ids**2 + iqs**2) + 1.5 * P.Rr * (P.Lm / P.Lr) ** 2 * iqs**2
        dx = np.empty_like(x)
        dx[idx["psi_r"]] = dpsi_r
        dx[idx["ids"]] = dids
        dx[idx["iqs"]] = diqs
        dx[idx["w_m"]] = dw_m
        dx[idx["psi_g"]] = dpsi_g
        dx[idx["w_c"]] = dw_c
        dx[idx["phi_tl"]] = dphi
        dx[idx["th_s"]] = dth_s
        dx[idx["w_s"]] = dw_s
        dx[iu] = du
        dx[iv] = dv
        dx[idx["z_int"]] = dz
        dx[idx["yd"]] = dyd
        dx[idx["TL_hat"]] = dTL
        dx[idx["F_hat"]] = dF_hat
        dx[idx["mesh_ph"]] = d_mesh
        dx[idx["E_mech"]] = P_mech
        dx[idx["E_elec"]] = P_mech + P_cu
        dx[idx["E_slip"]] = P_slip
        return dx

    def outputs(t, x):
        """Besaran turunan untuk analisis."""
        psi_r, iqs = x[idx["psi_r"]], x[idx["iqs"]]
        w_m, psi_g, w_c = x[idx["w_m"]], x[idx["psi_g"]], x[idx["w_c"]]
        phi, w_s = x[idx["phi_tl"]], x[idx["w_s"]]
        kgb = P.k_gb * (1 + 0.04 * np.cos(x[idx["mesh_ph"]]))
        T_gb = kgb * psi_g + P.c_gb * (w_m / P.itot - w_c)
        dw = w_c - w_s
        Tstar = P.k_tl * phi + P.c_tl * dw
        Ttl = np.clip(Tstar, -P.Tlim, P.Tlim) if limiter else Tstar
        Tn, u, v = torque_chain(x)
        Te = k_tr_motor * psi_r * iqs
        F = planet_forces(P, T_gb, x[idx["mesh_ph"]])
        Kg = F.max() / max(F.mean(), 1e-9)
        w_ref = w_ref_profile(P, t, start_loaded)
        e = w_ref - w_m
        rho = float(np.clip(P.w1 * min(abs(e) / P.e_max, 1.0)
                            + P.w2 * min(abs(x[idx["TL_hat"]]) / T_est_max, 1.0)
                            + P.w3 * min(abs(x[idx["F_hat"]]) / P.T_chain_max_ref, 1.0), 0, 1))
        return dict(Te=Te, T_gb=T_gb, T_tl=Ttl, F_chain_max=Tn.max() + P.F_pre,
                    F_chain_1=Tn[0] + P.F_pre, F_chain_N=Tn[-1] + P.F_pre,
                    v_chain=P.Rp * w_s, w_ref=w_ref, e_w=e, rho=rho,
                    Kgamma=Kg, F1=F[0], F2=F[1], F3=F[2],
                    w_sprocket=w_s, w_motor_out=w_m / P.itot,
                    dF_pu=dF(t))

    return rhs, outputs, idx, nx


def initial_state(P: Params, cfg, sc, idx, nx):
    """Keadaan awal: kondisi tunak (skenario 1,3,4,5) atau diam dengan beban (2)."""
    N = P.n_seg
    x = np.zeros(nx)
    x[idx["psi_r"]] = P.psi_r_nom
    x[idx["ids"]] = P.psi_r_nom / P.Lm
    k_tr = 1.5 * P.p * (P.Lm / P.Lr)
    if sc["start_loaded"]:
        x[idx["mesh_ph"]] = 0.0
        return x   # semua diam; rantai relaks
    # ---- tunak
    w_m = P.w_ref
    w_out = w_m / P.itot
    vc = P.Rp * w_out
    boost = 1.0 + P.mu_static_gain * np.exp(-abs(vc) / 0.05)
    f = P.F0 * boost / N
    Tn = np.array([f * (N - i) for i in range(N)])     # tegangan seg i = jumlah hambatan di hilir
    u = np.zeros(N + 1)
    for i in range(1, N + 1):
        u[i] = u[i - 1] - Tn[i - 1] / P.k_seg
    for i in range(1, N + 1):
        x[idx[f"u{i}"]] = u[i]
        x[idx[f"v{i}"]] = vc
    T_s = P.Rp * Tn[0]
    x[idx["w_s"]] = w_out
    x[idx["w_c"]] = w_out
    x[idx["w_m"]] = w_m
    x[idx["phi_tl"]] = T_s / P.k_tl
    x[idx["psi_g"]] = T_s / P.k_gb
    Tg_in = T_s / (P.itot * P.eta)
    Te = Tg_in + P.Bm * w_m
    x[idx["iqs"]] = Te / (k_tr * P.psi_r_nom)
    x[idx["z_int"]] = Te
    x[idx["TL_hat"]] = Tg_in
    x[idx["F_hat"]] = Tn[0]
    return x


# --------------------------------------------------------------------------
# Jalankan simulasi
# --------------------------------------------------------------------------
def simulate(P: Params, cfg_key: str, scen_id: int, dt_out=2e-3, method="LSODA"):
    cfg = CONFIGS[cfg_key]
    sc = SCENARIOS[scen_id]
    rhs, outputs, idx, nx = make_rhs(P, cfg, sc)
    x0 = initial_state(P, cfg, sc, idx, nx)
    t_eval = np.arange(0.0, sc["T"] + 1e-9, dt_out)
    sol = solve_ivp(rhs, (0.0, sc["T"]), x0, t_eval=t_eval, method=method,
                    rtol=1e-6, atol=1e-8, max_step=2e-3)
    if not sol.success:
        raise RuntimeError(sol.message)
    keys = None
    rows = []
    for k, t in enumerate(sol.t):
        o = outputs(t, sol.y[:, k])
        keys = keys or list(o.keys())
        rows.append([o[kk] for kk in keys])
    out = {kk: np.array([r[i] for r in rows]) for i, kk in enumerate(keys)}
    out["t"] = sol.t
    out["w_m"] = sol.y[idx["w_m"]]
    out["E_mech"] = sol.y[idx["E_mech"]]
    out["E_elec"] = sol.y[idx["E_elec"]]
    out["E_slip"] = sol.y[idx["E_slip"]]
    out["slip_rel"] = sol.y[idx["w_c"]] - sol.y[idx["w_s"]]
    return out, sc


def metrics(P: Params, out: dict, sc: dict) -> dict:
    t = out["t"]
    t_d = sc["t_dist"]
    m = {}
    m["T_peak_gb_Nm"] = float(np.max(np.abs(out["T_gb"])))
    m["T_peak_gb_pu"] = m["T_peak_gb_Nm"] / P.T_out_nom
    m["Te_peak_Nm"] = float(np.max(np.abs(out["Te"])))
    m["F_chain_max_kN"] = float(np.max(out["F_chain_max"]) / 1e3)
    sel = t >= (t_d if t_d > 0 else 0.0)
    e = out["e_w"]
    m["dev_speed_max_rad_s"] = float(np.max(np.abs(e[sel])))
    m["dev_speed_rms_rad_s"] = float(np.sqrt(np.mean(e[sel] ** 2)))
    m["K_gamma_max"] = float(np.max(out["Kgamma"][sel]))
    m["K_gamma_mean"] = float(np.mean(out["Kgamma"][sel]))
    # waktu pemulihan: dari t_d sampai |e|<=2% w_ref dan tetap
    band = 0.02 * P.w_ref
    outside = np.where(np.abs(e) > band)[0]
    outside = outside[t[outside] >= t_d]
    if len(outside) == 0:
        m["t_recovery_s"] = 0.0
    else:
        last = outside[-1]
        m["t_recovery_s"] = float(t[last] - t_d) if last < len(t) - 1 else float("nan")
    m["E_mech_MJ"] = float(out["E_mech"][-1] / 1e6)
    m["E_elec_MJ"] = float(out["E_elec"][-1] / 1e6)
    m["E_slip_kJ"] = float(out["E_slip"][-1] / 1e3)
    return m


if __name__ == "__main__":
    P = Params()
    print(f"i_total={P.itot:.1f}  Rp={P.Rp:.4f} m  vc_nom={P.vc_nom:.3f} m/s  "
          f"F0={P.F0/1e3:.1f} kN  T_out_nom={P.T_out_nom:.0f} Nm  Tlim={P.Tlim:.0f} Nm  "
          f"Tn_motor={P.Tn_motor:.0f} Nm")
