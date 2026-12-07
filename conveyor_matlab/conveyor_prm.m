function P = conveyor_prm()
%CONVEYOR_PRM  Parameter model penggerak konveyor rantai (identik dengan Params
%   pada conveyor_model.py). Kompatibel dengan code generation (MATLAB Function block).
%   Ubah nilai di sini, lalu jalankan:  clear conveyor_dynamics

% ---- Motor induksi 55 kW, 4 kutub, 50 Hz (d-q, orientasi fluks rotor)
P.Pn = 55e3;   P.p = 2;       P.fn = 50;
P.Rs = 0.0259; P.Rr = 0.046;  P.Lm = 0.0345;
P.Lls = 0.0020; P.Llr = 0.0020;
P.Jm = 1.2;    P.Bm = 0.05;
P.psi_r_nom = 0.95;           % Wb
P.tau_i = 2e-3;               % konstanta waktu loop arus VFD (s)
P.T_motor_max_pu = 2.2;       % batas torsi VFD (x torsi nominal)
P.w_rated = 154.0;            % rad/s mekanis (1470 rpm)

% ---- Gearbox planet 2 tingkat (ring tetap, sun = input, carrier = output)
P.Ns1 = 24; P.Nr1 = 96; P.Ns2 = 24; P.Nr2 = 96;
P.np_planet = 3;              % (dikunci 3 di conveyor_dynamics)
P.eta1 = 0.985; P.eta2 = 0.985;
P.k_gb = 4.0e7;               % Nm/rad
P.zeta_gb = 0.05;
P.Jc = 60.0;                  % kg m^2
P.k_mesh0 = 5.0e8;            % N/m per planet
P.mesh_var = 0.10;
P.c_mesh_ratio = 0.03;
P.plan_err = [0.0, 3.0e-6, 6.0e-6];   % kesalahan posisi planet e_j (m)
P.mod2 = 0.014;  P.Np2 = 36;

% ---- Torque limiter
P.Tlim_pu = 1.8;  P.k_tl = 1.5e7;  P.c_tl = 4.0e4;

% ---- Sproket dan rantai
P.pc = 0.126;  P.Z = 8;  P.Js = 40.0;
P.n_seg = 6;                  % (dikunci 6 di conveyor_dynamics)
P.L = 100.0;   P.m_chain_per_m = 40.0;
P.EA = 2.0e8;  P.zeta_ch = 0.08;  P.F_pre = 5.0e3;

% ---- Beban material
P.mdot = 150.0;  P.mu_eff = 0.25;  P.mu_static_gain = 0.30;
P.alpha = 0.0;   P.g = 9.81;

% ---- Pengendali
P.w_ref = 154.0;  P.ramp_time = 1.5;  P.tau_d = 0.02;  P.Kaw = 50.0;
P.rho_pts = [0.0 0.5 1.0];
P.Kp_tab  = [60.0 45.0 25.0];
P.Ki_tab  = [240.0 300.0 350.0];
P.Kd_tab  = [1.0 0.5 0.0];
P.w1 = 0.5;  P.w2 = 0.3;  P.w3 = 0.2;
P.e_max = 40.0;  P.tau_est = 0.05;

% ---- Besaran turunan
P.i1   = 1 + P.Nr1/P.Ns1;
P.i2   = 1 + P.Nr2/P.Ns2;
P.itot = P.i1*P.i2;                                   % Pers. (5), rasio total
P.Rp   = P.pc/(2*sin(pi/P.Z));                        % jari-jari pitch sproket
P.Lr   = P.Lm + P.Llr;   P.Ls = P.Lm + P.Lls;
P.Tr   = P.Lr/P.Rr;
P.Tn_motor    = P.Pn/P.w_rated;
P.T_motor_max = P.T_motor_max_pu*P.Tn_motor;
P.eta  = P.eta1*P.eta2;
P.m_chain = P.m_chain_per_m*P.L;
P.vc_nom  = P.Rp*P.w_ref/P.itot;
P.m_mat   = P.mdot*P.L/P.vc_nom;                      % m_mat = mdot*L/vc
P.m_tot   = P.m_chain + P.m_mat;
P.F0 = P.mu_eff*P.m_tot*P.g*cos(P.alpha) + P.m_tot*P.g*sin(P.alpha);
P.T_out_nom = P.F0*P.Rp;
P.Tlim  = P.Tlim_pu*P.Tn_motor*P.itot*P.eta;
P.m_el  = P.m_tot/P.n_seg;
P.k_seg = P.n_seg*P.EA/P.L;
P.c_seg = 2*P.zeta_ch*sqrt(P.k_seg*P.m_el);
P.c_gb  = 2*P.zeta_gb*sqrt(P.k_gb*50.0);
P.r_carrier = P.mod2*(P.Ns2 + P.Np2)/2;
P.T_chain_max_ref = 3.0*P.F0;
end
