function [dx, y] = conveyor_dynamics(t, x, limiter, adaptive, scn)
%CONVEYOR_DYNAMICS  Turunan keadaan dan keluaran sistem penggerak konveyor rantai.
%
%  Dipakai oleh blok "Dinamika Sistem" (MATLAB Function) pada conveyor_sim.slx
%  dan oleh ode15s pada run_conveyor_all.m.  Kompatibel dengan code generation.
%
%  Masukan : t [s], x (29x1), limiter (0/1), adaptive (0/1), scn (1..5)
%  Keluaran: dx (29x1), y (19x1)
%
%  Vektor keadaan x:
%   1 psi_r   2 ids    3 iqs    4 w_m    5 psi_g   6 w_c   7 phi_tl  8 th_s  9 w_s
%   10:15 u1..u6 (perpindahan elemen rantai)   16:21 v1..v6 (kecepatan elemen)
%   22 z_int  23 yd    24 TL_hat  25 F_hat  26 mesh_ph
%   27 E_mech 28 E_elec 29 E_slip
%
%  Keluaran y:
%   1 Te  2 T_gb  3 T_tl  4 F_chain_max  5 F_chain_1  6 F_chain_N  7 v_chain
%   8 w_ref  9 e_w  10 rho  11 K_gamma  12-14 F1..F3  15 w_m  16 w_s  17 w_c
%   18 slip_rel (w_c-w_s)  19 dF_pu
persistent P
if isempty(P), P = conveyor_prm(); end
N = 6;                                   % jumlah segmen rantai (dikunci)
use_lim = limiter  > 0.5;
use_ad  = adaptive > 0.5;
start_loaded = (scn == 2);

% ---------------- keadaan
psi_r = x(1);  ids = x(2);  iqs = x(3);  w_m = x(4);
psi_g = x(5);  w_c = x(6);  phi = x(7);  w_s = x(9);
z = x(22);  yd = x(23);  TL_hat = x(24);  F_hat = x(25);  mesh_ph = x(26);

k_tr_motor = 1.5*P.p*(P.Lm/P.Lr);
ids_nom    = P.psi_r_nom/P.Lm;
phi_lim    = P.Tlim/P.k_tl;
T_est_max  = P.T_motor_max;

% ================= GEARBOX PLANET DUA TINGKAT (sisi keluaran)
kgb        = P.k_gb*(1 + 0.04*cos(mesh_ph));
w_in_ratio = w_m/P.itot;
T_gb       = kgb*psi_g + P.c_gb*(w_in_ratio - w_c);
if T_gb >= 0
    Tg_in = T_gb/(P.itot*P.eta);
else
    Tg_in = T_gb*P.eta/P.itot;
end

% ================= PEMBATAS TORSI MEKANIS (Pers. 10 + slip halus)
dw    = w_c - w_s;
Tstar = P.k_tl*phi + P.c_tl*dw;
if use_lim
    Ttl    = min(max(Tstar, -P.Tlim), P.Tlim);
    over   = phi*sign(dw) - phi_lim;
    s      = 0.5*(1 + tanh(over/(0.02*phi_lim)));    % 1 = slip
    if abs(dw) <= 1e-9, s = 0; end
    dphi   = dw*(1 - s);
    P_slip = abs(Ttl*dw)*s;                          % daya terdisipasi
else
    Ttl    = Tstar;
    dphi   = dw;
    P_slip = 0;
end

% ================= RANTAI (Kelvin-Voigt, N segmen) + BEBAN MATERIAL
u  = [P.Rp*x(8); x(10:15)];
v  = [P.Rp*w_s;  x(16:21)];
Tn = P.k_seg*(u(1:N) - u(2:N+1)) + P.c_seg*(v(1:N) - v(2:N+1));   % tegangan seg 1..N
v_el = v(2:N+1);
t_dist  = dist_profile(scn, t);
mu_boost = 1 + P.mu_static_gain*exp(-abs(v_el)/0.05);
Fres = P.F0*(1 + t_dist);
f_i  = (Fres/N)*tanh(v_el/0.01).*mu_boost;
T_next = [Tn(2:N); 0];
du = v_el;
dv = (Tn - T_next - f_i)/P.m_el;

dw_s  = (Ttl - P.Rp*Tn(1))/P.Js;        % sproket
dth_s = w_s;
dw_c  = (T_gb - Ttl)/P.Jc;              % carrier
dpsi_g = w_in_ratio - w_c;

% ================= KENDALI MOTOR ADAPTIF (PID gain scheduling)
if start_loaded
    w_ref = P.w_ref*min(t/P.ramp_time, 1);
else
    w_ref = P.w_ref;
end
e = w_ref - w_m;
rho = P.w1*min(abs(e)/P.e_max, 1) ...
    + P.w2*min(abs(TL_hat)/T_est_max, 1) ...
    + P.w3*min(abs(F_hat)/P.T_chain_max_ref, 1);
rho = min(max(rho, 0), 1);
if use_ad
    Kp = lin3(rho, P.rho_pts, P.Kp_tab);
    Ki = lin3(rho, P.rho_pts, P.Ki_tab);
    Kd = lin3(rho, P.rho_pts, P.Kd_tab);
else
    Kp = P.Kp_tab(1);  Ki = P.Ki_tab(1);  Kd = P.Kd_tab(1);
end
d_e    = (e - yd)/P.tau_d;
u_pid  = Kp*e + z + Kd*d_e;
Te_cmd = min(max(u_pid, -P.T_motor_max), P.T_motor_max);
dz     = Ki*e + P.Kaw*(Te_cmd - u_pid);          % anti-windup (back-calculation)
dyd    = d_e;

% ================= MOTOR INDUKSI (FOC, arus d-q orde-1)
iq_ref = Te_cmd/(k_tr_motor*max(psi_r, 0.3));
dids   = (ids_nom - ids)/P.tau_i;
diqs   = (iq_ref  - iqs)/P.tau_i;
dpsi_r = (-psi_r + P.Lm*ids)/P.Tr;
Te     = k_tr_motor*psi_r*iqs;
dw_m   = (Te - Tg_in - P.Bm*w_m)/P.Jm;

% ================= ESTIMATOR, MESHING, ENERGI
dTL    = (Tg_in - TL_hat)/P.tau_est;
dF_hat = (Tn(1) - F_hat)/P.tau_est;
d_mesh = P.Ns2*abs(w_c)*(P.i2 - 1);

P_mech = Te*w_m;
P_cu   = 1.5*P.Rs*(ids^2 + iqs^2) + 1.5*P.Rr*(P.Lm/P.Lr)^2*iqs^2;

dx = zeros(29,1);
dx(1) = dpsi_r;  dx(2) = dids;  dx(3) = diqs;  dx(4) = dw_m;
dx(5) = dpsi_g;  dx(6) = dw_c;  dx(7) = dphi;  dx(8) = dth_s;  dx(9) = dw_s;
dx(10:15) = du;  dx(16:21) = dv;
dx(22) = dz;  dx(23) = dyd;  dx(24) = dTL;  dx(25) = dF_hat;  dx(26) = d_mesh;
dx(27) = P_mech;  dx(28) = P_mech + P_cu;  dx(29) = P_slip;

% ================= KELUARAN (analisis)
F  = planet_forces(P, T_gb, mesh_ph);
Kg = max(F)/max(mean(F), 1e-9);                 % Pers. (9)
y = zeros(19,1);
y(1) = Te;   y(2) = T_gb;  y(3) = Ttl;
y(4) = max(Tn) + P.F_pre;  y(5) = Tn(1) + P.F_pre;  y(6) = Tn(N) + P.F_pre;
y(7) = P.Rp*w_s;  y(8) = w_ref;  y(9) = e;  y(10) = rho;  y(11) = Kg;
y(12) = F(1);  y(13) = F(2);  y(14) = F(3);
y(15) = w_m;  y(16) = w_s;  y(17) = w_c;  y(18) = w_c - w_s;  y(19) = t_dist;
end

% ----------------------------------------------------------------------
function F = planet_forces(P, T_out, mesh_ph)
%  Gaya kontak tiap planet (tingkat 2): quasi-statik, kekakuan meshing berubah
%  terhadap waktu + kesalahan posisi e_j; himpunan kontak aktif diiterasi.
n  = 3;                                    % jumlah planet (dikunci)
e  = P.plan_err(1:3);
ph = mesh_ph + 2*pi*(0:2)*0.37;
k  = P.k_mesh0*(1 + P.mesh_var*cos(ph));
F_tot  = abs(T_out)/P.r_carrier;
active = true(1,n);
delta  = 0;
for it = 1:n
    delta  = (F_tot + sum(k(active).*e(active)))/sum(k(active));
    newact = delta > e;
    if all(newact == active), break; end
    if any(newact), active = newact; end
end
F = zeros(1,n);
F(active) = k(active).*max(delta - e(active), 0);
end

function d = dist_profile(scn, t)
%  dF(t) dalam fraksi F0 (Pers. Fdist = F0 + dF)
switch scn
    case 3
        d = 0.6*sstep(t, 3.0, 5.0);
    case 4
        d = 0.7*sstep(t, 3.0, 0.02);
    case 5
        d = 0;
        for j = 0:3
            d = d + 0.9*(sstep(t, 3.0 + 2.5*j, 0.02) - sstep(t, 3.3 + 2.5*j, 0.02));
        end
    otherwise
        d = 0;
end
end

function s = sstep(t, t0, rise)
xx = min(max((t - t0)/rise, 0), 1);
s = xx*xx*(3 - 2*xx);
end

function g = lin3(rho, pts, tab)
%  interpolasi linier 3 titik (Pers. gain scheduling)
if rho <= pts(2)
    g = tab(1) + (rho - pts(1))/(pts(2) - pts(1))*(tab(2) - tab(1));
else
    g = tab(2) + (rho - pts(2))/(pts(3) - pts(2))*(tab(3) - tab(2));
end
end
