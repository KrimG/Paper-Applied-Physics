function x = conveyor_x0(scn)
%CONVEYOR_X0  Keadaan awal (29x1): tunak untuk skenario 1,3,4,5; diam+beban untuk 2.
P = conveyor_prm();  N = 6;
x = zeros(29,1);
x(1) = P.psi_r_nom;
x(2) = P.psi_r_nom/P.Lm;
k_tr = 1.5*P.p*(P.Lm/P.Lr);
S = conveyor_scn(scn);
if S.start_loaded, return; end

w_m = P.w_ref;  w_out = w_m/P.itot;  vc = P.Rp*w_out;
boost = 1 + P.mu_static_gain*exp(-abs(vc)/0.05);
f  = P.F0*boost/N;
Tn = f*(N:-1:1)';                         % tegangan seg i = hambatan di hilir
u  = zeros(N+1,1);
for i = 1:N, u(i+1) = u(i) - Tn(i)/P.k_seg; end
x(10:15) = u(2:N+1);
x(16:21) = vc;
T_s  = P.Rp*Tn(1);
x(9) = w_out;  x(6) = w_out;  x(4) = w_m;
x(7) = T_s/P.k_tl;
x(5) = T_s/P.k_gb;
Tg_in = T_s/(P.itot*P.eta);
Te = Tg_in + P.Bm*w_m;
x(3)  = Te/(k_tr*P.psi_r_nom);
x(22) = Te;
x(24) = Tg_in;
x(25) = Tn(1);
end
