function m = conveyor_metrics(t, X, Y, scn)
%CONVEYOR_METRICS  Parameter evaluasi (Bagian 3.12 makalah).
%   t (nx1), X (n x 29) keadaan, Y (n x 19) keluaran.
P = conveyor_prm();  S = conveyor_scn(scn);
t = t(:);
m.T_peak_gb_Nm   = max(abs(Y(:,2)));
m.T_peak_gb_pu   = m.T_peak_gb_Nm/P.T_out_nom;
m.Te_peak_Nm     = max(abs(Y(:,1)));
m.F_chain_max_kN = max(Y(:,4))/1e3;
sel = t >= S.t_dist;
e = Y(:,9);
m.dev_speed_max  = max(abs(e(sel)));
m.dev_speed_rms  = sqrt(mean(e(sel).^2));
m.K_gamma_max    = max(Y(sel,11));
m.K_gamma_mean   = mean(Y(sel,11));
band = 0.02*P.w_ref;
idx  = find(abs(e) > band & t >= S.t_dist);
if isempty(idx)
    m.t_recovery_s = 0;
elseif idx(end) < numel(t)
    m.t_recovery_s = t(idx(end)) - S.t_dist;
else
    m.t_recovery_s = NaN;
end
m.E_mech_MJ = X(end,27)/1e6;
m.E_elec_MJ = X(end,28)/1e6;
m.E_slip_kJ = X(end,29)/1e3;
end
