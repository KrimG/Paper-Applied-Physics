function plot_conveyor_results(R, s, configs)
%PLOT_CONVEYOR_RESULTS  Bandingkan konfigurasi A/B/C untuk satu skenario.
if nargin < 3, configs = 'ABC'; end
lbl.A = 'A: PID tetap'; lbl.B = 'B: PID tetap + limiter'; lbl.C = 'C: Adaptive PID + limiter';
col.A = [0.85 0.33 0.10]; col.B = [0.00 0.45 0.74]; col.C = [0.47 0.67 0.19];
P = conveyor_prm();
figure('Name', sprintf('Skenario %d - %s', s, R(s).name), 'Color', 'w', 'Position', [80 80 1200 780]);
panels = {2, 'Torsi keluaran gearbox (Nm)';
          15,'Kecepatan motor (rad/s)';
          4, 'Tegangan rantai maksimum (N)';
          11,'Faktor distribusi beban K_\gamma'};
for p = 1:4
    subplot(2,2,p); hold on; grid on;
    for c = configs
        if ~isfield(R(s), c) || isempty(R(s).(c)), continue; end
        r = R(s).(c);
        plot(r.t, r.Y(:, panels{p,1}), 'Color', col.(c), 'LineWidth', 1.3, 'DisplayName', lbl.(c));
    end
    if p == 1, yline(P.T_out_nom, 'k:', 'T nominal', 'HandleVisibility','off'); end
    if p == 2, yline(P.w_ref,    'k:', 'w_{ref}', 'HandleVisibility','off'); end
    xlabel('t (s)'); title(panels{p,2}); legend('Location','best');
end
sgtitle(sprintf('Skenario %d: %s', s, R(s).name));
end
