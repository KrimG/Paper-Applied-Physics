%% Grafik dan tabel perbandingan konfigurasi A/B/C (MATLAB saja, tanpa Simscape)
scn = 4;                                   % pilih skenario 1..5
kolom = [2 4 15 11];
judul = {'Torsi gearbox (Nm)','Tegangan rantai maks (N)', ...
         'Kecepatan motor (rad/s)','Faktor distribusi beban K\gamma'};
figure('Color','w','Name',sprintf('Skenario %d',scn));
cfg = 'ABC';
for c = 1:3
    D = sim3d_data(scn, cfg(c));
    fprintf('\nKonfigurasi %s\n', cfg(c));  disp(D.m);
    for p = 1:4
        subplot(2,2,p); hold on; grid on;
        plot(D.t, D.Y(:,kolom(p)), 'LineWidth', 1.2);
        title(judul{p}); xlabel('t (s)');
    end
end
legend('A','B','C','Location','best');
