function run_conveyor_plant(scenario, configs)
%RUN_CONVEYOR_PLANT  Replay Python torque/load through the validated _v4 plant (called by the GUI).
here = fileparts(mfilename('fullpath')); addpath(here); cd(here);
mdl = 'Simscape_Dinamika_Rotasi_v4';
assert(isfile(fullfile(here, [mdl '.slx'])), 'Model %s is missing. Run RUN_ALL once first.', mdl);
load_system(fullfile(here, [mdl '.slx']));
Rp = 0.164627; k = 1.2e7; F0 = 46085.94;
for cfg = configs
    d = fullfile(here, 'gui_runs');
    py = readmatrix(fullfile(d, sprintf('in_%s.csv', cfg)));   % t, Te, w, dF
    w0 = py(1, 3); vc = Rp*w0;
    f = (w0 > 0)*F0*(1 + py(1, 4))*(1 + 0.3*exp(-abs(vc)/0.05))/6;
    Tn = f*(6:-1:1);
    Tlim = 15592.9; if cfg == 'A', Tlim = 1e12; end
    in = Simulink.SimulationInput(mdl);
    vars = {'motor_torque', py(:, [1 2]); 'load_change', py(:, [1 4]); 'w0', w0; ...
        'wm0', 25*w0; 'v0', vc*ones(1, 6); 'u0', -cumsum(Tn)/k; ...
        'phi0', Rp*Tn(1)/1.5e7; 'Tlim', Tlim};
    for i = 1:size(vars, 1), in = in.setVariable(vars{i, 1}, vars{i, 2}); end
    in = in.setModelParameter('StopTime', num2str(py(end, 1)));
    out = sim(in);
    s = out.simlog.Chain6.R.w.series;
    [t, i] = unique(s.time); w = s.values('rad/s');
    T = table(py(:, 1), py(:, 3), interp1(t, w(i), py(:, 1)), ...
        'VariableNames', {'time_s', 'python_rad_s', 'simscape_rad_s'});
    writetable(T, fullfile(d, sprintf('out_%s.csv', cfg)));
end
end
