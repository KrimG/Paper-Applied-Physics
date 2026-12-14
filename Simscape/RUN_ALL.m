% RUN_ALL  Run from the Simscape folder. 5 scenarios x configs A/B/C.
here = fileparts(mfilename('fullpath')); cd(here);
old = 'Simscape_Dinamika_Rotasi_v2'; mdl = 'Simscape_Dinamika_Rotasi_v4';
bdclose('all');
ssc_build conveyor
load_system('conveyor_lib'); load_system('nesl_utility'); load_system(old);
p = @(n) [old '/' n];

sol = get_param(p('Solver_Configuration'), 'PortHandles');
chn = get_param(p('Sprocket_and_Chain'), 'PortHandles');
for h = [sol.RConn sol.LConn chn.LConn(1)]
    line = get_param(h, 'Line');
    if line ~= -1, delete_line(line); end
end
for n = {'DC_Motor', 'DC_Supply', 'Electrical_Reference'}
    delete_block(p(n{1}));
end

add_block('conveyor_lib/drive', p('Drive'), 'Position', [150 260 210 310]);
add_block('conveyor_lib/limiter', p('Limiter'), 'Position', [600 260 660 310]);
add_block('conveyor_lib/chain', p('Chain6'), 'Position', [850 280 910 330]);
add_block('simulink/Sources/From Workspace', p('Motor_Torque'), ...
    'VariableName', 'motor_torque', 'Position', [20 270 80 300]);
add_block('nesl_utility/Simulink-PS Converter', p('S2PS'), ...
    'Unit', 'N*m', 'Position', [100 275 120 295]);
add_line(old, 'Motor_Torque/1', 'S2PS/1');
s2p = get_param(p('S2PS'), 'PortHandles');
drv = get_param(p('Drive'), 'PortHandles');
add_line(old, s2p.RConn(1), drv.LConn(1));

link = @(a, pa, b, pb) simscape.addConnection(p(a), pa, p(b), pb, 'autorouting', 'smart');
link('Drive', 'R', 'Motor_Shaft_Torque_Sensor', 'R');
link('Solver_Configuration', 'port', 'Drive', 'R');
link('Planetary_Gear_Stage_2', 'C', 'Limiter', 'R');
link('Limiter', 'C', 'Sprocket_and_Chain', 'A');
link('Chain6', 'R', 'Sprocket_and_Chain', 'B');

set_param(p('Conveyor_Load_Inertia'), 'inertia', '40');   % Js; chain mass is in Chain6
add_block('simulink/Sources/From Workspace', p('Load_Change'), ...
    'VariableName', 'load_change', 'Position', [760 340 820 370]);
add_block('nesl_utility/Simulink-PS Converter', p('S2PS_Load'), 'Position', [830 345 850 365]);
add_line(old, 'Load_Change/1', 'S2PS_Load/1');
a = get_param(p('S2PS_Load'), 'PortHandles'); b = get_param(p('Chain6'), 'PortHandles');
add_line(old, a.RConn(1), b.LConn(1));
set_param(p('Chain6'), 'ws_init', 'w0', 'u_init', 'u0', 'v_init', 'v0');
set_param(p('Drive'), 'w_init', 'wm0');
set_param(p('Conveyor_Load_Inertia'), 'w_specify', 'on', 'w', 'w0', 'w_priority', 'High');
set_param(p('Limiter'), 'phi_init', 'phi0', 'Tlim', 'Tlim');
set_param(old, 'MaxStep', '1e-2');
set_param(old, 'SimscapeLogLimitData', 'off');   % keep the whole run
save_system(old, fullfile(here, [mdl '.slx']));

F0 = 46085.94; Rp = 0.164627; k = 1.2e7; cfg = 'ABC'; rows = {};
fig = figure('Position', [50 50 1200 900]); tiledlayout(5, 3);
for s = 1:5
  for j = 1:3
    py = readmatrix(fullfile(here, 'runs', sprintf('s%d_%s.csv', s, cfg(j))));  % t, Te, w, dF
    motor_torque = py(:, [1 2]); load_change = py(:, [1 4]);
    w0 = py(1, 3); wm0 = 25*w0; vc = Rp*w0; v0 = vc*ones(1, 6);
    f = (w0 > 0) * F0*(1 + py(1, 4))*(1 + 0.3*exp(-abs(vc)/0.05))/6;
    Tn = f*(6:-1:1); u0 = -cumsum(Tn)/k; phi0 = Rp*Tn(1)/1.5e7;
    Tlim = 15592.9; if cfg(j) == 'A', Tlim = 1e12; end
    out = sim(mdl, 'SrcWorkspace', 'current', 'ReturnWorkspaceOutputs', 'on', ...
        'StopTime', num2str(py(end, 1)));
    w = out.simlog.Chain6.R.w.series; t = w.time; w = w.values('rad/s');
    [t, i] = unique(t); e = interp1(t, w(i), py(:, 1)) - py(:, 3);
    rows(end+1, :) = {s, cfg(j), sqrt(mean(e.^2)), max(abs(e))}; %#ok<SAGROW>
    nexttile; plot(py(:, 1), py(:, 3), t, w(i), '--'); grid on
    title(sprintf('Scenario %d, %s', s, cfg(j)));
  end
end
legend('Python', 'Simscape');
R = cell2table(rows, 'VariableNames', {'scenario', 'config', 'rms_rad_s', 'max_rad_s'});
disp(R); writetable(R, fullfile(here, 'comparison_results.csv'));
exportgraphics(fig, fullfile(here, 'comparison.png'));
