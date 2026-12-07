function mdl = build_conveyor_simulink(mdl)
%BUILD_CONVEYOR_SIMULINK  Membangun model Simulink 'conveyor_sim.slx' secara terprogram.
%
%  Struktur (mengikuti diagram alir):
%   Clock --> [Dinamika Sistem] <--> Integrator Keadaan  (29 keadaan)
%   [Dinamika Sistem] berisi: Perintah Kecepatan, Kendali Motor Adaptif (PID gain
%   scheduling), Motor Listrik (FOC d-q), Gearbox Planet 2 Tingkat, Pembatas Torsi,
%   Sproket dan Rantai (Kelvin-Voigt 6 segmen), Beban Material, Analisis Distribusi
%   Beban Planet. Persamaannya ada di conveyor_dynamics.m (satu sumber kebenaran).
%   Keluaran y (19 sinyal) -> Demux -> Scope + To Workspace (y_log, x_log).
%
%  Pemakaian:  build_conveyor_simulink;   lalu  run_conveyor_all('simulink')
if nargin < 1, mdl = 'conveyor_sim'; end
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist([mdl '.slx'], 'file'), delete([mdl '.slx']); end
new_system(mdl);  open_system(mdl);


% ---- blok sumber
add_block('simulink/Sources/Clock',    [mdl '/Waktu'],        'Position', [30 60 60 90]);
add_block('simulink/Sources/Constant', [mdl '/Skenario'],     'Value', 'scn_id',       'Position', [30 220 110 250]);
add_block('simulink/Sources/Constant', [mdl '/Torque Limiter ON'], 'Value', 'cfg_limiter',  'Position', [30 140 110 170]);
add_block('simulink/Sources/Constant', [mdl '/Adaptive PID ON'],   'Value', 'cfg_adaptive', 'Position', [30 180 110 210]);

% ---- dinamika sistem (MATLAB Function)
blk = [mdl '/Dinamika Sistem'];
add_block('simulink/User-Defined Functions/MATLAB Function', blk, 'Position', [220 60 420 260]);
code = sprintf(['function [dx, y] = fcn(t, x, limiter, adaptive, scn)\n' ...
                'coder.extrinsic(''conveyor_dynamics'');\n' ...
                'dx = zeros(29,1);\n' ...
                'y  = zeros(19,1);\n' ...
                '[dx, y] = conveyor_dynamics(t, x, limiter, adaptive, scn);\n' ...
                'end\n']);
rt = sfroot;
ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk);
ch.Script = code;

sz = {'t','1'; 'x','29'; 'limiter','1'; 'adaptive','1'; 'scn','1'; 'dx','29'; 'y','19'};
for k = 1:size(sz,1)
    d = ch.find('-isa','Stateflow.Data','Name',sz{k,1});
    if ~isempty(d)
        d.Props.Array.Size = sz{k,2};
    end
end

% ---- integrator keadaan
add_block('simulink/Continuous/Integrator', [mdl '/Integrator Keadaan'], ...
    'InitialCondition', 'x0', 'Position', [480 70 520 110]);

% ---- Demux keluaran
add_block('simulink/Signal Routing/Demux', [mdl '/Demux y'], ...
    'Outputs', '19', 'Position', [500 150 505 500]);

% ---- logging
add_block('simulink/Sinks/To Workspace', [mdl '/Log x'], 'VariableName', 'x_log', ...
    'SaveFormat', 'Timeseries', 'SampleTime', '2e-3', 'Position', [600 70 680 100]);
add_block('simulink/Sinks/To Workspace', [mdl '/Log y'], 'VariableName', 'y_log', ...
    'SaveFormat', 'Timeseries', 'SampleTime', '2e-3', 'Position', [600 120 680 150]);

% ---- scope: {nama, indeks sinyal y}
scopes = { 'Torsi Te Tgb Ttl', [1 2 3];
           'Kecepatan ref dan motor',         [8 15];
           'Tegangan Rantai', [4 5 6];
           'Gaya Kontak Planet',      [12 13 14];
           'Faktor Distribusi Kgamma',      11;
           'Slip limiter dan rho',                 [18 10] };
ytop = 170;
for s = 1:size(scopes,1)
    idx = scopes{s,2};
    nm  = scopes{s,1};
    sp  = [mdl '/' nm];
    add_block('simulink/Sinks/Scope', sp, 'NumInputPorts', num2str(numel(idx)), ...
        'Position', [700 ytop 740 ytop + 20 + 15*numel(idx)]);
    for p = 1:numel(idx)
        add_line(mdl, ['Demux y/' num2str(idx(p))], [nm '/' num2str(p)], 'autorouting', 'on');
    end
    ytop = ytop + 60 + 15*numel(idx);
end

% ---- garis utama
add_line(mdl, 'Waktu/1',                'Dinamika Sistem/1', 'autorouting', 'on');
add_line(mdl, 'Integrator Keadaan/1',   'Dinamika Sistem/2', 'autorouting', 'on');
add_line(mdl, 'Torque Limiter ON/1',    'Dinamika Sistem/3', 'autorouting', 'on');
add_line(mdl, 'Adaptive PID ON/1',      'Dinamika Sistem/4', 'autorouting', 'on');
add_line(mdl, 'Skenario/1',             'Dinamika Sistem/5', 'autorouting', 'on');
add_line(mdl, 'Dinamika Sistem/1',      'Integrator Keadaan/1', 'autorouting', 'on');
add_line(mdl, 'Dinamika Sistem/2',      'Demux y/1', 'autorouting', 'on');
add_line(mdl, 'Dinamika Sistem/2',      'Log y/1', 'autorouting', 'on');
add_line(mdl, 'Integrator Keadaan/1',   'Log x/1', 'autorouting', 'on');

% ---- solver
set_param(mdl, 'Solver', 'ode15s', 'MaxStep', '2e-3', 'RelTol', '1e-6', ...
    'AbsTol', '1e-8', 'StopTime', '12', 'SaveTime', 'off', ...
    'SaveOutput', 'off', 'SaveState', 'off', 'SignalLogging', 'off');

try
    Simulink.Annotation(mdl, ['Sistem penggerak konveyor rantai: Perintah Kecepatan -> Kendali Motor ' ...
        'Adaptif -> Motor Listrik -> Gearbox Planet 2 Tingkat -> Pembatas Torsi -> Sproket dan Rantai ' ...
        '(Beban Material). Pengukuran torsi, kecepatan, tegangan rantai diumpan balik ke pengendali ' ...
        '(rho) dan ke Evaluasi Kinerja Sistem.']);
catch
end

save_system(mdl);
fprintf('Model %s.slx dibuat. Jalankan: run_conveyor_all(''simulink'')\n', mdl);
end
