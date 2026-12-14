% APPLY_PARAMS  Put in the Simscape folder and run.
% Saves a corrected COPY (..._v2.slx); the original model file is not changed.
here = fileparts(mfilename('fullpath'));
old = 'Simscape_Dinamika_Rotasi';
mdl = [old '_v2'];
if bdIsLoaded(mdl), close_system(mdl, 0); end
if bdIsLoaded(old), error('Close %s in Simulink first.', old); end
load_system(fullfile(here, [old '.slx']));

% Values from conveyor_model.Params
Ns = 24; Nr = 96; pitch = 0.126; Z = 8;
Rp = pitch / (2*sin(pi/Z));          % 0.1646 m
Jload = 18788*Rp^2 + 40;             % (chain + material)*Rp^2 + Js, kg*m^2

for k = 1:2
    set_param(sprintf('%s/Planetary_Gear_Stage_%d', old, k), 'rs_ratio', num2str(Nr/Ns));
end
set_param([old '/Sprocket_and_Chain'], ...
    'radius_a', num2str(Rp, 10), 'radius_a_unit', 'm', ...
    'radius_b', num2str(Rp, 10), 'radius_b_unit', 'm');
set_param([old '/Conveyor_Load_Inertia'], 'inertia', num2str(Jload, 10));
set_param(old, 'SimscapeLogType', 'all', 'SimscapeLogName', 'simlog', 'StopTime', '10');
save_system(old, fullfile(here, [mdl '.slx']));

out = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
fprintf('Simulation of %s finished.\n', mdl);
try
    s = out.simlog.Planetary_Gear_Stage_1.S.w.series.values('rad/s');
    c = out.simlog.Planetary_Gear_Stage_2.C.w.series.values('rad/s');
    fprintf('Motor side %.6g rad/s, output %.6g rad/s, ratio %.4f (expected 25)\n', ...
        s(end), c(end), s(end)/c(end));
catch ME
    fprintf('Ratio check could not read the log: %s\n', ME.message);
end
