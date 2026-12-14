function outputCsv = run_simscape_gui(scenarioId, outputCsv)
% MATLAB R2026b runner for the existing Simscape physical-plant prototype.
% This does NOT reproduce the Python 55 kW induction motor, FOC, PID variants,
% adaptive controller, or six-segment chain dynamics.
arguments
    scenarioId (1,1) double {mustBeInteger,mustBeInRange(scenarioId,1,5)}
    outputCsv (1,:) char
end
mdl = 'Simscape_Dinamika_Rotasi';
durations = [10 12 14 12 14];
here = fileparts(mfilename('fullpath'));
builder = fullfile(here, 'Build_Simscape_Dinamika_Rotasi_R2026b.m');
modelFile = fullfile(here, [mdl '.slx']);

if ~isfile(modelFile)
    evalin('base', sprintf("run('%s')", strrep(builder, '''', '''''')));
end
if ~bdIsLoaded(mdl)
    load_system(modelFile);
end
ensureOutputLogging(mdl);
set_param(mdl, 'StopTime', num2str(durations(scenarioId)), ...
    'ReturnWorkspaceOutputs', 'on', 'SimulationMode', 'normal');
simOut = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
torqueTS = simOut.get('motor_torque_Nm');
speedTS = simOut.get('conveyor_speed_rad_s');
if isempty(torqueTS) || isempty(speedTS)
    error('Torque/speed time series were not returned by Simulink.');
end
t = torqueTS.Time(:);
torque = squeeze(torqueTS.Data); torque = torqueque(torque);
ts = speedTS.Time(:);
speedData = squeeze(speedTS.Data); speedData = speedData(:);
speed = interp1(ts, speedData, t, 'linear', 'extrap');
result = table(t, torque, speed, 'VariableNames', ...
    {'time_s','motor_shaft_torque_Nm','conveyor_speed_rad_s'});
writetable(result, outputCsv);
fprintf('Simscape output saved: %s\\n', outputCsv);
close_system(mdl, 0);
end

function y = torqueque(torque)
y = torque(:);
end

function ensureOutputLogging(mdl)
add_block_if_missing('nesl_utility/PS-Simulink Converter', ...
    [mdl '/GUI_Torque_Converter'], [1320 85 1380 125]);
add_block_if_missing('simulink/Sinks/To Workspace', ...
    [mdl '/GUI_Torque_ToWorkspace'], [1450 85 1550 125]);
add_block_if_missing('nesl_utility/PS-Simulink Converter', ...
    [mdl '/GUI_Speed_Converter'], [1320 205 1380 245]);
add_block_if_missing('simulink/Sinks/To Workspace', ...
    [mdl '/GUI_Speed_ToWorkspace'], [1450 205 1550 245]);
set_param([mdl '/GUI_Torque_Converter'], 'Unit', 'N*m');
set_param([mdl '/GUI_Speed_Converter'], 'Unit', 'rad/s');
set_param([mdl '/GUI_Torque_ToWorkspace'], ...
    'VariableName', 'motor_torque_Nm', 'SaveFormat', 'Timeseries');
set_param([mdl '/GUI_Speed_ToWorkspace'], ...
    'VariableName', 'conveyor_speed_rad_s', 'SaveFormat', 'Timeseries');
connect_ps(mdl, 'Motor_Shaft_Torque_Sensor', 'T', 'GUI_Torque_Converter', 'input');
connect_ps(mdl, 'Conveyor_Speed_Sensor', 'W', 'GUI_Speed_Converter', 'input');
connect_sl(mdl, 'GUI_Torque_Converter/1', 'GUI_Torque_ToWorkspace/1');
connect_sl(mdl, 'GUI_Speed_Converter/1', 'GUI_Speed_ToWorkspace/1');
end

function add_block_if_missing(source, destination, position)
if getSimulinkBlockHandle(destination) == -1
    add_block(source, destination, 'Position', position);
end
end

function connect_ps(mdl, src, srcPort, dst, dstPort)
try
    simscape.addConnection([mdl '/' src], srcPort, [mdl '/' dst], dstPort);
catch ME
    if ~contains(lower(ME.message), 'already connected') && ...
       ~contains(lower(ME.message), 'connection already exists')
        rethrow(ME);
    end
end
end

function connect_sl(mdl, src, dst)
try
    add_line(mdl, src, dst, 'autorouting', 'on');
catch ME
    if ~contains(lower(ME.message), 'already connected') && ...
       ~contains(lower(ME.message), 'already exists')
        rethrow(ME);
    end
end
end
