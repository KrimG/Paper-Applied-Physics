%% PAPER DINAMIKA ROTASI - SIMSCAPE PHYSICAL NETWORK
% Target: MATLAB R2026b
% Creates a physical Simscape network and saves it as:
%   Simscape_Dinamika_Rotasi.slx
%
% Required products:
%   Simscape
%   Simscape Electrical
%   Simscape Driveline
%
% IMPORTANT:
% This is a physical plant model, not a controller model. It contains no
% PID, adaptive-control, Dashboard, Scope, or ordinary Simulink signal
% processing blocks. Simscape Solver Configuration is required by
% Simscape physical networks.
%
% Initial assumptions (edit these to match your actual hardware):
%   - Permanent-magnet DC motor using the library block defaults
%   - Both planetary gear sets: ring gear fixed, sun = input, carrier = output
%   - Chain sprocket pitch radii: 80 mm and 40 mm
%   - Conveyor/load represented by a rotational inertia
%   - DC source voltage is a constant 24 V (change in block dialog if needed)
%
% Run this script from MATLAB. It creates and opens the .slx model.

clear; clc;

mdl = 'Simscape_Dinamika_Rotasi';
if bdIsLoaded(mdl)
    close_system(mdl, 0);
end
if exist([mdl '.slx'], 'file')
    delete([mdl '.slx']);
end

% Check required libraries and load them.
try
    load_system('simulink');
    load_system('fl_lib');
    load_system('ee_lib');
    load_system('sdl_lib');
catch ME
    error(['Could not load required Simscape libraries. Confirm that ' ...
           'Simscape, Simscape Electrical, and Simscape Driveline are installed.\n' ...
           'Original error: %s'], ME.message);
end

new_system(mdl);
open_system(mdl);

% Model settings
set_param(mdl, 'StopTime', '5', ...
    'Solver', 'ode23t', ...
    'SimulationMode', 'normal');

% Helper: add a library block and position it.
addB = @(lib,name,pos) add_block(lib,[mdl '/' name], ...
    'Position',pos);

% -------------------------------------------------------------------------
% ELECTRICAL DRIVE: DC supply -> DC motor
% -------------------------------------------------------------------------
addB('fl_lib/Electrical/Electrical Sources/DC Voltage Source', ...
     'DC_Supply',[45 105 105 155]);

addB('ee_lib/Electromechanical/Brushed Motors/DC Motor', ...
     'DC_Motor',[225 85 325 175]);

addB('fl_lib/Electrical/Electrical Elements/Electrical Reference', ...
     'Electrical_Reference',[70 235 110 275]);

% -------------------------------------------------------------------------
% MECHANICAL DRIVELINE: motor -> two planetary stages -> chain drive
% -------------------------------------------------------------------------
addB('sdl_lib/Gears/Planetary Gear', ...
     'Planetary_Gear_Stage_1',[465 70 555 150]);

addB('sdl_lib/Gears/Planetary Gear', ...
     'Planetary_Gear_Stage_2',[690 70 780 150]);

addB('sdl_lib/Couplings & Drives/Chain Drive', ...
     'Sprocket_and_Chain',[930 75 1035 155]);

addB('fl_lib/Mechanical/Rotational Elements/Inertia', ...
     'Conveyor_Load_Inertia',[1175 85 1260 145]);

addB('fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', ...
     'Mechanical_Reference',[465 245 505 285]);

% -------------------------------------------------------------------------
% MEASUREMENT ELEMENTS
% Torque sensor is inserted in series with the motor shaft.
% Motion sensor is connected across the conveyor output and reference.
% Sensor outputs are physical-signal ports and are intentionally left
% available for later connection to PS-Simulink Converter / logging.
% -------------------------------------------------------------------------
addB('fl_lib/Mechanical/Mechanical Sensors/Ideal Torque Sensor', ...
     'Motor_Shaft_Torque_Sensor',[350 85 405 145]);

addB('fl_lib/Mechanical/Mechanical Sensors/Ideal Rotational Motion Sensor', ...
     'Conveyor_Speed_Sensor',[1110 205 1190 265]);

% -------------------------------------------------------------------------
% PHYSICAL CONNECTIONS
% simscape.addConnection connects Simscape conserving ports by port name.
% -------------------------------------------------------------------------

% Electrical circuit
simscape.addConnection([mdl '/DC_Supply'],'p', ...
                       [mdl '/DC_Motor'],'p');
simscape.addConnection([mdl '/DC_Supply'],'n', ...
                       [mdl '/DC_Motor'],'n');
simscape.addConnection([mdl '/DC_Supply'],'n', ...
                       [mdl '/Electrical_Reference'],'V');

% Motor case to mechanical reference
simscape.addConnection([mdl '/DC_Motor'],'C', ...
                       [mdl '/Mechanical_Reference'],'W');

% Motor rotor -> torque sensor -> first planetary sun
simscape.addConnection([mdl '/DC_Motor'],'R', ...
                       [mdl '/Motor_Shaft_Torque_Sensor'],'R');
simscape.addConnection([mdl '/Motor_Shaft_Torque_Sensor'],'C', ...
                       [mdl '/Planetary_Gear_Stage_1'],'S');

% Planetary stage 1: ring fixed, carrier drives stage 2 sun
simscape.addConnection([mdl '/Planetary_Gear_Stage_1'],'R', ...
                       [mdl '/Mechanical_Reference'],'W');
simscape.addConnection([mdl '/Planetary_Gear_Stage_1'],'C', ...
                       [mdl '/Planetary_Gear_Stage_2'],'S');

% Planetary stage 2: ring fixed, carrier drives chain sprocket A
simscape.addConnection([mdl '/Planetary_Gear_Stage_2'],'R', ...
                       [mdl '/Mechanical_Reference'],'W');
simscape.addConnection([mdl '/Planetary_Gear_Stage_2'],'C', ...
                       [mdl '/Sprocket_and_Chain'],'A');

% Chain output sprocket B -> conveyor/load inertia
simscape.addConnection([mdl '/Sprocket_and_Chain'],'B', ...
                       [mdl '/Conveyor_Load_Inertia'],'I');

% Measure conveyor angular speed relative to mechanical ground
simscape.addConnection([mdl '/Conveyor_Load_Inertia'],'I', ...
                       [mdl '/Conveyor_Speed_Sensor'],'R');
simscape.addConnection([mdl '/Conveyor_Speed_Sensor'],'C', ...
                       [mdl '/Mechanical_Reference'],'W');

% Solver Configuration: attach to the electrical physical network.
addB('nesl_utility/Solver Configuration', ...
     'Solver_Configuration',[45 315 115 365]);
simscape.addConnection([mdl '/Solver_Configuration'],'port', ...
                       [mdl '/DC_Supply'],'p');

% -------------------------------------------------------------------------
% SET INITIAL BLOCK PARAMETERS WHERE THE DOCUMENTED PARAMETER NAMES
% ARE STABLE. Other detailed motor/gear parameters remain editable in
% each block's parameter dialog.
% -------------------------------------------------------------------------
try
    set_param([mdl '/DC_Supply'],'v','24');
catch
    warning('Could not set DC source voltage automatically; set it to 24 V in the block dialog.');
end

try
    set_param([mdl '/Sprocket_and_Chain'], ...
        'radius_a','0.08', ...
        'radius_b','0.04');
catch
    warning(['Could not set sprocket radii automatically. Set Sprocket A = 0.08 m ' ...
             'and Sprocket B = 0.04 m in the Chain Drive block dialog.']);
end

% Add annotations to document the physical assumptions.
Simulink.Annotation(mdl, ...
    ['PHYSICAL PLANT ONLY | R2026b' newline ...
     'DC motor -> Planetary 1 -> Planetary 2 -> Chain Drive -> Conveyor inertia' newline ...
     'Ring gears grounded; initial sprocket radii 0.08 m / 0.04 m.']);
Simulink.Annotation(mdl, ...
    ['Measurement:' newline ...
     'Motor shaft torque sensor (series)' newline ...
     'Conveyor angular speed sensor (to mechanical reference)' newline ...
     'Chain tension is an internal Chain Drive variable; inspect Simscape logging.']);

% Arrange and save.
set_param(mdl,'ZoomFactor','FitSystem');
save_system(mdl,[mdl '.slx']);
open_system(mdl);

fprintf('\nCreated %s.slx\n', mdl);
fprintf(['Review motor, gear, inertia, and chain parameters before interpreting ' ...
         'simulation results.\n']);
fprintf(['Note: the chain tension is modeled internally by Chain Drive; ' ...
         'it is not a separate physical-signal output port.\n']);
