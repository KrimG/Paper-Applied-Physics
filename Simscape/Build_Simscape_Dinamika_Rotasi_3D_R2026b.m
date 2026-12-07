%% PAPER DINAMIKA ROTASI - 3D SIMSCAPE MULTIBODY VISUAL MODEL
% Target: MATLAB R2026b
% Output: Simscape_Dinamika_Rotasi_3D.slx
%
% Required:
%   Simscape
%   Simscape Multibody
%
% This is a first-pass 3D assembly/animation model. It creates visible
% chassis, conveyor deck, gearbox housing, cylindrical rollers/sprockets,
% and rotating shafts using Multibody solids and revolute joints.
%
% IMPORTANT ENGINEERING SCOPE:
% - The 3D solids are visual rigid bodies.
% - The rotating joints are prescribed by PS Sine Wave physical signals.
% - The chain/belt is represented by a simplified visual conveyor deck
%   and rotating end rollers. Individual chain links and a moving belt
%   surface are not modeled in this first pass.
% - Planetary gearbox internals are represented by visible gear-stage
%   discs/housing, not tooth-contact/planet-carrier kinematics.
% - This is a 3D visual Multibody prototype, not yet a validated
%   torque-coupled electromechanical drivetrain.
%
% Run this script in MATLAB R2026b. It builds and opens the .slx file.
% Then click Run. Mechanics Explorer should show the 3D assembly.

clear; clc;

mdl = 'Simscape_Dinamika_Rotasi_3D';

if bdIsLoaded(mdl)
    close_system(mdl,0);
end
if exist([mdl '.slx'],'file')
    delete([mdl '.slx']);
end

% Confirm products/libraries
try
    load_system('simulink');
    load_system('sm_lib');
    load_system('fl_lib');
catch ME
    error(['This model requires Simscape and Simscape Multibody. ' ...
           'Could not load required libraries: %s'],ME.message);
end

new_system(mdl);
open_system(mdl);
set_param(mdl,'StopTime','8','Solver','ode15s', ...
    'MaxStep','0.02','SimulationMode','normal');

% Layout helper
addB = @(lib,n,pos) add_block(lib,[mdl '/' n],'Position',pos);

% Core Multibody environment
addB('sm_lib/Frames and Transforms/World Frame', ...
     'World_Frame',[40 300 90 350]);
addB('sm_lib/Utilities/Mechanism Configuration', ...
     'Mechanism_Configuration',[40 390 115 440]);
addB('nesl_utility/Solver Configuration', ...
     'Solver_Configuration',[40 470 110 520]);

% A single frame-network node is formed at the World Frame.
% These configuration blocks connect to the World Frame frame network.
try
    simscape.addConnection([mdl '/World_Frame'],'W', ...
                           [mdl '/Mechanism_Configuration'],'C');
catch
    warning('Mechanism Configuration auto-connection failed. Connect its C port to the World Frame network manually if required.');
end
try
    simscape.addConnection([mdl '/World_Frame'],'W', ...
                           [mdl '/Solver_Configuration'],'port');
catch
    warning('Solver Configuration auto-connection failed. If model update requests it, connect Solver Configuration to the Multibody physical network.');
end

% -------------------------------------------------------------------------
% STATIC STRUCTURE: base frame, conveyor bed, gearbox casing
% -------------------------------------------------------------------------
addStaticBrick(mdl,'Main_Base',[0 0 -0.18],[2.8 0.85 0.18], ...
               [180 60 250 110]);

addStaticBrick(mdl,'Conveyor_Deck',[0.25 0 0.12],[1.65 0.72 0.10], ...
               [180 190 250 110]);

addStaticBrick(mdl,'Gearbox_Housing',[-0.95 0 0.48],[0.62 0.58 0.48], ...
               [180 590 250 110]);

% -------------------------------------------------------------------------
% ROTATING COMPONENTS
% The joint axes are along the Multibody local Z axis. These components
% are intentionally separated in space to make the 3D assembly readable.
% -------------------------------------------------------------------------
addRotatingCylinder(mdl,'Drive_Sprocket',[-0.55 0 0.42], ...
                    0.22,0.16,2.5,[650 70 750 110]);

addRotatingCylinder(mdl,'Idler_Roller',[1.05 0 0.42], ...
                    0.18,0.70,2.5,[650 250 750 110]);

addRotatingCylinder(mdl,'Planetary_Stage_1',[ -0.95 0 0.82], ...
                    0.24,0.12,1.25,[650 430 750 110]);

addRotatingCylinder(mdl,'Planetary_Stage_2',[ -0.95 0 1.05], ...
                    0.19,0.12,0.85,[650 610 750 110]);

addRotatingCylinder(mdl,'Motor_Shaft',[ -1.35 0 0.48], ...
                    0.075,0.48,3.0,[1120 70 1220 110]);

% Conveyor support legs
addStaticBrick(mdl,'Support_Left',[-0.65 0 -0.52],[0.12 0.55 0.55], ...
               [1120 260 1220 110]);
addStaticBrick(mdl,'Support_Right',[0.95 0 -0.52],[0.12 0.55 0.55], ...
               [1120 440 1220 110]);

% Model annotations
Simulink.Annotation(mdl, ...
    ['3D ROTATIONAL DYNAMICS PROTOTYPE | MATLAB R2026b' newline ...
     'Static chassis + conveyor deck + gearbox housing' newline ...
     'Animated cylinders driven by physical-signal motion profiles']);
Simulink.Annotation(mdl, ...
    ['SIMPLIFICATIONS' newline ...
     'No individual chain links or moving belt surface yet' newline ...
     'Gear stages are visual rotating bodies, not meshed planetary kinematics' newline ...
     'Motion profiles are prescribed, not torque-coupled to a DC motor']);

set_param(mdl,'ZoomFactor','FitSystem');
save_system(mdl,[mdl '.slx']);
open_system(mdl);

fprintf('\nCreated %s.slx\n',mdl);
fprintf('Run the model and open Mechanics Explorer to view the 3D assembly.\n');
fprintf(['This is a visual 3D prototype. Review the documented simplifications ' ...
         'before using it for engineering predictions.\n']);

% Layout tuples in this script are [x y width height]. Simulink add_block
% requires [left top right bottom], so convert them consistently.
function r = toRect(p)
    % p is [left top width height]; Simulink Position is
    % [left top right bottom]. Enforce strictly positive dimensions.
    left = double(p(1));
    top = double(p(2));
    width = max(80,double(p(3)));
    height = max(40,double(p(4)));
    r = [left, top, left+width, top+height];
end

function q = shiftPos(p,dx,dy)
    q = [p(1)+dx, p(2)+dy, p(3), p(4)];
end

% Helper: create a rigid transform with Cartesian translation.
function addPlacedTransform(mdl,name,posXYZ,screenPos)
    pth = ['sm_lib/Frames and Transforms/Rigid Transform'];
    blk = [mdl '/' name];
    rect = [double(screenPos(1)), double(screenPos(2)), ...
            double(screenPos(1))+90, double(screenPos(2))+45];
    add_block(pth,blk,'Position',rect);
    setPrompt(blk,'Translation','Cartesian');
    translationValue = sprintf('[%g %g %g]',posXYZ(1),posXYZ(2),posXYZ(3));
    setPrompt(blk,'Cartesian',translationValue);
end

% Helper: set a block dialog parameter by its displayed prompt.
% Simscape Multibody joint parameters are dialog parameters, not reliably
% exposed through MaskNames/MaskPrompts. Find the actual parameter field.
function setPrompt(blk,needle,value)
    dp = get_param(blk,'DialogParameters');
    fields = fieldnames(dp);
    matches = {};
    for k = 1:numel(fields)
        prm = dp.(fields{k});
        if isfield(prm,'Prompt') && ...
                contains(lower(string(prm.Prompt)),lower(string(needle)))
            matches{end+1} = fields{k}; %#ok<AGROW>
        end
    end

    if isempty(matches)
        error('Could not find dialog parameter prompt "%s" on block %s.', ...
              needle,blk);
    end

    % Prefer the most specific exact/short prompt match.
    exact = {};
    for k = 1:numel(matches)
        prm = dp.(matches{k});
        if strcmpi(strtrim(string(prm.Prompt)),strtrim(string(needle)))
            exact{end+1} = matches{k}; %#ok<AGROW>
        end
    end
    if numel(exact) == 1
        field = exact{1};
    elseif numel(matches) == 1
        field = matches{1};
    else
        % For "Motion", select the Z Revolute Primitive actuation parameter.
        zmatch = matches(contains(lower(string(matches)),'rz') | ...
                         contains(lower(string(matches)),'zrevolute'));
        if numel(zmatch) == 1
            field = zmatch{1};
        else
            error('Ambiguous parameter prompt "%s" on %s: %s', ...
                  needle,blk,strjoin(matches,', '));
        end
    end

    set_param(blk,field,value);
end

% Helper: attempt a parameter assignment using known common mask names.
function trySet(blk,param,value)
    try, set_param(blk,param,value); catch, end
end

% Helper: add a static solid anchored to World through a Weld Joint.
function addStaticBrick(mdl,name,xyz,dims,screenPos)
    tr = [name '_Position'];
    wj = [name '_Weld'];
    sb = [name '_Solid'];
    addPlacedTransform(mdl,tr,xyz,screenPos+[0 0 0 0]);
    add_block('sm_lib/Joints/Weld Joint',[mdl '/' wj], ...
        'Position',toRect(shiftPos(screenPos,100,0)));
    add_block('sm_lib/Body Elements/Brick Solid',[mdl '/' sb], ...
        'Position',toRect(shiftPos(screenPos,220,0)));
    % Set brick dimensions where the block exposes the parameter.
    trySet([mdl '/' sb],'dimensions',mat2str(dims));
    % Connect World -> transform -> weld -> brick
    simscape.addConnection([mdl '/World_Frame'],'W',[mdl '/' tr],'B');
    simscape.addConnection([mdl '/' tr],'F',[mdl '/' wj],'B');
    simscape.addConnection([mdl '/' wj],'F',[mdl '/' sb],'R');
end

% Helper: create an animated cylinder attached to a revolute joint.
function addRotatingCylinder(mdl,name,xyz,radius,length,omega,screenPos)
    tr = [name '_Position'];
    jn = [name '_Revolute'];
    cy = [name '_Cylinder'];
    ps = [name '_Motion_Profile'];

    addPlacedTransform(mdl,tr,xyz,screenPos);
    add_block('sm_lib/Joints/Revolute Joint',[mdl '/' jn], ...
        'Position',toRect(shiftPos(screenPos,105,0)));
    add_block('sm_lib/Body Elements/Cylindrical Solid',[mdl '/' cy], ...
        'Position',toRect(shiftPos(screenPos,215,0)));
    add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', ...
        [mdl '/' ps],'Position',toRect(shiftPos(screenPos,105,105)));

    % Geometry parameters. If a release uses different parameter names,
    % the default cylinder remains visible and can be edited manually.
    trySet([mdl '/' cy],'radius',num2str(radius));
    trySet([mdl '/' cy],'length',num2str(length));

    % Revolute Joint motion is prescribed by a physical signal.
    % Configure the Z Revolute Primitive motion actuation through its dialog parameter.
    setPrompt([mdl '/' jn],'Motion','Provided by Input');

    % PS Sine Wave creates a smooth angular motion profile.
    trySet([mdl '/' ps],'amplitude','25 deg');
    trySet([mdl '/' ps],'frequency_spec','foundation.enum.frequencySpec.angular');
    trySet([mdl '/' ps],'frequency_angular',num2str(omega));
    trySet([mdl '/' ps],'phase','0 rad');

    simscape.addConnection([mdl '/World_Frame'],'W',[mdl '/' tr],'B');
    simscape.addConnection([mdl '/' tr],'F',[mdl '/' jn],'B');
    simscape.addConnection([mdl '/' jn],'F',[mdl '/' cy],'R');
    simscape.addConnection([mdl '/' ps],'O',[mdl '/' jn],'q');
end

