function mdl = run_simscape_3d_gui(scenarioId, cfg)
%RUN_SIMSCAPE_3D_GUI Build the supplied Simscape Multibody conveyor model.
% This opens the native Mechanics Explorer model; the embedded Python tab
% provides the in-GUI kinematic replay of the same conveyor dynamics.
if nargin < 1, scenarioId = 4; end
if nargin < 2, cfg = 'C'; end
here = fileparts(mfilename('fullpath'));
projectRoot = fileparts(fileparts(here));
addpath(fullfile(projectRoot, 'conveyor_matlab'));
addpath(here);
clear sim3d_data sim3d_gear sim3d_sprocket sim3d_path
rehash;
mdl = build_sim3d(scenarioId, cfg, false);
fprintf('Simscape Multibody model built: %s.slx\n', mdl);
end
