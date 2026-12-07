%% DIAGNOSE_SIMSCAPE_MULTIBODY_R2026B
% Run this in MATLAB R2026b and paste the complete Command Window output.
% It inspects the actual installed library block paths, dialog parameters,
% and port information. It does NOT create or modify any model.

clear; clc;

libs = {'sm_lib','fl_lib'};
for k = 1:numel(libs)
    try
        load_system(libs{k});
        fprintf('\n===== LIBRARY: %s =====\n', libs{k});
    catch ME
        fprintf('\nCANNOT LOAD %s: %s\n', libs{k}, ME.message);
    end
end

targets = {'Rigid Transform','World Frame','Mechanism Configuration', ...
           'Weld Joint','Revolute Joint','Brick Solid','Cylindrical Solid'};

for t = 1:numel(targets)
    name = targets{t};
    fprintf('\n\n========== %s ==========\n', name);

    found = {};
    try
        a = find_system('sm_lib','SearchDepth',Inf,'Name',name);
        found = [found; a(:)];
    catch
    end
    try
        a = find_system('fl_lib','SearchDepth',Inf,'Name',name);
        found = [found; a(:)];
    catch
    end

    found = unique(found,'stable');
    if isempty(found)
        fprintf('NOT FOUND in loaded sm_lib/fl_lib.\n');
        continue;
    end

    for b = 1:numel(found)
        blk = found{b};
        fprintf('\nBLOCK PATH: %s\n',blk);

        try
            dp = get_param(blk,'DialogParameters');
            f = fieldnames(dp);
            fprintf('DIALOG PARAMETERS:\n');
            for j = 1:numel(f)
                prm = dp.(f{j});
                prompt = '';
                if isfield(prm,'Prompt')
                    prompt = prm.Prompt;
                end
                fprintf('  %s  | prompt: %s\n',f{j},prompt);
            end
        catch ME
            fprintf('DialogParameters error: %s\n',ME.message);
        end

        try
            ph = get_param(blk,'PortHandles');
            fprintf('PORT HANDLE GROUPS:\n');
            groups = fieldnames(ph);
            for j = 1:numel(groups)
                vals = ph.(groups{j});
                if ~isempty(vals)
                    fprintf('  %s: %d port(s)\n',groups{j},numel(vals));
                end
            end
        catch ME
            fprintf('PortHandles error: %s\n',ME.message);
        end
    end
end

fprintf('\n\n===== END DIAGNOSTIC =====\n');
