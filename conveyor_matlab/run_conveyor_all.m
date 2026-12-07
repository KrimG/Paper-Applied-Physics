function R = run_conveyor_all(engine, scenarios, configs, do_plot)
%RUN_CONVEYOR_ALL  Jalankan skenario 1..5 x konfigurasi A/B/C, hitung metrik, plot.
%
%   R = run_conveyor_all('simulink')              % memakai conveyor_sim.slx
%   R = run_conveyor_all('ode')                   % ode15s murni MATLAB (tanpa Simulink)
%   R = run_conveyor_all('ode', 4, 'ABC')         % hanya skenario 4
%
%  Konfigurasi (Bagian 3.11):
%   A: PID tetap, tanpa limiter     B: PID tetap + limiter
%   C: Adaptive PID (gain scheduling) + limiter
if nargin < 1 || isempty(engine),    engine = 'simulink'; end
if nargin < 2 || isempty(scenarios), scenarios = 1:5;     end
if nargin < 3 || isempty(configs),   configs = 'ABC';     end
if nargin < 4 || isempty(do_plot),   do_plot = true;      end

clear conveyor_dynamics               % muat ulang parameter dari conveyor_prm.m
cfgtab.A = [0 0];  cfgtab.B = [1 0];  cfgtab.C = [1 1];   % [limiter adaptive]
mdl = 'conveyor_sim';
if strcmpi(engine, 'simulink')
    if ~exist([mdl '.slx'], 'file'), build_conveyor_simulink(mdl); end
    load_system(mdl);
end

rows = {};
for s = scenarios
    S = conveyor_scn(s);
    x0 = conveyor_x0(s);
    for c = configs
        fl = cfgtab.(c);
        fprintf('Skenario %d (%s), konfigurasi %s ... ', s, S.name, c);  tic
        switch lower(engine)
            case 'simulink'
                in = Simulink.SimulationInput(mdl);
                in = in.setVariable('scn_id', s);
                in = in.setVariable('cfg_limiter', fl(1));
                in = in.setVariable('cfg_adaptive', fl(2));
                in = in.setVariable('x0', x0);
                in = in.setModelParameter('StopTime', num2str(S.T));
                out = sim(in);
                tsx = out.get('x_log');  tsy = out.get('y_log');
                t = tsx.Time(:);
                X = orient(tsx.Data, numel(t));
                Y = orient(tsy.Data, numel(t));
            case 'ode'
                f = @(t,x) odefun(t, x, fl(1), fl(2), s);
                opts = odeset('RelTol',1e-6,'AbsTol',1e-8,'MaxStep',2e-3);
                [t, X] = ode15s(f, 0:2e-3:S.T, x0, opts);
                Y = zeros(numel(t), 19);
                for k = 1:numel(t)
                    [~, yk] = conveyor_dynamics(t(k), X(k,:).', fl(1), fl(2), s);
                    Y(k,:) = yk.';
                end
            otherwise
                error('engine harus ''simulink'' atau ''ode''');
        end
        m = conveyor_metrics(t, X, Y, s);
        R(s).(c) = struct('t', t, 'X', X, 'Y', Y, 'm', m); %#ok<AGROW>
        R(s).name = S.name;
        fprintf('%.1f s\n', toc);
        rows(end+1,:) = {s, c, m.T_peak_gb_Nm, m.T_peak_gb_pu, m.Te_peak_Nm, ...
            m.F_chain_max_kN, m.dev_speed_max, m.dev_speed_rms, m.K_gamma_max, ...
            m.K_gamma_mean, m.t_recovery_s, m.E_mech_MJ, m.E_elec_MJ, m.E_slip_kJ}; %#ok<AGROW>
    end
end

T = cell2table(rows, 'VariableNames', {'Skenario','Konfigurasi','Tpeak_gb_Nm', ...
    'Tpeak_gb_pu','Te_peak_Nm','Fchain_max_kN','dev_kec_max','dev_kec_rms', ...
    'Kgamma_max','Kgamma_mean','t_pulih_s','E_mech_MJ','E_elec_MJ','E_slip_kJ'});
disp(T);
writetable(T, 'hasil_metrik.csv');
fprintf('Metrik disimpan di hasil_metrik.csv\n');
assignin('base', 'hasil_tabel', T);

if do_plot
    for s = scenarios, plot_conveyor_results(R, s, configs); end
end
end

function dx = odefun(t, x, lim, ad, s)
dx = conveyor_dynamics(t, x, lim, ad, s);
end

function D = orient(D, n)
D = squeeze(D);
if size(D,1) ~= n, D = D.'; end
end
