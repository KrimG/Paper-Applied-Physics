function D = sim3d_data(scn, cfg)
%SIM3D_DATA  Selesaikan model dinamika konveyor lalu siapkan gerak untuk animasi 3D.
%   D = sim3d_data(scn, cfg)   scn = 1..5,  cfg = 'A', 'B', atau 'C'
%   Persamaan fisika TIDAK diubah: memakai conveyor_dynamics.m dari project.
if nargin < 1, scn = 4;  end
if nargin < 2, cfg = 'C'; end
cfg = upper(cfg);
switch cfg
    case 'A', lim = 0; ad = 0;
    case 'B', lim = 1; ad = 0;
    case 'C', lim = 1; ad = 1;
    otherwise, error('cfg harus A, B, atau C');
end
clear conveyor_dynamics
P = conveyor_prm();  S = conveyor_scn(scn);
opts = odeset('RelTol',1e-6,'AbsTol',1e-8,'MaxStep',2e-3);
[t, X] = ode15s(@(t,x) conveyor_dynamics(t,x,lim,ad,scn), 0:2e-3:S.T, ...
                conveyor_x0(scn), opts);
Y = zeros(numel(t),19);
for k = 1:numel(t)
    [~, yk] = conveyor_dynamics(t(k), X(k,:).', lim, ad, scn);
    Y(k,:) = yk.';
end
D.scn = scn;  D.cfg = cfg;  D.name = S.name;  D.T = S.T;  D.P = P;
D.t = t;  D.X = X;  D.Y = Y;
D.m = conveyor_metrics(t, X, Y, scn);

% Sudut putar [rad] = integral kecepatan sudut hasil simulasi
D.th_m = cumtrapz(t, Y(:,15));     % motor
D.th_c = cumtrapz(t, Y(:,17));     % carrier keluaran gearbox
D.th_s = cumtrapz(t, Y(:,16));     % sproket

% ---- geometri visual rantai (panjang dipendekkan agar terlihat)
g.n  = 32;                          % jumlah flight bar
g.Rp = P.Rp;
g.sp = 2*pi*g.Rp/4;                 % jarak antar bar = 1/4 keliling sproket
g.per = g.n*g.sp;
g.L  = (g.per - 2*pi*g.Rp)/2;       % jarak antar poros sproket (visual)
D.g = g;

nt = numel(t);
D.bx = zeros(nt,g.n);  D.by = D.bx;  D.ba = D.bx;
for i = 1:g.n
    s = (i-1)*g.sp + g.Rp*D.th_s;
    [D.bx(:,i), D.by(:,i), D.ba(:,i)] = sim3d_path(s, g);
end
end
