function mdl = build_sim3d(scn, cfg, doSim)
%BUILD_SIM3D  Bangun model Simscape Multibody 3D untuk satu skenario.
%   build_sim3d(4,'C')         bangun + jalankan (Mechanics Explorer)
%   build_sim3d(4,'C',false)   bangun saja
%   Butuh: Simulink, Simscape, Simscape Multibody.
if nargin < 1, scn = 4;      end
if nargin < 2, cfg = 'C';    end
if nargin < 3, doSim = true; end

fprintf('Menghitung dinamika skenario %d konfigurasi %s ...\n', scn, upper(cfg));
D = sim3d_data(scn, cfg);
disp(D.m);

mdl = sprintf('Konveyor3D_S%d_%s', D.scn, D.cfg);
load_system('simulink');  load_system('sm_lib');  load_system('nesl_utility');
if bdIsLoaded(mdl), close_system(mdl,0); end
if exist([mdl '.slx'],'file'), delete([mdl '.slx']); end
new_system(mdl);
C.mdl = mdl;
C.hws = get_param(mdl,'ModelWorkspace');   % data gerak ikut tersimpan di .slx
C.t = D.t;
C.count = containers.Map('KeyType','char','ValueType','double');

P = D.P;  g = D.g;
grey=[.55 .57 .60]; dark=[.22 .23 .26]; steel=[.75 .77 .80]; yellow=[.95 .75 .10];
blue=[.15 .45 .85]; orange=[.92 .45 .10]; green=[.25 .70 .35]; red=[.85 .15 .15];
brown=[.45 .30 .18];

% ================= DASAR =================
[C, w]  = blk(C,'sm_lib/Frames and Transforms/World Frame','World');
world = w.RConn(1);
[C, mc] = blk(C,'sm_lib/Utilities/Mechanism Configuration','Gravitasi');
set_param([mdl '/Gravitasi'],'GravityVector','[0 0 -9.81]');
[C, sc] = blk(C,'nesl_utility/Solver Configuration','Solver');
link(C, world, mc.RConn(1));
link(C, world, sc.RConn(1));
% Kerangka mesin: X = arah konveyor, Y = atas, Z = sumbu poros
[C, M] = tf(C, world, [0 0 0], '+X', 90);

% ================= RANGKA STATIS =================
L = g.L;
C = brick(C, M, [L/2 -0.72  0],    [L+1.6 0.08 1.0], dark,  1);
C = brick(C, M, [L/2  0.07  0],    [L-0.45 0.03 0.56], grey, 0.55);   % deck atas
for xs = [0.25, L/2, L-0.25]
    for zs = [-0.38 0.38]
        C = brick(C, M, [xs -0.43 zs], [0.08 0.50 0.06], grey, 1);
    end
end

% ================= MOTOR =================
C = cyl(C, M, [0 0 -1.32], 0.17, 0.34, blue, 0.35);          % rumah stator
C = brick(C, M, [0 -0.43 -1.32], [0.40 0.50 0.34], grey, 1);  % dudukan
[C, rot] = joint(C, M, 'Revolute', D.th_m);
C = cyl(C, rot, [0 0 -1.30], 0.09, 0.30, steel, 1);
C = cyl(C, rot, [0 0 -1.06], 0.03, 0.22, steel, 1);
C = brick(C, rot, [0.06 0 -1.49], [0.14 0.03 0.02], red, 1);  % penanda putaran

% ================= GEARBOX PLANET 2 TINGKAT (ring tetap) =================
mg = 0.0045;                                       % modul visual [m]
Ns = P.Ns1;  Nr = P.Nr1;  Np = (Nr - Ns)/2;
rs = mg*Ns/2;  rpl = mg*Np/2;  rr = mg*Nr/2;  rc = rs + rpl;
th_c1  = D.th_m/P.i1;
stages = {-0.90, D.th_m, th_c1; -0.66, th_c1, D.th_c};
for k = 1:2
    z = stages{k,1};  ths = stages{k,2};  thc = stages{k,3};
    C = extr(C, M, [0 0 z], sim3d_gear('ring',Nr,rr,0.005,rr+0.035), 0.08, grey, 0.30);
    C = brick(C, M, [0 -0.47 z], [0.20 0.42 0.08], grey, 1);
    [C, sun] = joint(C, M, 'Revolute', ths);
    C = extr(C, sun, [0 0 z], sim3d_gear('ext',Ns,rs,0.0042), 0.08, yellow, 1);
    C = brick(C, sun, [0.02 0 z+0.045], [0.05 0.012 0.008], red, 1);
    [C, car] = joint(C, M, 'Revolute', thc);
    C = cyl(C, car, [0 0 z+0.065], 0.045, 0.03, blue, 1);
    for j = 0:2
        a = 2*pi*j/3;  pos = [rc*cos(a), rc*sin(a), z];
        C = brick(C, car, [pos(1:2)/2, z+0.065], [rc 0.03 0.02], blue, 1, a*180/pi);
        C = cyl(C, car, [pos(1:2), z+0.035], 0.016, 0.09, steel, 1);
        [C, at] = tf(C, car, pos, '+Z', 0);
        [C, pl] = joint(C, at, 'Revolute', -(Ns/Np)*(ths - thc));
        a0 = a*(1 + Ns/Np) + pi/Np;               % fase awal agar gigi berpasangan
        [C, pf] = tf(C, pl, [0 0 0], '+Z', a0*180/pi);
        C = extr(C, pf, [0 0 0], sim3d_gear('ext',Np,rpl,0.0042), 0.075, orange, 1);
        C = brick(C, pf, [0.035 0 0.041], [0.05 0.012 0.006], dark, 1);
    end
end

% ================= PEMBATAS TORSI (dua piringan) =================
[C, hub] = joint(C, M, 'Revolute', D.th_c);
C = cyl(C, hub, [0 0 -0.52], 0.14, 0.04, orange, 1);
C = brick(C, hub, [0.10 0 -0.545], [0.07 0.025 0.012], dark, 1);
[C, out] = joint(C, M, 'Revolute', D.th_s);
C = cyl(C, out, [0 0 -0.47], 0.15, 0.04, blue, 1);
C = brick(C, out, [0.115 0 -0.47], [0.07 0.025 0.05], dark, 1);

% ================= SPROKET PENGGERAK DAN EKOR =================
C = cyl(C, out, [0 0 -0.09], 0.035, 0.76, steel, 1);
spk = sim3d_sprocket(P.Z, g.Rp, 0.012);
[C, idlW] = tf(C, M, [L 0 0], '+Z', 0);
[C, idlR] = joint(C, idlW, 'Revolute', D.th_s);
C = cyl(C, idlR, [0 0 0], 0.035, 0.76, steel, 1);
for zs = [-0.25 0.25]
    C = extr(C, out,  [0 0 zs], spk, 0.04, yellow, 1);
    C = extr(C, idlR, [0 0 zs], spk, 0.04, yellow, 1);
    C = brick(C, M, [L -0.36 zs*1.6], [0.08 0.66 0.06], grey, 1);
end
C = brick(C, out, [0.03 0 0.30], [0.09 0.02 0.02], red, 1);  % tanda ujung poros

% ================= FLIGHT BAR RANTAI =================
for i = 1:g.n
    [C, a1] = tf(C, M, [0 0 0], '+Y', 90);        % sumbu Z joint -> arah X
    [C, p1] = joint(C, a1, 'Prismatic', D.bx(:,i));
    [C, a2] = tf(C, p1, [0 0 0], '+Y', -90);
    [C, a3] = tf(C, a2, [0 0 0], '+X', -90);      % sumbu Z joint -> arah Y
    [C, p2] = joint(C, a3, 'Prismatic', D.by(:,i));
    [C, a4] = tf(C, p2, [0 0 0], '+X', 90);
    [C, rz] = joint(C, a4, 'Revolute', D.ba(:,i));
    col = dark;  if i == 1, col = red; end
    C = brick(C, rz, [0 0 0], [0.05 0.035 0.60], col, 1);
end

% ================= MATERIAL BEBAN GANGGUAN =================
dF = D.Y(:,19);
if max(dF) > 0
    lvl = min(dF/max(dF), 1);
    yb  = 0.85 - (0.85 - 0.19)*lvl;               % turun saat beban naik
    [C, a0] = tf(C, M, [0.55*L 0 0], '+X', -90);
    [C, pm] = joint(C, a0, 'Prismatic', yb);
    [C, bm] = tf(C, pm, [0 0 0], '+X', 90);
    C = brick(C, bm, [0 0 0], [0.55 0.20 0.42], brown, 1);
end

% ================= INDIKATOR BATANG (di belakang konveyor) =================
% kuning: torsi gearbox | biru: tegangan rantai | hijau: Kgamma | merah: error
val = [abs(D.Y(:,2))/25000, D.Y(:,4)/130e3, (D.Y(:,11)-1)/2, abs(D.Y(:,9))/10];
cols = {yellow, blue, green, red};
for i = 1:4
    xg = 0.9 + 0.45*(i-1);
    C = brick(C, M, [xg 0.75 -0.55], [0.03 1.0 0.03], grey, 1);
    [C, a0] = tf(C, M, [xg 0 -0.50], '+X', -90);
    [C, pg] = joint(C, a0, 'Prismatic', 0.25 + min(max(val(:,i),0),1));
    [C, bg] = tf(C, pg, [0 0 0], '+X', 90);
    C = brick(C, bg, [0 0 0], [0.22 0.07 0.07], cols{i}, 1);
end
C = brick(C, M, [0.9 0.25 + P.Tlim/25000, -0.55], [0.30 0.012 0.012], red, 1);

% ================= SCOPE SINYAL FISIKA =================
C = scope(C, 'Torsi Te Tgb Ttl (Nm)',  D.Y(:,1:3));
C = scope(C, 'Kecepatan ref motor',    D.Y(:,[8 15]));
C = scope(C, 'Tegangan rantai (N)',    D.Y(:,4:6));
C = scope(C, 'Gaya planet F1 F2 F3',   D.Y(:,12:14));
C = scope(C, 'Kgamma',                 D.Y(:,11));

set_param(mdl,'Solver','ode23t','StopTime',num2str(D.T),'MaxStep','0.01', ...
              'SimMechanicsOpenEditorOnUpdate','on');
save_system(mdl);
open_system(mdl);
fprintf('Tersimpan: %s.slx\n', mdl);
if doSim
    fprintf('Menjalankan simulasi 3D ...\n');
    sim(mdl);
    fprintf('Selesai. Putar ulang di Mechanics Explorer.\n');
end
end

% =====================================================================
function [C, name] = nm(C, base)
if ~isKey(C.count, base), C.count(base) = 0; end
C.count(base) = C.count(base) + 1;
name = sprintf('%s_%03d', base, C.count(base));
end

function [C, ph] = blk(C, src, name)
if ~isKey(C.count,'#'), C.count('#') = 0; end
n = C.count('#');  C.count('#') = n + 1;
x = 30 + 110*mod(n,14);  y = 30 + 75*floor(n/14);
add_block(src, [C.mdl '/' name], 'Position', [x y x+60 y+40]);
ph = get_param([C.mdl '/' name], 'PortHandles');
end

function link(C, a, b)
add_line(C.mdl, a, b, 'autorouting', 'off');
end

function [C, f] = tf(C, parent, xyz, ax, deg)
[C, name] = nm(C,'T');
[C, ph] = blk(C,'sm_lib/Frames and Transforms/Rigid Transform', name);
b = [C.mdl '/' name];
if deg ~= 0
    set_param(b,'RotationMethod','StandardAxis','RotationStandardAxis',ax, ...
                'RotationAngle',num2str(deg,12));
end
if any(xyz ~= 0)
    set_param(b,'TranslationMethod','Cartesian', ...
                'TranslationCartesianOffset',mat2str(xyz,8));
end
link(C, parent, ph.LConn(1));
f = ph.RConn(1);
end

function C = paint(C, parent, name, ph, col, alpha)
set_param([C.mdl '/' name],'GraphicDiffuseColor',mat2str(col), ...
                           'GraphicOpacity',num2str(alpha));
link(C, parent, ph.RConn(1));
end

function C = brick(C, parent, xyz, dim, col, alpha, rotz)
if nargin < 7, rotz = 0; end
[C, f] = tf(C, parent, xyz, '+Z', rotz);
[C, name] = nm(C,'Box');
[C, ph] = blk(C,'sm_lib/Body Elements/Brick Solid', name);
set_param([C.mdl '/' name],'BrickDimensions',mat2str(dim,8));
C = paint(C, f, name, ph, col, alpha);
end

function C = cyl(C, parent, xyz, r, len, col, alpha)
[C, f] = tf(C, parent, xyz, '+Z', 0);
[C, name] = nm(C,'Cyl');
[C, ph] = blk(C,'sm_lib/Body Elements/Cylindrical Solid', name);
set_param([C.mdl '/' name],'CylinderRadius',num2str(r),'CylinderLength',num2str(len));
C = paint(C, f, name, ph, col, alpha);
end

function C = extr(C, parent, xyz, section, len, col, alpha)
[C, f] = tf(C, parent, xyz, '+Z', 0);
[C, name] = nm(C,'Gear');
[C, ph] = blk(C,'sm_lib/Body Elements/Extruded Solid', name);
assignin(C.hws, [name '_xy'], section);
set_param([C.mdl '/' name],'ExtrusionCrossSection',[name '_xy'], ...
                           'ExtrusionLength',num2str(len));
C = paint(C, f, name, ph, col, alpha);
end

function [C, follower] = joint(C, base, type, q)
[C, jn] = nm(C, type);
[C, ~]  = blk(C, ['sm_lib/Joints/' type ' Joint'], jn);
b = [C.mdl '/' jn];
setMode(b, {'MotionActuationMode'}, 'InputMotion');
setMode(b, {'TorqueActuationMode','ForceActuationMode'}, ...
           {'ComputedTorque','ComputedForce'});
ph = get_param(b,'PortHandles');        % port input gerak muncul setelah set
link(C, base, ph.LConn(1));
follower = ph.RConn(1);

v = [jn '_q'];
assignin(C.hws, v, [C.t(:), q(:)]);
[C, fw] = blk(C,'simulink/Sources/From Workspace', [jn '_data']);
set_param([C.mdl '/' jn '_data'],'VariableName',v,'SampleTime','0', ...
          'Interpolate','on','OutputAfterFinalValue','Holding final value');
[C, cv] = blk(C,'nesl_utility/Simulink-PS Converter', [jn '_s2ps']);
c = [C.mdl '/' jn '_s2ps'];
unit = 'rad';  if strcmp(type,'Prismatic'), unit = 'm'; end
set_param(c,'Unit',unit);
set_param(c,'FilteringAndDerivatives','filter');
set_param(c,'SimscapeFilterOrder','2');
set_param(c,'InputFilterTimeConstant','0.002');
cv = get_param(c,'PortHandles');
add_line(C.mdl, fw.Outport(1), cv.Inport(1));
link(C, cv.RConn(1), ph.LConn(2));
end

function setMode(b, names, values)
if ~iscell(values), values = {values}; end
dp = fieldnames(get_param(b,'DialogParameters'));
for i = 1:numel(names)
    if any(strcmp(dp, names{i}))
        for k = 1:numel(values)
            try, set_param(b, names{i}, values{k}); return; catch, end
        end
    end
end
error(['Gagal mengatur %s pada blok %s.\nParameter yang tersedia:\n%s'], ...
      names{1}, b, strjoin(dp.', ', '));
end

function C = scope(C, title, data)
[C, name] = nm(C,'log');
assignin(C.hws, name, [C.t(:), data]);
[C, fw] = blk(C,'simulink/Sources/From Workspace', name);
set_param([C.mdl '/' name],'VariableName',name,'SampleTime','0');
[C, sp] = blk(C,'simulink/Sinks/Scope', title);
add_line(C.mdl, fw.Outport(1), sp.Inport(1));
end
