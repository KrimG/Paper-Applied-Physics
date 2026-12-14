function xy = sim3d_gear(type, N, rp, module, rOut)
%SIM3D_GEAR Profil roda gigi eksternal/internal untuk Simscape Extruded Solid.
% type='ext' untuk sun/planet/sprocket; type='ring' untuk ring gear internal.
% N = jumlah gigi, rp = radius pitch, module = tinggi radial gigi.
% Profil dibuat dengan flank bertingkat dan ujung gigi rata/terpotong agar
% tidak menghasilkan bilah segitiga runcing seperti geometri lama.
if nargin < 4 || isempty(module), module = 2*rp/N; end
if N < 6 || rp <= 0 || module <= 0
    error('Parameter sim3d_gear tidak valid.');
end
pitch = 2*pi/N;
% Lebar dasar gigi 58% pitch dan lebar puncak 30% pitch.
off = [-0.50 -0.34 -0.22 -0.15 0.15 0.22 0.34 0.50] * pitch;
if strcmpi(type,'ext')
    rRoot = max(rp - 1.25*module, 0.35*rp);
    rTip  = rp + module;
    rad = [rRoot rRoot rTip rTip rTip rTip rRoot rRoot];
    xy = zeros(8*N,2);
    q = 1;
    for k=0:N-1
        a = k*pitch + off;
        xy(q:q+7,:) = [rad(:).*cos(a(:)), rad(:).*sin(a(:))];
        q=q+8;
    end
elseif strcmpi(type,'ring')
    if nargin < 5 || isempty(rOut), rOut = rp + 4*module; end
    % Pada ring internal, ujung gigi mengarah ke pusat (radius lebih kecil).
    rTip = rp - module;
    rRoot = rp + 1.25*module;
    rad = [rRoot rRoot rTip rTip rTip rTip rRoot rRoot];
    inner = zeros(8*N,2); q=1;
    for k=0:N-1
        a=k*pitch+off;
        inner(q:q+7,:)=[rad(:).*cos(a(:)),rad(:).*sin(a(:))];
        q=q+8;
    end
    % Batas luar melingkar + batas dalam bergigi membentuk annulus tertutup.
    nOuter=max(240,16*N);
    a=linspace(0,2*pi,nOuter+1).'; a(end)=[];
    outer=[rOut*cos(a),rOut*sin(a)];
    xy=[outer; inner(end,:); flipud(inner); outer(1,:)];
else
    error('type harus ''ext'' atau ''ring''.');
end
end
