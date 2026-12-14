function xy = sim3d_sprocket(N, rp, toothDepth)
%SIM3D_SPROCKET Profil sproket rantai dengan gigi pendek dan lembah lebar.
% Berbeda dari spur gear: profil dibuat dangkal untuk visualisasi rantai.
if nargin < 3 || isempty(toothDepth), toothDepth = 0.012; end
if N < 6 || rp <= 0 || toothDepth <= 0 || toothDepth >= 0.2*rp
    error('Parameter sproket tidak valid.');
end
p=2*pi/N;
% Gigi pendek dan membulat secara poligonal; tidak memakai profil gear penuh.
off=[-0.50 -0.36 -0.25 -0.17 0.17 0.25 0.36 0.50]*p;
r=[rp-toothDepth rp-toothDepth rp+0.55*toothDepth rp+toothDepth ...
   rp+toothDepth rp+0.55*toothDepth rp-toothDepth rp-toothDepth];
xy=zeros(8*N,2); q=1;
for k=0:N-1
    a=k*p+off;
    xy(q:q+7,:)=[r(:).*cos(a(:)),r(:).*sin(a(:))];
    q=q+8;
end
end
