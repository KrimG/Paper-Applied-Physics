function [x, y, ang] = sim3d_path(s, g)
%SIM3D_PATH  Posisi dan orientasi pada lintasan rantai untuk panjang busur s.
%   Sproket penggerak di x = 0, sproket ekor di x = g.L, putaran CCW:
%   sisi atas bergerak menuju sproket penggerak (-x). Sudut ang kontinu.
lap = floor(s/g.per);
u   = s - lap*g.per;
a   = g.L;  b = pi*g.Rp;
x = zeros(size(s));  y = x;  ang = x;

k = u < a;                                   % sisi atas
x(k) = g.L - u(k);   y(k) = g.Rp;    ang(k) = pi;
k = u >= a & u < a+b;                        % melingkari sproket penggerak
p = pi/2 + (u(k)-a)/g.Rp;
x(k) = g.Rp*cos(p);  y(k) = g.Rp*sin(p);     ang(k) = p + pi/2;
k = u >= a+b & u < 2*a+b;                    % sisi bawah
x(k) = u(k) - a - b; y(k) = -g.Rp;   ang(k) = 2*pi;
k = u >= 2*a+b;                              % melingkari sproket ekor
p = -pi/2 + (u(k)-2*a-b)/g.Rp;
x(k) = g.L + g.Rp*cos(p);  y(k) = g.Rp*sin(p);  ang(k) = p + 5*pi/2;
ang = ang + 2*pi*lap;
end
