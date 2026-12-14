% PREVIEW_GEARBOX - pratinjau 2D susunan planetary gearbox sebelum Simscape.
clear; close all; clc;
P=conveyor_prm(); m=0.0045;
figure('Color','w','Name','Planetary Gearbox - Geometry Preview'); hold on; axis equal; grid on;
colors={[0.95 0.72 0.12],[0.92 0.42 0.12],[0.55 0.58 0.62]};
for stage=1:2
    Ns=P.Ns1; Nr=P.Nr1; Np=(Nr-Ns)/2;
    rs=m*Ns/2; rp=m*Np/2; rr=m*Nr/2; rc=rs+rp;
    ang=linspace(0,2*pi,3+1); ang(end)=[];
    % Plot ring boundary and sun/planet tooth outlines at their real centers.
    xy=sim3d_gear('ring',Nr,rr,m,rr+0.035);
    plot(xy(:,1),xy(:,2),'Color',colors{3},'LineWidth',1.2);
    xy=sim3d_gear('ext',Ns,rs,m); plot(xy(:,1),xy(:,2),'Color',colors{1},'LineWidth',1.2);
    for j=1:3
        c=rc*[cos(ang(j)) sin(ang(j))];
        xy=sim3d_gear('ext',Np,rp,m);
        plot(xy(:,1)+c(1),xy(:,2)+c(2),'Color',colors{2},'LineWidth',1.2);
    end
    title('Planetary gearbox: sun 24T, planet 36T, ring 96T');
    xlabel('X (m)'); ylabel('Y (m)');
end
