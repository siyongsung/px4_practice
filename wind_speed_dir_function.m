clear; clc; close all;
m = 1.9;    g = 9.81;   rho = 1.225;    CdA = 0.083;

data = readtable("Thesis\THESIS_FINAL\sweep 18개\nmpc_fan80_prevOFF_intON_run06_20260911_154919.csv", 'NumHeaderLines', 1);

t = data.t;
vx = data.vx;   vy = data.vy;   vz = data.vz;

ax = gradient(vx, t);
ay = gradient(vy, t);
az = gradient(vz, t);

phi = deg2rad(data.roll);
th  = deg2rad(data.pitch);
psi = deg2rad(data.yaw);
T   = data.T_raw;

calm = t >= 1 & t <= 3;
phi = phi - mean(phi(calm));
th  = th  - mean(th(calm));
T   = T*(m*g/mean(T(calm)));

n = numel(t);
speed = zeros(n, 1);
direction = zeros(n, 1);

for i = 1:n
    v = [vx(i); vy(i); vz(i)];
    a = [ax(i); ay(i); az(i)];
    [speed(i), direction(i)] = estimate_wind(v, a, phi(i), th(i), psi(i), T(i), m, g, rho, CdA);
end

figure;
plot(t, speed); hold on; plot(t, -data.wind_true);
grid on; ylabel('wind speed (m/s)'); legend('estimated', 'fan schedule', 'Location', 'best');

function [speed, direction] = estimate_wind(v, a, phi, th, psi, T, m, g, rho, CdA)
    a_thrust = (T/m)*[-(cos(phi)*sin(th)*cos(psi) + sin(phi)*sin(psi));
                      -(cos(phi)*sin(th)*sin(psi) - sin(phi)*cos(psi));
                        cos(phi)*cos(th)];
    a_drag = a - a_thrust - [0; 0; -g];
    k  = 0.5*rho*CdA/m;
    vr = -a_drag/norm(a_drag)*sqrt(norm(a_drag)/k);
    w  = v - vr;
    speed     = norm(w(1:2));
    direction = atan2d(-w(2), -w(1));
end

%{
interp1(t, speed, 15)
interp1(t, direction, 15)
%}
