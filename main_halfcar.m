clc; clear; close all;

%% ================= PARAMETERS =================
global ms muf mur kf kr ktf ktr bf br a b Iy k_nl v

ms  = 300;     % sprung mass [kg]
muf = 40;      % front unsprung mass [kg]
mur = 40;      % rear unsprung mass [kg]

kf = 15000;    
kr = 15000;

ktf = 200000;
ktr = 200000;

bf = 1200;
br = 1200;

a = 1.2;
b = 1.6;

Iy = 600;

k_nl = 1e5;    % nonlinear stiffness
v = 10;

%% ================= SIMULATION =================
tspan = [0 10];
x0 = zeros(8,1);

[t, x] = ode45(@halfcar_nonlinear, tspan, x0);

%% ================= STATES =================
zs    = x(:,1);
dzs   = x(:,2);
theta = x(:,3);
dtheta= x(:,4);
zuf   = x(:,5);
dzuf  = x(:,6);
zur   = x(:,7);
dzur  = x(:,8);

%% ================= ROAD =================
zf = arrayfun(@road_bump, t);
delay = (a + b)/v;
zr = arrayfun(@(tt) road_bump(tt - delay), t);

%% ================= DERIVED =================
def_f = zs + a*theta - zuf;
def_r = zs - b*theta - zur;

acc_pitch = gradient(dtheta, t);

%% ================= PLOTS =================
color_blue = [0 0.45 0.74];

% 1?? Front body
figure
plot(t, zs,'Color',color_blue,'LineWidth',2);
grid on
title('Front body displacement (Zsf)')
xlabel('Time (s)')
ylabel('Displacement (m)')
legend('Nonlinear','Location','best')

% 2?? Rear body
figure
plot(t, zs,'Color',color_blue,'LineWidth',2);
grid on
title('Rear body displacement (Zsr)')
xlabel('Time (s)')
ylabel('Displacement (m)')
legend('Nonlinear','Location','best')

% 3?? Front wheel
figure
plot(t, zuf,'Color',color_blue,'LineWidth',2);
grid on
title('Front wheel displacement (Zuf)')
xlabel('Time (s)')
ylabel('Displacement (m)')
legend('Nonlinear','Location','best')

% 4?? Rear wheel
figure
plot(t, zur,'Color',color_blue,'LineWidth',2);
grid on
title('Rear wheel displacement (Zur)')
xlabel('Time (s)')
ylabel('Displacement (m)')
legend('Nonlinear','Location','best')

% 5?? Front suspension
figure
plot(t, def_f,'Color',color_blue,'LineWidth',2);
grid on
title('Front suspension deflection')
xlabel('Time (s)')
ylabel('Displacement (m)')
legend('Nonlinear','Location','best')

% 6?? Rear suspension
figure
plot(t, def_r,'Color',color_blue,'LineWidth',2);
grid on
title('Rear suspension deflection')
xlabel('Time (s)')
ylabel('Displacement (m)')
legend('Nonlinear','Location','best')

% 7?? Pitch acceleration
figure
plot(t, acc_pitch,'Color',color_blue,'LineWidth',2);
grid on
title('Pitch angular acceleration')
xlabel('Time (s)')
ylabel('rad/s^2')
legend('Nonlinear','Location','best')
% ========= 8?? Road disturbance =========
figure
plot(t, zf,'k','LineWidth',2);   % black color
grid on
title('Road disturbance (front input)')
xlabel('Time (s)')
ylabel('Zr (m)')
legend('Road input','Location','best')% ========= 8?? Road disturbance =========
figure
plot(t, zf,'k','LineWidth',2);   % black color
grid on
title('Road disturbance')
xlabel('Time (s)')
ylabel('Zr (m)')
legend('Road input','Location','best')