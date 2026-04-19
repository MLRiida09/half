function compare_TS_vs_nonlinear(tspan, x0)
% COMPARE_TS_VS_NONLINEAR
% Runs both:
%   1) Nonlinear half-car model
%   2) Takagi-Sugeno (TS) model
% Then compares results using separate figures (one plot per figure).
%
% Usage:
%   compare_TS_vs_nonlinear([0 10], zeros(8,1))
%   compare_TS_vs_nonlinear()

global ms muf mur kf kr ktf ktr bf br a b Iy k_nl v

%% ================= Default Inputs =================
if nargin < 1,  tspan = [0 10];     end
if nargin < 2,  x0    = zeros(8,1); end

%% ================= Simulation =================
fprintf('Running nonlinear model...\n');
opts = odeset('RelTol',1e-6,'AbsTol',1e-8);
[t_nl, x_nl] = ode45(@halfcar_nonlinear, tspan, x0, opts);

fprintf('Running TS model...\n');
[t_ts, x_ts] = halfcar_TS(tspan, x0);

%% ================= Interpolation =================
t_common = linspace(tspan(1), tspan(2), 2000)';

x_nl_i = interp1(t_nl, x_nl, t_common);
x_ts_i = interp1(t_ts, x_ts, t_common);

%% ================= Road Input =================
delay = (a + b) / v;
zf = arrayfun(@road_bump, t_common);
zr = arrayfun(@(tt) road_bump(tt - delay), t_common);

%% ================= Extract States =================
zs_nl = x_nl_i(:,1);   zs_ts = x_ts_i(:,1);
theta_nl = x_nl_i(:,3); theta_ts = x_ts_i(:,3);

zuf_nl = x_nl_i(:,5);  zuf_ts = x_ts_i(:,5);
zur_nl = x_nl_i(:,7);  zur_ts = x_ts_i(:,7);

def_f_nl = x_nl_i(:,1) + a*x_nl_i(:,3) - x_nl_i(:,5);
def_f_ts = x_ts_i(:,1) + a*x_ts_i(:,3) - x_ts_i(:,5);

def_r_nl = x_nl_i(:,1) - b*x_nl_i(:,3) - x_nl_i(:,7);
def_r_ts = x_ts_i(:,1) - b*x_ts_i(:,3) - x_ts_i(:,7);

ddz_nl = gradient(x_nl_i(:,2), t_common);
ddz_ts = gradient(x_ts_i(:,2), t_common);

ddtheta_nl = gradient(x_nl_i(:,4), t_common);
ddtheta_ts = gradient(x_ts_i(:,4), t_common);

%% ================= Errors =================
err_zs = abs(zs_ts - zs_nl) ./ (max(abs(zs_nl))+1e-12)*100;
err_theta = abs(theta_ts - theta_nl) ./ (max(abs(theta_nl))+1e-12)*100;
err_def_f = abs(def_f_ts - def_f_nl) ./ (max(abs(def_f_nl))+1e-12)*100;
err_def_r = abs(def_r_ts - def_r_nl) ./ (max(abs(def_r_nl))+1e-12)*100;

%% ================= Colors =================
c_nl = [0.85 0.33 0.10];
c_ts = [0.00 0.45 0.74];
c_err = [0.47 0.67 0.19];
c_rd = [0.3 0.3 0.3];
lw = 2;

%% ================= PLOTS =================

% ---- Body displacement ----
figure; 
plot(t_common, zs_nl*1e3, 'Color',c_nl,'LineWidth',lw); hold on
plot(t_common, zs_ts*1e3, '--','Color',c_ts,'LineWidth',lw);
title('Body displacement (z_s)');
ylabel('mm'); xlabel('Time (s)');
legend('Nonlinear','TS Fuzzy'); grid on

% ---- Pitch angle ----
figure;
plot(t_common, theta_nl*1e3, 'Color',c_nl,'LineWidth',lw); hold on
plot(t_common, theta_ts*1e3, '--','Color',c_ts,'LineWidth',lw);
title('Pitch angle');
ylabel('mrad'); xlabel('Time (s)');
legend('Nonlinear','TS Fuzzy'); grid on

% ---- Front suspension ----
figure;
plot(t_common, def_f_nl*1e3, 'Color',c_nl,'LineWidth',lw); hold on
plot(t_common, def_f_ts*1e3, '--','Color',c_ts,'LineWidth',lw);
title('Front suspension deflection');
ylabel('mm'); xlabel('Time (s)');
legend('Nonlinear','TS Fuzzy'); grid on

% ---- Rear suspension ----
figure;
plot(t_common, def_r_nl*1e3, 'Color',c_nl,'LineWidth',lw); hold on
plot(t_common, def_r_ts*1e3, '--','Color',c_ts,'LineWidth',lw);
title('Rear suspension deflection');
ylabel('mm'); xlabel('Time (s)');
legend('Nonlinear','TS Fuzzy'); grid on

% ---- Front wheel ----
figure;
plot(t_common, zuf_nl*1e3, 'Color',c_nl,'LineWidth',lw); hold on
plot(t_common, zuf_ts*1e3, '--','Color',c_ts,'LineWidth',lw);
title('Front wheel displacement');
ylabel('mm'); xlabel('Time (s)');
legend('Nonlinear','TS Fuzzy'); grid on

% ---- Rear wheel ----
figure;
plot(t_common, zur_nl*1e3, 'Color',c_nl,'LineWidth',lw); hold on
plot(t_common, zur_ts*1e3, '--','Color',c_ts,'LineWidth',lw);
title('Rear wheel displacement');
ylabel('mm'); xlabel('Time (s)');
legend('Nonlinear','TS Fuzzy'); grid on

% ---- Body acceleration ----
figure;
plot(t_common, ddz_nl, 'Color',c_nl,'LineWidth',lw); hold on
plot(t_common, ddz_ts, '--','Color',c_ts,'LineWidth',lw);
title('Body acceleration');
ylabel('m/s^2'); xlabel('Time (s)');
legend('Nonlinear','TS Fuzzy'); grid on

% ---- Pitch acceleration ----
figure;
plot(t_common, ddtheta_nl, 'Color',c_nl,'LineWidth',lw); hold on
plot(t_common, ddtheta_ts, '--','Color',c_ts,'LineWidth',lw);
title('Pitch acceleration');
ylabel('rad/s^2'); xlabel('Time (s)');
legend('Nonlinear','TS Fuzzy'); grid on

% ---- Road input ----
figure;
plot(t_common, zf*1e3, 'Color', c_rd, 'LineWidth', lw); hold on
plot(t_common, zr*1e3, ':', 'Color', c_rd, 'LineWidth', lw);

title('Road disturbance input');
xlabel('Time (s)');
ylabel('Road displacement (mm)');

legend('Front $z_f$', 'Rear $z_r$', 'Location', 'best', 'Interpreter', 'latex');

grid on
box off

% ---- Errors ----
figure;
plot(t_common, err_zs, 'LineWidth',lw); hold on
plot(t_common, err_theta, 'LineWidth',lw);
plot(t_common, err_def_f, 'LineWidth',lw);
plot(t_common, err_def_r, 'LineWidth',lw);
title('Relative error (%)');
xlabel('Time (s)');
legend('z_s','theta','front','rear');
grid on

%% ================= Console Summary =================
fprintf('\n=== Max Relative Errors ===\n');
fprintf('z_s     : %.3f %%\n', max(err_zs));
fprintf('theta   : %.3f %%\n', max(err_theta));
fprintf('front   : %.3f %%\n', max(err_def_f));
fprintf('rear    : %.3f %%\n', max(err_def_r));

end