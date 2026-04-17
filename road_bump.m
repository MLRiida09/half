function zg = road_disturbance(t)

% -------------------------------
% Parameters
% -------------------------------
h = 0.05;     % bump height (m)
T = 0.5;      % bump duration (s)
t0 = 4;       % start time (s)

% -------------------------------
% Half-sine bump
% -------------------------------
if t >= t0 && t <= t0 + T
    zg = (h/2) * (1 - cos(2*pi*(t - t0)/T));
else
    zg = 0;
end

end