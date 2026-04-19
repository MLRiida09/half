 function dx = halfcar_nonlinear(t,x)

global ms muf mur kf kr ktf ktr bf br a b Iy k_nl v

%% STATES
zs    = x(1); dzs    = x(2);
theta = x(3); dtheta = x(4);
zuf   = x(5); dzuf   = x(6);
zur   = x(7); dzur   = x(8);

%% ROAD INPUT
zf = road_bump(t);
delay = (a + b)/v;
zr = road_bump(t - delay);

%% RELATIVE DISPLACEMENTS
df = zs + a*theta - zuf;
dr = zs - b*theta - zur;

df_dot = dzs + a*dtheta - dzuf;
dr_dot = dzs - b*dtheta - dzur;

%% NONLINEAR SUSPENSION FORCES
Fs_f = kf*df + k_nl*df^3 + bf*df_dot;
Fs_r = kr*dr + k_nl*dr^3 + br*dr_dot;

%% TIRE FORCES
Ft_f = ktf*(zuf - zf);
Ft_r = ktr*(zur - zr);

%% EQUATIONS OF MOTION
ddzs = (-Fs_f - Fs_r) / ms;

ddtheta = (-a*Fs_f + b*Fs_r) / Iy;

ddzuf = (Fs_f - Ft_f) / muf;

ddzur = (Fs_r - Ft_r) / mur;

%% OUTPUT
dx = zeros(8,1);

dx(1) = dzs;
dx(2) = ddzs;
dx(3) = dtheta;
dx(4) = ddtheta;
dx(5) = dzuf;
dx(6) = ddzuf;
dx(7) = dzur;
dx(8) = ddzur;

end