function P = abs_get_params()
% ABS_GET_PARAMS  All constants of the quarter-car ABS project (SI units, time in seconds).
P.m   = 250;      % quarter-vehicle mass [kg]
P.J   = 1.0;      % wheel inertia [kg m^2]
P.R   = 0.3;      % wheel radius [m]
P.g   = 9.81;     % gravity [m/s^2]
P.tau = 0.04;     % brake-modulator (hydraulic) lag [s]
% Burckhardt tyre-road friction  mu = c1(1-exp(-c2*lam)) - c3*lam      rows: dry, wet, snow
P.roads = [1.2801 23.99  0.5200;
           0.8570 33.822 0.3470;
           0.1946 94.129 0.0646];
P.lam0  = 0.2;                                  % target slip (just past the dry peak at ~0.17)
mu0     = abs_friction(P.lam0,1,P);
P.mu0   = mu0;
% brake torque that keeps slip constant (lam_dot = 0) on dry road at lam0
P.Tb0   = P.g*P.mu0*(P.J*(1-P.lam0)/P.R + P.R*P.m);
P.Tmax  = 1800;   % maximum brake torque [N m]
P.vinit = 30;     % speed when ABS engages [m/s]
P.vhand = 5;      % ABS hands over / simulation stops below this speed [m/s]
P.v0    = 15;     % speed at which the controller is designed (frozen linearisation)
P.zlim  = 2;      % limit of the integral state (anti-windup)
P.relay_h = 0.04; P.relay_lo = 0; P.relay_hi = 1800;   % relay-ABS hysteresis and levels
P.sig_w = 0.1;    % wheel-speed sensor noise [rad/s]
P.sig_a = 0.1;    % accelerometer noise [m/s^2]
P.bias_a = 0.05;  % accelerometer bias [m/s^2]
end
