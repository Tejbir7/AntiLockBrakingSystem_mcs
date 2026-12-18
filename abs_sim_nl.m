function out = abs_sim_nl(ctrl, D, P, varargin)
% ABS_SIM_NL  Script version of the Simulink model (fixed-step RK4, same equations).
%   ctrl : 'pp' | 'lqr' | 'relay' | 'lock'
%   options (name,value): T, dt, road_sw, lam_init, load, seed
o = struct('T',4.0,'dt',5e-4,'road_sw',inf,'lam_init',P.lam0,'load',1.0,'seed',3);
for i = 1:2:numel(varargin), o.(varargin{i}) = varargin{i+1}; end
rng(o.seed);
dt = o.dt;  n = round(o.T/dt);
v = P.vinit;  w = P.vinit*(1-o.lam_init)/P.R;
if strcmp(ctrl,'lock'), Tb = P.Tmax; else, Tb = P.Tb0; end
vh = P.vinit;  wh = P.vinit*(1-P.lam0)/P.R;  Tbh = P.Tb0;     % estimator was already running
z = 0;  relay = P.relay_hi;  nw = 0;  na = 0;  dist = 0;
M = zeros(n,11);  k = 0;
for i = 1:n
    t = (i-1)*dt;
    road = 1 + (t >= o.road_sw);
    if mod(i-1, round(1e-3/dt)) == 0, nw = P.sig_w*randn;  na = P.sig_a*randn; end
    [~,~,~,ax] = plant_dyn([v w Tb],road,o.load,P);
    y  = w + nw;   am = ax + na + P.bias_a;               % sensors
    lamh = 1 - P.R*y/max(vh,0.5);
    switch ctrl
        case {'pp','lqr'}
            if strcmp(ctrl,'pp'), K = D.K_pp; else, K = D.K_lqr; end
            dw = wh - vh*(1-P.lam0)/P.R;   dT = Tbh - P.Tb0;
            u  = P.Tb0 - (K(1)*dw + K(2)*dT + K(3)*z);
            Tcmd = min(max(u,0),P.Tmax);
            z = min(max(z + dt*dw, -P.zlim), P.zlim);
        case 'relay'
            e = lamh - P.lam0;
            if e > P.relay_h, relay = P.relay_lo; elseif e < -P.relay_h, relay = P.relay_hi; end
            Tcmd = relay;
        case 'lock'
            Tcmd = P.Tmax;
        otherwise
            error('unknown controller %s', ctrl);
    end
    dvh = am;                                              % v_hat = integral of accelerometer
    dwh = (-P.R*P.m*am - Tbh)/P.J + D.Lo(1)*(y - wh);      % [w, Tb] Luenberger observer
    dTh = (Tcmd - Tbh)/P.tau     + D.Lo(2)*(y - wh);
    s = [v w Tb];  f = @(s) plant_f(s,Tcmd,road,o.load,P);
    k1 = f(s); k2 = f(s+dt/2*k1); k3 = f(s+dt/2*k2); k4 = f(s+dt*k3);
    s = s + dt/6*(k1+2*k2+2*k3+k4);
    v = s(1);  w = max(s(2),0);  Tb = s(3);
    vh = vh + dt*dvh;  wh = wh + dt*dwh;  Tbh = Tbh + dt*dTh;
    dist = dist + v*dt;
    k = k + 1;
    M(k,:) = [t v w (v-P.R*w)/v Tb Tcmd vh lamh dist Tbh wh];
    if v < P.vhand, break; end
end
M = M(1:k,:);
out = cell2struct(num2cell(M,1), {'t','v','w','lam','Tb','Tcmd','vh','lamh','dist','Tbh','wh'}, 2);
out.ctrl = ctrl;  out.stop_dist = M(end,9);  out.stop_time = M(end,1);
end

function [dv,dw,lam,ax] = plant_dyn(s,road,load,P)
v = max(s(1),0.5);  w = s(2);
lam = (v-P.R*w)/v;
mu  = abs_friction(lam,road,P);
ax = -P.g*mu;  dv = ax;
dw = (load*P.m*P.g*P.R*mu - s(3))/P.J;
end

function ds = plant_f(s,Tcmd,road,load,P)
[dv,dw,~,~] = plant_dyn(s,road,load,P);
ds = [dv dw (Tcmd-s(3))/P.tau];
end
