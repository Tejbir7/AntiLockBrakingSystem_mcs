function [A,B,C] = abs_lin(v0,P)
% Linearisation about the nominal braking trajectory (slip = P.lam0), frozen at speed v0.
% States dx = [dv; dw; dTb]   input du = d(Tcmd)   output y = dw (wheel-speed sensor)
w0 = v0*(1-P.lam0)/P.R;
[~,d] = abs_friction(P.lam0,1,P);
dl_dv = P.R*w0/v0^2;   dl_dw = -P.R/v0;   k = P.m*P.g*P.R*d/P.J;
A = [-P.g*d*dl_dv, -P.g*d*dl_dw,  0;
      k*dl_dv,      k*dl_dw,     -1/P.J;
      0,            0,           -1/P.tau];
B = [0; 0; 1/P.tau];
C = [0 1 0];
end
