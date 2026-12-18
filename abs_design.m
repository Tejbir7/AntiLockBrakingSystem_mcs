function D = abs_design(P)
% ABS_DESIGN  Pole placement, LQR and observer design on the frozen linear model.
v0 = P.v0;
[A,B,C] = abs_lin(v0,P);
D.v0 = v0;  D.A = A;  D.B = B;  D.C = C;
% fast 2-state subsystem [dw; dTb]; vehicle speed is the slow (almost frozen) parameter
D.A2 = A(2:3,2:3);  D.B2 = B(2:3);
D.K2 = place(D.A2, D.B2, [-20 -35]);               % proportional state feedback
% augmented with the integral of the wheel-speed (= slip) error
D.Aa = [D.A2, zeros(2,1); 1 0 0];  D.Ba = [D.B2; 0];
D.poles_pp = [-10 -25 -40];
D.K_pp = place(D.Aa, D.Ba, D.poles_pp);
D.Q = diag([1 1e-4 100]);  D.Rr = 1e-3;
[D.K_lqr, D.P_lqr, D.poles_lqr] = lqr(D.Aa, D.Ba, D.Q, D.Rr);
% observer for [w; Tb]; accelerometer is a known input, vehicle speed = integral of acceleration
Ao = [0 -1/P.J; 0 -1/P.tau];  Co = [1 0];
D.Lo = place(Ao', Co', [-60 -80])';                % 2x1
D.Ao_cl = [-D.Lo(1) -1/P.J; -D.Lo(2) -1/P.tau];
D.Bo_cl = [-P.R*P.m/P.J, 0, D.Lo(1); 0, 1/P.tau, D.Lo(2)];
end
