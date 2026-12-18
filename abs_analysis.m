%% ABS (anti-lock braking) - Modern Control Systems project: analysis and design
% Sections follow the syllabus: 1 state space, 2 pole placement + observers, 3 nonlinear analysis,
% 4 stability (Lyapunov, Popov), 5 optimal control (LQR). Needs Control System Toolbox.
clear; clc; close all;
P = abs_get_params();  D = abs_design(P);
out = 'abs_figures';  if ~exist(out,'dir'), mkdir(out); end
sv = @(f,name) saveas(f, fullfile(out,[name '.png']));

%% ===== SECTION 1: state-space model and linearisation =====
lam = linspace(0,1,500);
f1 = figure('Name','Friction'); hold on; grid on;
for r = 1:3, plot(lam, abs_friction(lam,r,P), 'LineWidth',1.6); end
lam_pk = log(P.roads(1,1)*P.roads(1,2)/P.roads(1,3))/P.roads(1,2);
plot(P.lam0, P.mu0, 'ko', 'MarkerFaceColor','k');  plot(lam_pk, abs_friction(lam_pk,1,P), 'r^','MarkerFaceColor','r');
xlabel('slip \lambda'); ylabel('\mu(\lambda)'); legend('dry','wet','snow','target \lambda_0=0.2','dry peak','Location','southeast');
title('Burckhardt tyre-road friction curves'); sv(f1,'01_friction');
fprintf('Dry peak slip = %.3f, mu0 = %.4f, dmu/dlam at lam0 = %.4f (negative: beyond the peak)\n', ...
    lam_pk, P.mu0, abs_lin_dmu(P));
fprintf('Nominal brake torque Tb0 = %.1f N m\n\n', P.Tb0);
disp('Linearised model at v0 = 15 m/s, states [dv dw dTb], input dTcmd, output dw:');
A = D.A; B = D.B; C = D.C;  disp(A); disp(B); disp(C);
fprintf('Open-loop poles vs speed (wheel mode is unstable, ~ 1/v):\n');
for v0 = [30 20 15 10 5]
    Av = abs_lin(v0,P);  fprintf('  v0=%2d m/s : %s\n', v0, mat2str(sort(real(eig(Av)))',4));
end

%% ===== SECTION 2: controllability, observability, pole placement, observers =====
fprintf('\n--- Controllability / observability ---\n');
fprintf('rank ctrb = %d, rank obsv = %d (n = 3)\n', rank(ctrb(A,B)), rank(obsv(A,C)));
ev = eig(A);
for i = 1:3
    fprintf('PBH  lambda = %8.3f : rank[lI-A, B] = %d,  rank[lI-A; C] = %d\n', real(ev(i)), ...
        rank([ev(i)*eye(3)-A, B]), rank([ev(i)*eye(3)-A; C]));
end
[V,~] = eig(A);  Bt = V\B;  Ct = C*V;
fprintf('Gilbert: |V\\B| = %s  (no zero entry -> controllable)\n', mat2str(abs(Bt)',3));
fprintf('Gilbert: |C*V| = %s  (no zero entry -> observable)\n', mat2str(abs(Ct),3));
fprintf('Factor cancellation: minimal order of G(s) = %d (3 -> no pole-zero cancellation)\n', ...
    order(minreal(ss(A,B,C,0),1e-6)));
% observability of vehicle speed from the wheel-speed sensor alone degrades at the friction peak
Pk = P;  lams = linspace(0.02,0.6,300);  sv_min = zeros(size(lams));
for i = 1:numel(lams)
    Pk.lam0 = lams(i);  [Ak,~,Ck] = abs_lin(D.v0,Pk);
    s = svd(obsv(Ak,Ck));  sv_min(i) = s(end)/s(1);
end
f2 = figure('Name','Observability'); semilogy(lams,sv_min,'LineWidth',1.6); grid on; hold on;
xline(lam_pk,'r--','friction peak');  xline(P.lam0,'k--','\lambda_0');
xlabel('operating slip'); ylabel('\sigma_{min}/\sigma_{max} of observability matrix');
title('Speed is (almost) unobservable from wheel speed alone at the friction peak'); sv(f2,'02_observability');

fprintf('\n--- State feedback by pole placement ---\n');
K3 = place(A,B,[-3 -20 -35]);                  % textbook 3-state design (for the separation check)
Kack = acker(D.A2,D.B2,[-20 -35]);  Kpl = place(D.A2,D.B2,[-20 -35]);
fprintf('Ackermann K = %s   place K = %s   (identical)\n', mat2str(Kack,5), mat2str(Kpl,5));
fprintf('Integral-augmented design: poles %s -> K_pp = %s\n', mat2str(D.poles_pp), mat2str(D.K_pp,5));

fprintf('\n--- Full-order and reduced-order observers (y = wheel speed) ---\n');
Lf = place(A',C',[-40 -50 -60])';
Acf = [A-B*K3, B*K3; zeros(3), A-Lf*C];
fprintf('Full-order: eig(A-BK) = %s, eig(A-LC) = %s\n  composite = %s\n', ...
    mat2str(sort(real(eig(A-B*K3)))',3), mat2str(sort(real(eig(A-Lf*C)))',3), mat2str(sort(real(eig(Acf)))',3));
ia = 2; ib = [1 3];
Aaa = A(ia,ia); Aab = A(ia,ib); Aba = A(ib,ia); Abb = A(ib,ib); Ba = B(ia); Bb = B(ib);
Lr = place(Abb',Aab',[-50 -60])';
Ar = Abb - Lr*Aab;  Fz = Ar*Lr + Aba - Lr*Aaa;  Gz = Bb - Lr*Ba;
Ta = zeros(3,1); Ta(ia) = 1;  Tb_ = zeros(3,2); Tb_(ib,:) = eye(2);
Ky = -(K3*(Ta+Tb_*Lr));  Kz = -(K3*Tb_);
Acr = [A+B*Ky*C, B*Kz; Fz*C+Gz*Ky*C, Ar+Gz*Kz];
fprintf('Reduced-order (2 states): observer poles %s\n  composite = %s  -> separation principle holds\n', ...
    mat2str(sort(real(eig(Ar)))',3), mat2str(sort(real(eig(Acr)))',3));
t = linspace(0,0.15,300);  e0 = [5; 3; 100];            % initial estimation error [dv dw dTb]
ef = zeros(size(t));  er = zeros(size(t));
for i = 1:numel(t)
    ef(i) = norm(expm((A-Lf*C)*t(i))*e0);
    eb = expm(Ar*t(i))*(e0(ib) - Lr*e0(ia));  er(i) = norm([eb; 0]);   % reduced: only 2 states estimated
end
f3 = figure('Name','Observer error'); semilogy(t,ef,t,er+eps,'LineWidth',1.6); grid on;
legend('full order (3 states)','reduced order (2 states)'); xlabel('time [s]'); ylabel('||estimation error||');
title('Observer error decay'); sv(f3,'03_observer_error');

%% ===== SECTION 3: nonlinear analysis =====
dl = linspace(-0.2,0.6,400);  [~,dmu0] = abs_friction(P.lam0,1,P);
mu_nl = abs_friction(P.lam0+dl,1,P) - P.mu0;  mu_lin = dmu0*dl;
ok = abs(mu_nl-mu_lin) < 0.05;                            % |friction error| < 0.05
f4 = figure('Name','Linearisation validity'); plot(dl,mu_nl,dl,mu_lin,'--','LineWidth',1.6); grid on;
xlabel('slip deviation \delta\lambda'); ylabel('\mu-\mu_0'); legend('nonlinear','linearised');
title('Validity range of the linearisation'); sv(f4,'04_linearisation_validity');
fprintf('\nLinearisation error in mu below 0.05 for dlam in [%.2f, %.2f]\n', min(dl(ok)), max(dl(ok)));

% phase portrait (lambda, Tb) with vehicle speed frozen at v0
v0 = D.v0;  kap = P.R^2*P.m/P.J;
rhs = @(x,cl) [ -(P.g*abs_friction(x(1),1,P)/v0)*((1-x(1))+kap) + (P.R/(P.J*v0))*x(2);
                (clamp_u(cl,x,P,D,v0) - x(2))/P.tau ];
f5 = figure('Name','Phase portraits','Position',[100 100 1000 420]);
for cl = 0:1
    subplot(1,2,cl+1); hold on; grid on;
    for l0 = 0:0.1:0.6
        for T0 = [300 600 900 1200 1500]
            [~,X] = ode45(@(t,x) rhs(x,cl),[0 0.6],[l0;T0]);
            X = X(X(:,1) > -0.05 & X(:,1) < 1.05,:);  plot(X(:,1),X(:,2),'b-');
        end
    end
    plot(P.lam0,P.Tb0,'ro','MarkerFaceColor','r');  xlim([0 1]);
    xlabel('slip \lambda'); ylabel('brake torque T_b [N m]');
    if cl == 0, title('open loop (T_{cmd} = T_{b0}): equilibrium is unstable'); else, title('with state feedback: stable'); end
end
sv(f5,'05_phase_portraits');

% describing function of the relay ABS (hysteresis h, levels lo/hi) on the slip loop
A2 = D.A2; B2 = D.B2;  Gl = @(s) -(P.R/v0)*([1 0]*((s*eye(2)-A2)\B2));
Mr = (P.relay_hi-P.relay_lo)/2;  h = P.relay_h;
Nstd = @(a) (4*Mr./(pi*a)).*(sqrt(1-(h./a).^2) - 1i*h./a);
Om = linspace(1,120,1200);  av = linspace(h*1.001,0.6,1200);
Gv = arrayfun(@(w) Gl(1i*w), Om);
[OM,AA] = meshgrid(Om,av);  Gg = repmat(Gv,numel(av),1);  E = abs(1+Gg.*Nstd(AA));
[~,ix] = min(E(:));  [ia_,io_] = ind2sub(size(E),ix);  a_df = av(ia_);  Om_df = Om(io_);
r = abs_sim_nl('relay',D,P,'T',4);
w = r.t > 1.0 & r.t < 1.5;  lw = r.lam(w);  tw = r.t(w);  lm = mean(lw);
up = find(lw(1:end-1) < lm & lw(2:end) >= lm);  per = mean(diff(tw(up)));
fprintf('\nDescribing function: predicted limit cycle  Omega = %.1f rad/s, slip amplitude = %.3f\n', Om_df, a_df);
fprintf('Nonlinear simulation (1.0-1.5 s):             Omega = %.1f rad/s, slip amplitude = %.3f\n', 2*pi/per, (max(lw)-min(lw))/2);
f6 = figure('Name','Describing function'); hold on; grid on;
plot(real(Gv),imag(Gv),'b','LineWidth',1.5);  aa = linspace(h*1.001,0.6,400);
plot(real(-1./Nstd(aa)),imag(-1./Nstd(aa)),'r','LineWidth',1.5);
plot(real(Gl(1i*Om_df)),imag(Gl(1i*Om_df)),'ko','MarkerFaceColor','k');
legend('G(j\omega)','-1/N(a)','predicted limit cycle'); xlabel('Re'); ylabel('Im');
title('Describing-function intersection (relay ABS)'); sv(f6,'06_describing_function');

%% ===== SECTION 4: stability (Lyapunov and Popov) =====
Pl = D.P_lqr;  K = D.K_lqr;  wn = v0*(1-P.lam0)/P.R;
rng(0);  N = 4000;  Dir = randn(3,N);  Dir = Dir./vecnorm(Dir);
Lc = chol(Pl,'lower');  Xd = Lc'\Dir;                      % V(s*Xd) = s^2
sgrid = linspace(0.02,60,600);  cfirst = inf(1,N);  alive = true(1,N);
for si = 1:numel(sgrid)
    X = sgrid(si)*Xd;  dX = fcl(X,K,P,v0,wn);  Vd = 2*sum(X.*(Pl*dX),1);
    hit = alive & (Vd >= 0);  cfirst(hit) = sgrid(si)^2;  alive(hit) = false;
end
cstar = min(cfirst);  ext = sqrt(cstar*diag(inv(Pl)));
fprintf('\nLyapunov V = x''Px (P from the Riccati equation), saturation included:\n');
fprintf('  V-dot < 0 inside V < c* = %.2f  -> |d_omega| <= %.1f rad/s (slip %.2f), |dTb| <= %.0f N m, |z| <= %.2f\n', ...
    cstar, ext(1), ext(1)*P.R/v0, ext(2), ext(3));
li = [0.05 0.2 0.4 0.6 0.8];  f7 = figure('Name','Region of attraction'); hold on; grid on;
for i = 1:numel(li)
    q = abs_sim_nl('lqr',D,P,'lam_init',li(i),'T',3);  plot(q.t,q.lam,'LineWidth',1.3);
    fprintf('  start slip %.2f -> final slip %.3f\n', li(i), q.lam(end));
end
yline(P.lam0,'k--'); xlabel('time [s]'); ylabel('slip'); legend(arrayfun(@(x) sprintf('start %.2f',x),li,'uni',0));
title('Convergence from large slip errors (simulation, estimate conservative)'); sv(f7,'07_region_of_attraction');

% Popov criterion on the closed-loop slip loop: x' = Acl x + b psi(sigma), sigma = c x
Acl = D.Aa - D.Ba*K;  bps = [P.R*P.m*P.g/P.J; 0; 0];  cc = [-P.R/v0 0 0];
wv = logspace(-2,3,4000);
fprintf('Popov check (friction non-linearity vs its linearisation):\n');
for rg = [-0.1 0.1; -0.2 0.4; -0.2 0.8]'
    s = linspace(rg(1),rg(2),4001);  s(abs(s) < 1e-6) = [];
    ratio = (abs_friction(P.lam0+s,1,P)-P.mu0)./s - dmu0;
    k1 = min(ratio);  k2 = max(ratio);  Ap = Acl + bps*cc*k1;
    if max(real(eig(Ap))) >= 0, fprintf('  range [%.1f,%.1f]: shifted matrix not Hurwitz -> inconclusive\n',rg); continue; end
    G = arrayfun(@(wi) cc*((1i*wi*eye(3)-Ap)\(-bps)), wv);  found = false;
    for q = 0:0.01:0.5
        if min(real((1+1i*wv*q).*G) + 1/(k2-k1)) > 0, found = true; break; end
    end
    fprintf('  slip deviation [%.1f,%.1f]: sector [%.2f, %.2f] -> Popov satisfied = %d (q = %.2f)\n', ...
        rg(1),rg(2),k1,k2,found,q);
end

%% ===== SECTION 5: optimal control - LQR vs pole placement =====
fprintf('\nLQR: Q = %s, R = %g\n  K_lqr = %s,  closed-loop poles %s\n', mat2str(diag(D.Q)'), D.Rr, ...
    mat2str(D.K_lqr,5), mat2str(D.poles_lqr',4));
Pm = D.P_lqr;  res = norm(D.Aa'*Pm + Pm*D.Aa - Pm*D.Ba*(D.Rr\(D.Ba'*Pm)) + D.Q);
fprintf('Riccati equation residual ||A''P+PA-PBR^-1B''P+Q|| = %.2e\n', res);
sc = {'dry road',{}; 'dry->wet @0.8 s',{'road_sw',0.8,'T',5}; 'wheel load +20%',{'load',1.2}; 'ABS starts at slip 0.6',{'lam_init',0.6}};
fprintf('\n%-24s %8s %8s %8s %8s\n','scenario','LQR','PolePl','relay','locked');
for i = 1:size(sc,1)
    args = sc{i,2};  d = zeros(1,4);  c = {'lqr','pp','relay','lock'};
    for j = 1:4
        a = args;
        if strcmp(c{j},'lock'), a = strip_opt(a,'lam_init'); end   % locked wheel starts at nominal slip
        if ~any(strcmp(a,'T')), a = [a {'T',5}]; end
        q = abs_sim_nl(c{j},D,P,a{:});  d(j) = q.stop_dist;
    end
    fprintf('%-24s %7.1f m %7.1f m %7.1f m %7.1f m\n', sc{i,1}, d);
end
rl = abs_sim_nl('lqr',D,P);  rp = abs_sim_nl('pp',D,P);
fprintf('\nControl effort  int (Tcmd-Tb0)^2 dt (dry): LQR = %.1f, pole placement = %.1f\n', ...
    trapz(rl.t,(rl.Tcmd-P.Tb0).^2), trapz(rp.t,(rp.Tcmd-P.Tb0).^2));
rr = abs_sim_nl('relay',D,P);  rk = abs_sim_nl('lock',D,P,'T',5);
f8 = figure('Name','Dry-road comparison','Position',[100 100 900 700]);
subplot(3,1,1); plot(rl.t,rl.lam,rr.t,rr.lam,rk.t,rk.lam,'LineWidth',1.3); grid on; ylabel('slip'); legend('LQR+observer','relay ABS','locked wheel');
subplot(3,1,2); plot(rl.t,rl.v,rr.t,rr.v,rk.t,rk.v,'LineWidth',1.3); grid on; ylabel('speed [m/s]');
subplot(3,1,3); plot(rl.t,rl.Tcmd,rr.t,rr.Tcmd,'LineWidth',1.1); grid on; ylabel('T_{cmd} [N m]'); xlabel('time [s]');
sgtitle('Dry road braking from 30 m/s'); sv(f8,'08_dry_comparison');
rw = abs_sim_nl('lqr',D,P,'road_sw',0.8,'T',5);
f9 = figure('Name','Observer and wet road','Position',[100 100 900 600]);
subplot(2,1,1); plot(rw.t,rw.lam,rw.t,rw.lamh,'--','LineWidth',1.3); grid on; legend('true slip','estimated slip'); ylabel('slip'); title('dry -> wet at 0.8 s (LQR + observer)');
subplot(2,1,2); plot(rw.t,rw.vh-rw.v,'LineWidth',1.3); grid on; ylabel('v^ - v [m/s]'); xlabel('time [s]'); sv(f9,'09_wet_road_observer');
fprintf('\nFigures saved in %s/\n', out);

%% ---------- local functions ----------
function a = strip_opt(a,name)
k = find(strcmp(a,name));
if ~isempty(k), a(k:k+1) = []; end
end

function d = abs_lin_dmu(P)
[~,d] = abs_friction(P.lam0,1,P);
end

function u = clamp_u(cl,x,P,D,v0)
% proportional state feedback on [dw; dTb] with dw = -(v0/R)(lam-lam0); open loop: u = Tb0
if cl == 0
    u = P.Tb0;
else
    dw = -(v0/P.R)*(x(1)-P.lam0);  dT = x(2) - P.Tb0;
    u = min(max(P.Tb0 - (D.K2(1)*dw + D.K2(2)*dT), 0), P.Tmax);
end
end

function dX = fcl(X,K,P,v0,wn)
% closed-loop nonlinear 3-state deviation dynamics (v frozen), saturated input
dw = X(1,:);  dT = X(2,:);  z = X(3,:);
lam = 1 - P.R*(wn+dw)/v0;  mu = abs_friction(lam,1,P);
u = P.Tb0 - (K(1)*dw + K(2)*dT + K(3)*z);  u = min(max(u,0),P.Tmax);
dX = [ (P.m*P.g*P.R*(mu-P.mu0) - dT)/P.J;
       (u - (P.Tb0+dT))/P.tau;
       dw ];
end
