% ABS_INIT_WS  Creates the workspace variables used by the Simulink block dialogs.
% Called automatically by the model InitFcn. Override scenario variables BEFORE running, e.g.
%   road_t = 0.8;  load_scale = 1.2;  K_sel = K_pp;  lam_init = 0.6;
P = abs_get_params();  D = abs_design(P);
Rw = P.R;  Jw = P.J;  mveh = P.m;  tau_a = P.tau;  lam0 = P.lam0;  Tb0 = P.Tb0;  Tmax = P.Tmax;
vinit = P.vinit;  vhand = P.vhand;  zlim = P.zlim;
relay_h = P.relay_h;  relay_lo = P.relay_lo;  relay_hi = P.relay_hi;
sig_w = P.sig_w;  sig_a = P.sig_a;  bias_a = P.bias_a;
Lo = D.Lo;  Ao = D.Ao_cl;  Bo = D.Bo_cl;
K_pp = D.K_pp;  K_lqr = D.K_lqr;  road_tab = P.roads;
if ~exist('K_sel','var'),      K_sel = K_lqr;  end
if ~exist('road_t','var'),     road_t = 1e9;   end
if ~exist('load_scale','var'), load_scale = 1; end
if ~exist('lam_init','var'),   lam_init = P.lam0; end
plant_par = [P.m P.J P.R P.g P.tau load_scale P.vinit lam_init];
