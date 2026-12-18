function [sys,x0,str,ts] = abs_plant(t,x,u,flag,pp,roads)
% ABS_PLANT  Nonlinear quarter-car (Level-1 M-file S-function).
%   states  x = [v; w]            vehicle speed [m/s], wheel speed [rad/s]
%   inputs  u = [Tb; road]        brake torque [N m], road index (1 dry, 2 wet, 3 snow)
%   outputs y = [v; w; slip; ax]
%   pp = [m J R g tau load vinit lam_init],  roads = Burckhardt table
switch flag
    case 0
        sizes = simsizes;
        sizes.NumContStates  = 2;
        sizes.NumDiscStates  = 0;
        sizes.NumOutputs     = 4;
        sizes.NumInputs      = 2;
        sizes.DirFeedthrough = 1;
        sizes.NumSampleTimes = 1;
        sys = simsizes(sizes);
        x0  = [pp(7); pp(7)*(1-pp(8))/pp(3)];
        str = [];
        ts  = [0 0];
    case 1
        [dv,dw] = dyn(x,u,pp,roads);
        sys = [dv; dw];
    case 3
        [~,~,lam,ax] = dyn(x,u,pp,roads);
        sys = [x(1); max(x(2),0); lam; ax];
    case {2,4,9}
        sys = [];
    otherwise
        error('abs_plant: unhandled flag %d', flag);
end
end

function [dv,dw,lam,ax] = dyn(x,u,pp,roads)
m = pp(1); J = pp(2); R = pp(3); g = pp(4); ld = pp(6);
v = max(x(1),0.5);  w = max(x(2),0);
Tb = u(1);  road = min(max(round(u(2)),1),size(roads,1));
lam = (v-R*w)/v;
c  = roads(road,:);
mu = c(1)*(1-exp(-c(2)*lam)) - c(3)*lam;
ax = -g*mu;  dv = ax;
dw = (ld*m*g*R*mu - Tb)/J;
if x(2) <= 0 && dw < 0, dw = 0; end      % a locked wheel cannot spin backwards
end
