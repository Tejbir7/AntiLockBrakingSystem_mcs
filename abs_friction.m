function [mu,dmu] = abs_friction(lam,road,P)
% Burckhardt friction curve and its slope. road: 1 dry, 2 wet, 3 snow.
c   = P.roads(road,:);
mu  = c(1)*(1-exp(-c(2)*lam)) - c(3)*lam;
dmu = c(1)*c(2)*exp(-c(2)*lam) - c(3);
end
