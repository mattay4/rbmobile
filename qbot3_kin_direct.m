function [vC, wC, RCIR] = qbot3_kin_direct(vL, vR, d)
% Modele cinematique direct (travail preparatoire 1.2.1).
%   vR = R*omegaR, vL = R*omegaL
%   vC   = (vR + vL)/2
%   wC   = (vR - vL)/d
%   RCIR = d*(vR + vL) / (2*(vR - vL))
vC = (vR + vL)/2;
wC = (vR - vL)/d;
if nargin > 2 && abs(vR - vL) > 1e-12
    RCIR = vC/wC;
else
    RCIR = Inf;
end
end
