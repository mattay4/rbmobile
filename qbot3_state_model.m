function Xdot = qbot3_state_model(X, vL, vR, d)
% Modele d'etat cinematique direct (travail preparatoire 1.2.2).
%   X = [x; y; psi] : position du centre d'inertie et cap
%   Xdot = R(psi) * [vC; 0; wC]
psi = X(3);
vC  = (vL + vR)/2;
wC  = (vR - vL)/d;
Xdot = [vC*cos(psi); vC*sin(psi); wC];
end
