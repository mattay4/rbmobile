function [vL, vR] = qbot3_kin_inverse(vC, wC, d, vMax)
% Modele cinematique inverse (travail preparatoire 1.2.3).
%   vR = vC + wC*d/2
%   vL = vC - wC*d/2
% Saturation des roues a +/- vMax en preservant le rapport vR/vL
% (la vitesse de lacet est prioritaire sur la vitesse d'avance).
vR = vC + wC*d/2;
vL = vC - wC*d/2;
if nargin > 3
    vMaxAbs = max(abs([vR vL]));
    if vMaxAbs > vMax
        ecart = (vR - vL)/2;
        vClim = sign(vC)*min(abs(vC), max(vMax - abs(ecart), 0));
        vR = vClim + ecart;
        vL = vClim - ecart;
    end
end
end
