function [etat, vC_ref, w_ref] = commande_suivi_mur(etat, X, D, psi_rel, d_front, nb_hits, p)
% Loi de commande du suivi de contour (travail preparatoire 1.4 / 1.5).
%
% Machine a etats (strategie d'approche la plus courte, Q3) :
%   S1 ORIENTATION : rotation sur place, face au mur (psi_rel -> -side*pi/2)
%   S2 APPROCHE    : ligne droite vers le mur, cap verrouille (psiLock)
%   S3 ALIGNEMENT  : rotation sur place, parallele au mur (psi_rel -> 0)
%   S4 SUIVI       : omega = side*Kp*(|D|-Dref) + Kd*psi_rel, vC = v0
%   S5 VIRAGE      : rotation sur place au coin, puis retour en S4
%
% Dynamique linearisee en SUIVI (mur rectiligne) :
%   eD point = v0*psi_rel,  psi_rel point = -omega
%   => eDD + Kd*eD' + v0*Kp*eD = 0
%   wn = sqrt(v0*Kp),  zeta = Kd/(2*wn)   (stable pour Kp>0, Kd>0)

if ~isfield(etat, 'mode'),    etat.mode = 1;    end
if ~isfield(etat, 'tMode'),   etat.tMode = 0;   end
if ~isfield(etat, 'side'),    etat.side = 1;    end
if ~isfield(etat, 'wLast'),   etat.wLast = 0;   end
if ~isfield(etat, 'psiLock'), etat.psiLock = 0; end
etat.tMode = etat.tMode + 1;

wSpinMax = 0.8;
errAlign = NaN;

switch etat.mode

    case 1 % ---- S1 : ORIENTATION face au mur ----
        vC_ref = 0;
        if isnan(psi_rel)
            w_ref = 0.3*etat.side;
        else
            errAlign = wrap_angle(psi_rel + etat.side*pi/2);
            w_ref = max(min(p.Ktheta*errAlign, wSpinMax), -wSpinMax);
            if abs(errAlign) < p.epsPsi || d_front < 0.6
                etat.mode = 2; etat.tMode = 0;
                etat.psiLock = X(3);
            end
        end

    case 2 % ---- S2 : APPROCHE en ligne droite, cap verrouille ----
        vC_ref = p.vApproche;
        w_ref  = p.Ktheta*wrap_angle(etat.psiLock - X(3));
        if d_front <= p.Dref + p.margeD
            etat.mode = 3; etat.tMode = 0;
        elseif etat.tMode*p.dt > 40
            etat.mode = 1; etat.tMode = 0;
        end

    case 3 % ---- S3 : ALIGNEMENT parallele au mur ----
        vC_ref = 0;
        if ~isnan(psi_rel)
            w_ref = max(min(p.Ktheta*wrap_angle(psi_rel), wSpinMax), -wSpinMax);
        else
            w_ref = 0.3*etat.side;
        end
        if ~isnan(psi_rel) && abs(psi_rel) < p.epsPsi
            etat.mode = 4; etat.tMode = 0;
        elseif etat.tMode*p.dt > 20
            etat.mode = 1; etat.tMode = 0;
        end

    case 4 % ---- S4 : SUIVI du contour a distance Dref ----
        vC_ref = p.v0;
        if ~isnan(D) && ~isnan(psi_rel)
            if sign(D) ~= 0, etat.side = sign(D); end
            e = abs(D) - p.Dref;
            w_ref = etat.side*p.Kp*e + p.Kd*psi_rel;
            w_ref = max(min(w_ref, p.wMax), -p.wMax);
            etat.wLast = w_ref;
        else
            w_ref = etat.wLast;
        end
        if d_front < p.dCorner
            etat.mode = 5; etat.tMode = 0;
        end

    case 5 % ---- S5 : VIRAGE de 90 deg au coin ----
        vC_ref = 0;
        w_ref  = p.wTurn*p.signTurn;
        if d_front > 1.0 && nb_hits >= 2 && ~isnan(D) && ~isnan(psi_rel) ...
                && abs(abs(D) - p.Dref) < 0.20 && abs(psi_rel) < 20*pi/180
            etat.mode = 4; etat.tMode = 0;
        elseif etat.tMode*p.dt > 12
            etat.mode = 1; etat.tMode = 0;
        end

    otherwise
        vC_ref = 0; w_ref = 0;
        etat.mode = 1; etat.tMode = 0;
end
end
