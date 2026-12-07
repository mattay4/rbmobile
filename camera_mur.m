function [D, psi_rel, d_front, nb_hits] = camera_mur(pose, murs, p)
% Simulation de la camera de profondeur (travail preparatoire 1.3).
% Les murs sont des segments [P0 P1]. On lance p.nRays rayons dans le FOV,
% on garde les impacts dans [dCamMin, dCamMax] et on ajuste une droite
% (moindres carrees totales) sur le nuage de points :
%   D       : distance laterale signee robot-mur (>0 : mur a gauche) [m]
%   psi_rel : angle relatif entre le cap du robot et la direction du mur [rad]
%   d_front : distance devant le robot (Inf si rien) -> detection de coin
%   nb_hits : nombre d'impacts utilises

x = pose(1); y = pose(2); psi = pose(3);
pts = zeros(0,2);
d_front = Inf;
angles = psi + linspace(-p.fov/2, p.fov/2, p.nRays);

for k = 1:p.nRays
    u = [cos(angles(k)); sin(angles(k))];
    best = Inf;
    for m = 1:numel(murs)
        A = murs(m).P0(:); B = murs(m).P1(:);
        v = B - A;
        M = [u, -v];
        if abs(det(M)) < 1e-12, continue; end
        sol  = M \ (A - [x;y]);
        s    = sol(1);
        kseg = sol(2);
        if s > 0 && kseg >= 0 && kseg <= 1 && s < best
            best = s;
        end
    end
    if best < p.dCamMax
        s_noisy = best + p.sigmaD*randn;
        pts(end+1,:) = ([x;y] + s_noisy*u).';
    end
    if best < Inf && abs(wrap_angle(angles(k) - psi)) < p.halfFront
        d_front = min(d_front, best);
    end
end

D = NaN; psi_rel = NaN; nb_hits = size(pts, 1);
if nb_hits < 3, return; end

% Association de donnees : on ne garde que les impacts proches du mur le
% plus proche (les murs lointains du decor sont ecartes)
dHits  = sqrt((pts(:,1) - x).^2 + (pts(:,2) - y).^2);
keep   = dHits <= min(dHits) + 0.4;
pts    = pts(keep, :);
nb_hits = size(pts, 1);
if nb_hits < 3, return; end

% Ajustement de droite robuste (RANSAC) puis raffinement par ACP
tol      = 0.02;
bestInl  = 0;
bestPts  = pts(1:2,:);
for it = 1:200
    idx = randperm(nb_hits, 2);
    P1 = pts(idx(1),:); P2 = pts(idx(2),:);
    if norm(P2 - P1) < 0.2, continue; end
    u  = (P2 - P1)/norm(P2 - P1);
    nl = [-u(2); u(1)];
    d  = abs((pts - P1) * nl);
    inl = sum(d < tol);
    if inl > bestInl
        bestInl = inl;
        bestPts = pts(d < tol, :);
    end
end
if bestInl < 3, return; end
c  = mean(bestPts, 1);
Xc = bestPts - c;
[~,~,V] = svd(Xc, 0);
t  = V(:,1);
a  = wrap_angle(atan2(t(2), t(1)) - psi);
if a >  pi/2, a = a - pi; end
if a < -pi/2, a = a + pi; end
psi_rel = a;

% Distance perpendiculaire signee du robot a la droite ajustee.
% Le signe de t issu de l'ACP etant arbitraire, la normale n est d'abord
% orientee du robot vers le mur, puis le cote (gauche > 0) est donne par
% la projection de n sur ey du robot.
n  = [-t(2); t(1)];
ey = [-sin(psi); cos(psi)];
if dot(c.' - [x;y], n) < 0
    n = -n;
end
D = dot(c.' - [x;y], n) * sign(dot(n, ey));

% Filtre de plausibilite camera
if abs(D) < p.dCamMin || abs(D) > p.dCamMax
    D = NaN;
end
end
