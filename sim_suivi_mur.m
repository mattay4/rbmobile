function logs = sim_suivi_mur(p, murs, X0, plotFlag)
% Simulation boucle fermee du suivi de contour du QBot 3.
%   p     : parametres (qbot3_params)
%   murs  : tableau de segments struct('P0',[x;y],'P1',[x;y])
%   X0    : pose initiale [x; y; psi]
%   logs  : historiques pour analyse et traces
%
% Chaine de simulation :
%   camera_mur (30 Hz, bruitee) -> commande_suivi_mur -> cinematique inverse
%   -> dynamique de roue (1er ordre, saturation) -> cinematique directe.

if nargin < 1 || isempty(p),      p = qbot3_params(); end
if nargin < 2 || isempty(murs)
    murs = struct('P0',[-1;1], 'P1',[5;1]);
    murs(2) = struct('P0',[5;1], 'P1',[5;-15]);  % mur en L (un seul coin)
end
if nargin < 3 || isempty(X0),     X0 = [0; 0.2; 0]; end
if nargin < 4, plotFlag = true; end

dt = p.dt;
N  = round(p.T/dt);
X  = X0;
vL = 0; vR = 0;
etat = struct('mode',1, 'tMode',0, 'side',1, 'wLast',0);

logs = struct('t',zeros(N,1), 'X',zeros(N,3), 'vL',zeros(N,1), 'vR',zeros(N,1), ...
    'D',nan(N,1), 'psi_rel',nan(N,1), 'd_front',nan(N,1), 'mode',zeros(N,1), ...
    'vCref',zeros(N,1), 'wref',zeros(N,1), 'vC',zeros(N,1), 'wC',zeros(N,1));

camPeriod = 1/p.camRate;
tNextCam  = 0;
Dmeas = NaN; psiMeas = NaN; dFront = Inf; nh = 0;

for k = 1:N
    t = (k-1)*dt;

    % --- Camera de profondeur, echantillonnee a camRate (ZOH) ---
    if t + 1e-9 >= tNextCam
        [Dmeas, psiMeas, dFront, nh] = camera_mur(X, murs, p);
        tNextCam = t + camPeriod;
    end

    % --- Loi de commande (machine a etats) ---
    [etat, vCref, wref] = commande_suivi_mur(etat, X, Dmeas, psiMeas, dFront, nh, p);

    % --- Cinematique inverse + dynamique de roue du 1er ordre ---
    [vLref, vRref] = qbot3_kin_inverse(vCref, wref, p.d, p.vMax);
    vL = vL + dt*(vLref - vL)/p.tau;
    vR = vR + dt*(vRref - vR)/p.tau;
    vL = max(min(vL, p.vMax), -p.vMax);
    vR = max(min(vR, p.vMax), -p.vMax);

    % --- Cinematique directe (integration d'Euler) ---
    vC = (vL + vR)/2;
    wC = (vR - vL)/p.d;
    X = X + dt*[vC*cos(X(3)); vC*sin(X(3)); wC];
    X(3) = wrap_angle(X(3));

    % --- Journalisation ---
    logs.t(k) = t;       logs.X(k,:) = X.';
    logs.vL(k) = vL;     logs.vR(k) = vR;
    logs.vC(k) = vC;     logs.wC(k) = wC;
    logs.D(k) = Dmeas;   logs.psi_rel(k) = psiMeas;
    logs.d_front(k) = min(dFront, 5);
    logs.mode(k) = etat.mode;
    logs.vCref(k) = vCref; logs.wref(k) = wref;
end

if plotFlag
    trace_suivi_mur(logs, p, murs);
end
end
