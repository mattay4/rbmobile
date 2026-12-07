function p = qbot3_params()
% Parametres du QBot 3 et de la simulation de suivi de mur.

% --- Robot (conduite differentielle) ---
p.R    = 0.05;     % rayon des roues [m]
p.d    = 0.235;    % entraxe entre les deux roues [m]
p.vMax = 0.6;      % vitesse lineaire max d'une roue [m/s]
p.wMax = 1.5;      % vitesse de lacet max [rad/s]
p.tau  = 0.10;     % constante de temps de la boucle de vitesse des roues [s]

% --- Camera de profondeur ---
p.fov      = 87*pi/180;  % champ de vision horizontal [rad]
p.dCamMin  = 0.15;       % distance mesurable minimale [m]
p.dCamMax  = 4.0;        % distance mesurable maximale [m]
p.camRate  = 30;         % frequence de la camera [Hz]
p.sigmaD   = 0.005;      % bruit sur les mesures de distance [m]
p.nRays    = 64;         % nombre de rayons simules
p.halfFront= pi/12;      % demi-cone "avant" pour la detection de coin [rad]
p.dCorner  = 0.50;       % distance de declenchement du virage [m]

% --- Consigne de suivi de mur ---
p.Dref = 0.5;            % distance laterale de reference au mur [m]
p.v0   = 0.15;           % vitesse d'avance en suivi [m/s]

% --- Lois de commande ---
% Suivi (boucle fermee, lineaire) :
%   omega_ref = Kp*(D - Dref) - Kd*psi_rel
%   DYNAMIQUE LINEARISEE :  eDD + Kd*eD' + v0*Kp*eD = 0
%   => wn = sqrt(v0*Kp), zeta = Kd/(2*wn)
p.Kp      = 1.5;         % gain de distance laterale [1/(m.s)]  (Kp>0)
p.Kd      = 0.8;         % gain d'angle de cap [adim]           (Kd>0)
p.Ktheta  = 2.0;         % gain d'orientation (phases d'alignement) [1/s]
p.vApproche = 0.10;      % vitesse d'approche du mur [m/s]
p.wTurn   = 0.6;         % vitesse de rotation sur place au coin [rad/s]
p.signTurn= -1;          % sens du virage au coin (-1: a droite, +1: a gauche)
p.epsPsi  = 5*pi/180;    % tolerance d'alignement [rad]
p.margeD  = 0.10;        % marge pour passer en mode suivi [m]

% --- Integration ---
p.dt = 0.01;             % pas d'integration [s]
p.T  = 120;              % duree maximale de simulation [s]
end
