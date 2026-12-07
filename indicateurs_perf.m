function perf = indicateurs_perf(logs, p)
% Indicateurs de performance du suivi de mur (travail preparatoire 1.6).
%   rms_D, max_D : erreur laterale RMS et maximale en phase SUIVI [m]
%   rms_psi      : erreur de cap RMS [deg]
%   iae_D        : integrale absolue de l'erreur laterale [m.s]
%   t5           : temps de reponse a 5 % de Dref [s]
%   distance     : distance totale parcourue [m]
%   tSuivi       : temps passe en phase SUIVI [s]

perf = struct();
dx = diff(logs.X(:,1)); dy = diff(logs.X(:,2));
perf.distance = sum(hypot(dx, dy));
perf.tSuivi   = sum(logs.mode == 4)*p.dt;

m4   = logs.mode == 4 & ~isnan(logs.D);
eall = abs(logs.D) - p.Dref;
e    = eall(m4);

if ~any(m4)
    perf.rms_D = NaN; perf.max_D = NaN; perf.rms_psi = NaN;
    perf.iae_D = NaN; perf.t5 = NaN;
    return
end

perf.rms_D   = sqrt(mean(e.^2));
perf.max_D   = max(abs(e));
perf.rms_psi = sqrt(mean(logs.psi_rel(m4).^2))*180/pi;
perf.iae_D   = trapz(logs.t(m4), abs(e));

% Temps de reponse a 5 % (apres la premiere entree en SUIVI)
k0   = find(m4, 1);
band = 0.05*p.Dref;
viol = find(m4 & abs(eall) > band & (1:numel(logs.t))' >= k0);
if isempty(viol)
    perf.t5 = 0;
else
    perf.t5 = logs.t(viol(end)) - logs.t(k0);
end
end
