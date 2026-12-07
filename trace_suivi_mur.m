function trace_suivi_mur(logs, p, murs)
% Traces de la simulation de suivi de mur.
figure('Name', 'QBot 3 - Suivi de contour', 'Color', 'w');

% --- Trajectoire ---
subplot(2,2,1); hold on; grid on; axis equal;
for m = 1:numel(murs)
    plot([murs(m).P0(1) murs(m).P1(1)], [murs(m).P0(2) murs(m).P1(2)], 'k-', 'LineWidth', 2);
end
plot(logs.X(:,1), logs.X(:,2), 'b-', 'LineWidth', 1.2);
plot(logs.X(1,1), logs.X(1,2), 'gs', 'MarkerFaceColor', 'g');
plot(logs.X(end,1), logs.X(end,2), 'rs', 'MarkerFaceColor', 'r');
xlabel('x [m]'); ylabel('y [m]'); title('Trajectoire du centre d''inertie C');
legend('Mur', 'Robot', 'Debut', 'Fin', 'Location', 'best');

% --- Distance laterale ---
subplot(2,2,2); grid on;
plot(logs.t, logs.D, 'b-'); hold on;
yline(p.Dref, 'r--', 'D_{ref}'); yline(-p.Dref, 'm--');
xlabel('t [s]'); ylabel('D [m]'); title('Distance laterale mesuree');

% --- Angle relatif au mur ---
subplot(2,2,3); grid on;
plot(logs.t, logs.psi_rel*180/pi, 'b-');
xlabel('t [s]'); ylabel('\psi_{rel} [deg]'); title('Angle relatif robot / mur');

% --- Commandes ---
subplot(2,2,4); grid on;
plot(logs.t, logs.vC, 'b-'); hold on;
plot(logs.t, logs.wC, 'r-');
xlabel('t [s]'); legend('v_C [m/s]', '\omega_C [rad/s]');
title('Vitesse d''avance et vitesse de lacet');
end
