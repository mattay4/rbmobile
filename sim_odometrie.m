function sim_odometrie()
% Manipulation 2.3 : localisation odometrique (dead reckoning).
% Un cercle de rayon 0.5 m (retour a la pose initiale) puis une ligne
% droite de 5 m. L'odometrie integre des vitesses de roues bruitees et
% biaisees (encodeurs), la pose "vraie" utilise les vitesses exactes.
p  = qbot3_params();
dt = p.dt;
sigmaEnc = 0.002;   % bruit d'encodeur [m/s]
biaisR   = 0.02;    % biais relatif sur le rayon de roue (odometrie) [-]

rng(1);
fprintf('=== Manip 2.3 : localisation odometrique ===\n\n');

% --- Cas A : cercle de rayon 0.5 m ---
vC = 0.2; wC = vC/0.5;
T  = 2*pi/wC;
[vL, vR] = qbot3_kin_inverse(vC, wC, p.d, p.vMax);
[X, Xo] = integre([0;0;0], vL, vR, T, p, sigmaEnc, biaisR);
errA = norm(X(end,1:2).' - Xo(end,1:2));
errCapA = abs(wrap_angle(X(end,3) - Xo(end,3)))*180/pi;
fprintf('A) Cercle R=0.5 m (T = %.2f s) :\n', T);
fprintf('   erreur de position finale : %.4f m\n', errA);
fprintf('   erreur de cap finale      : %.3f deg\n\n', errCapA);

% --- Cas B : ligne droite de 5 m ---
vC = 0.25; T = 5/vC;
[vL, vR] = qbot3_kin_inverse(vC, 0, p.d, p.vMax);
[X, Xo] = integre([0;0;0], vL, vR, T, p, sigmaEnc, biaisR);
errB = norm(X(end,1:2).' - Xo(end,1:2));
errCapB = abs(wrap_angle(X(end,3) - Xo(end,3)))*180/pi;
fprintf('B) Ligne droite 5 m (T = %.2f s, v_C = %.2f m/s) :\n', T, vC);
fprintf('   temps theorique requis    : %.2f s\n', 5/vC);
fprintf('   erreur de position finale : %.4f m\n', errB);
fprintf('   erreur de cap finale      : %.3f deg\n', errCapB);

% --- Trace ---
figure('Name', 'QBot 3 - Odometrie', 'Color', 'w');
subplot(1,2,1); hold on; grid on; axis equal;
plot(X(:,1), X(:,2), 'b-',  Xo(:,1), Xo(:,2), 'r--');
xlabel('x [m]'); ylabel('y [m]');
title('Cercle R = 0.5 m'); legend('Pose vraie', 'Odometrie');
subplot(1,2,2); hold on; grid on; axis equal;
plot(X(:,1), X(:,2), 'b-',  Xo(:,1), Xo(:,2), 'r--');
xlabel('x [m]'); ylabel('y [m]');
title('Ligne droite 5 m'); legend('Pose vraie', 'Odometrie');
end

function [X, Xo] = integre(X0, vL, vR, T, p, sigma, biais)
dt = p.dt; N = round(T/dt);
X  = zeros(N+1,3); Xo = zeros(N+1,3);
X(1,:) = X0.'; Xo(1,:) = X0.';
for k = 1:N
    vLb = vL + biais*vL + sigma*randn;
    vRb = vR + biais*vR + sigma*randn;
    x = X(k,:).';  X(k+1,:) = (x + dt*qbot3_state_model(x, vL, vR, p.d)).';
    x = Xo(k,:).'; Xo(k+1,:) = (x + dt*qbot3_state_model(x, vLb, vRb, p.d)).';
end
X(2:end,3)  = wrap_angle(X(2:end,3));
Xo(2:end,3) = wrap_angle(Xo(2:end,3));
end
