function sim_boucle_ouverte()
% Manipulations 2.1 (cinematique directe) et 2.2 (cinematique inverse).
% Boucle ouverte : consignes de roues imposees, integration du modele.
p  = qbot3_params();
dt = p.dt;
T  = 15;

fprintf('=== Manip 2.1 / 2.2 : boucle ouverte ===\n\n');
fprintf('%-38s %10s %10s %12s %10s\n', 'Cas', 'vL [m/s]', 'vR [m/s]', 'RCIR [m]', 'wC [rad/s]');

% --- Cas 1 : vR = 2*vL (question 3, manips) ---
[vC1, wC1, RC1] = qbot3_kin_direct(0.3, 0.6, p.d);
fprintf('%-38s %10.3f %10.3f %12.4f %10.4f\n', '1) vR = 2*vL', 0.3, 0.6, RC1, wC1);
logs1 = integre([0;0;0], 0.3, 0.6, T, p);
r1 = rayon_cercle(logs1.X);

% --- Cas 2 : wC = 0.1 rad/s et RCIR = 1 m (question 4, manips) ---
wC2 = 0.1; RC2 = 1; vC2 = wC2*RC2;
vL2 = vC2 - wC2*p.d/2; vR2 = vC2 + wC2*p.d/2;
fprintf('%-38s %10.3f %10.3f %12.4f %10.4f\n', '2) wC=0.1, RCIR=1 (calcule)', vL2, vR2, RC2, wC2);
logs2 = integre([0;0;0], vL2, vR2, T, p);
r2 = rayon_cercle(logs2.X);

% --- Cas 3 : cinematique inverse vC=0.1, wC=0.1 ---
[vL3, vR3] = qbot3_kin_inverse(0.1, 0.1, p.d, p.vMax);
[~, wC3m, RC3m] = qbot3_kin_direct(vL3, vR3, p.d);
fprintf('%-38s %10.3f %10.3f %12.4f %10.4f\n', '3) inverse vC=0.1, wC=0.1', vL3, vR3, RC3m, wC3m);
logs3 = integre([0;0;0], vL3, vR3, T, p);

% --- Cas 4 : rotation sur place vC=0, wC=0.2 ---
[vL4, vR4] = qbot3_kin_inverse(0.0, 0.2, p.d, p.vMax);
fprintf('%-38s %10.3f %10.3f %12s %10.4f\n', '4) rotation sur place vC=0, wC=0.2', vL4, vR4, 'Inf', 0.2);
logs4 = integre([0;0;0], vL4, vR4, T, p);

fprintf(['\nRayons de cercle mesures (cas 1 et 2) : %.4f m et %.4f m\n' ...
    'Rayons theoriques                     : %.4f m et %.4f m\n'], ...
    r1, r2, RC1, RC2);

% --- Traces ---
figure('Name', 'QBot 3 - Boucle ouverte', 'Color', 'w');
cases = {logs1, '1) v_R = 2 v_L'; logs2, '2) \omega_C=0.1, R_{CIR}=1'; ...
         logs3, '3) v_C=0.1, \omega_C=0.1'; logs4, '4) rotation sur place'};
for c = 1:4
    subplot(2,2,c); hold on; grid on; axis equal;
    L = cases{c,1};
    plot(L.X(:,1), L.X(:,2), 'b-');
    plot(L.X(1,1), L.X(1,2), 'gs', 'MarkerFaceColor', 'g');
    plot(L.X(end,1), L.X(end,2), 'rs', 'MarkerFaceColor', 'r');
    xlabel('x [m]'); ylabel('y [m]'); title(cases{c,2});
end
end

function logs = integre(X0, vL, vR, T, p)
dt = p.dt; N = round(T/dt);
X = X0;
logs = struct('t', (0:N-1).'*dt, 'X', zeros(N,3));
for k = 1:N
    X = X + dt*qbot3_state_model(X, vL, vR, p.d);
    X(3) = wrap_angle(X(3));
    logs.X(k,:) = X.';
end
end

function r = rayon_cercle(X)
% Rayon du cercle decrit par le centre d'inertie (ajustement cercle, Kasa).
x = X(:,1); y = X(:,2);
A = [x y ones(size(x))];
b = x.^2 + y.^2;
sol = A\b;
r = sqrt(sol(3) + sol(1)^2/4 + sol(2)^2/4);
end
