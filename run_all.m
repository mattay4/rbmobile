% run_all - Execute toutes les simulations du projet QBot 3.
% Utilisation :  >> run_all
clc; close all;
rng(3);

% --- 1) Boucle ouverte : cinematique directe / inverse (manips 2.1, 2.2) ---
sim_boucle_ouverte();

% --- 2) Localisation odometrique (manip 2.3) ---
sim_odometrie();

% --- 3) Suivi de contour en boucle fermee (lois de commande) ---
p = qbot3_params();
fprintf('=== Suivi de contour (boucle fermee) ===\n');
logs = sim_suivi_mur(p);
perf = indicateurs_perf(logs, p);
fprintf('   distance parcourue      : %.2f m\n', perf.distance);
fprintf('   temps en mode SUIVI     : %.1f s\n', perf.tSuivi);
fprintf('   erreur laterale RMS/max : %.4f / %.4f m\n', perf.rms_D, perf.max_D);
fprintf('   erreur de cap RMS       : %.3f deg\n', perf.rms_psi);
fprintf('   IAE (laterale)          : %.4f m.s\n', perf.iae_D);
fprintf('   temps de reponse (5%%)   : %.2f s\n', perf.t5);
