# Simulation MATLAB - QBot 3 suiveur de contour de mur

Projet Robotique mobile 2025 : simulation du comportement du QBot 3 (conduite
differentielle) pour etablir les lois de commande du suivi d'un contour de mur
a distance laterale de reference D = Dref.

## Utilisation

Sous MATLAB (R2021a ou plus recent, aucun toolbox requis) :

```matlab
>> cd qbot3_suivi_mur
>> run_all          % toutes les simulations + figures + indicateurs
```

Ou individuellement :

```matlab
>> sim_boucle_ouverte      % manips 2.1 / 2.2 (cinematique directe / inverse)
>> sim_odometrie           % manip 2.3 (localisation dead reckoning)
>> p = qbot3_params(); logs = sim_suivi_mur(p);   % suivi de mur (lois de commande)
>> perf = indicateurs_perf(logs, p)
```

## Fichiers

| Fichier | Role |
|---|---|
| `qbot3_params.m` | Parametres robot, camera, commande, integration |
| `qbot3_kin_direct.m` | vC, wC, RCIR en fonction de vL, vR (prep. 1.2.1) |
| `qbot3_kin_inverse.m` | vL, vR en fonction de vC, wC (prep. 1.2.3) |
| `qbot3_state_model.m` | Modele d'etat Xdot = R(psi)*[vC; 0; wC] (prep. 1.2.2) |
| `camera_mur.m` | Camera de profondeur simulee : ray-casting FOV, ajustement de droite (RANSAC + ACP) -> D, psi_rel, d_front (prep. 1.3) |
| `commande_suivi_mur.m` | Lois de commande (machine a etats S1..S5) |
| `sim_suivi_mur.m` | Simulation boucle fermee complete (mur en L avec un coin) |
| `trace_suivi_mur.m` | Figures (trajectoire, D(t), psi_rel(t), commandes) |
| `sim_boucle_ouverte.m` | Manips 2.1/2.2 : vR=2vL ; wC=0.1 rad/s, RCIR=1 m ; rotation sur place |
| `sim_odometrie.m` | Manip 2.3 : cercle R=0.5 m + ligne droite 5 m, erreurs d'odometrie |
| `indicateurs_perf.m` | Indicateurs de performance (prep. 1.6) |
| `run_all.m` | Script principal |

## Rappels des modeles (travail preparatoire)

Avec R le rayon des roues et d l'entraxe :

- Vitesses des roues : `vR = R*wR`, `vL = R*wL`
- Cinematique directe : `vC = (vR+vL)/2`, `wC = (vR-vL)/d`, `RCIR = d*(vR+vL)/(2*(vR-vL))`
- Cinematique inverse : `vR = vC + wC*d/2`, `vL = vC - wC*d/2`
- Ligne droite : `wL = wR` ; rotation sur place : `wL = -wR`
- Modele d'etat : `Xdot = [vC*cos(psi); vC*sin(psi); wC]`
- Euler d'ordre 1 : `X(t+dt) = X(t) + Xdot(t)*dt`

## Lois de commande etablies

**Detection du mur (prep. 1.3, Q2).** Les impacts de la camera de profondeur
dans le FOV sont ajustes par une droite (RANSAC puis ACP). L'angle relatif
robot/mur est `psi_rel = angle(mur) - psi` (replie dans (-90, 90] deg) et la
distance laterale `D` est la distance perpendiculaire signee du robot a cette
droite (D > 0 : mur a gauche). Une distance frontale `d_front` (cone +/-15 deg
devant) sert a detecter les coins. Valeurs admissibles de D : plage capteur
`[dCamMin, dCamMax] = [0.15, 4]` m ; on retient `Dref = 0.5` m.

**Strategie d'approche (Q3) - deplacement minimal :** rotation sur place face
au mur (S1) -> ligne droite perpendiculaire (S2) -> rotation sur place pour
devenir parallele (S3). C'est le chemin le plus court pour rejoindre le
voisinage de Dref.

**Suivi du contour (S4) - loi lineaire :**

```
vC_ref = v0                                   (v0 = 0.15 m/s)
w_ref  = side*Kp*(|D| - Dref) + Kd*psi_rel    (side = +1 mur a gauche, -1 a droite)
```

Dynamique linearisee (mur rectiligne) : `eD' = v0*psi_rel`, `psi_rel' = -w`,
d'ou `eDD + Kd*eD' + v0*Kp*eD = 0` :

```
wn = sqrt(v0*Kp),   zeta = Kd/(2*wn)
```

Reglage par encadrement : choisir `wn` (rapidite) puis `zeta` (amortissement),
par exemple `wn = 0.5 rad/s`, `zeta = 0.8` avec `v0 = 0.15 m/s` donne
`Kp = wn^2/v0 = 1.67`, `Kd = 2*zeta*wn = 0.8` (valeurs par defaut :
Kp = 1.5, Kd = 0.8 -> wn = 0.47 rad/s, zeta = 0.84). Stabilite : Kp > 0, Kd > 0.
La commande est convertie en vitesses de roues par la cinematique inverse
(avec saturation et priorite au lacet).

**Virage au coin (Q4, S5).** Si `d_front < dCorner` (0.5 m), rotation sur place
de 90 deg (`w = wTurn*signTurn`), puis retour en S4 des que le nouveau mur est
visible avec `|psi_rel| < 20 deg` et `||D| - Dref| < 0.2` m.

**Localisation.** La pose utilisee par la commande provient de l'odometrie
(integration des vitesses de roues), comme sur le robot (prep. 1.2.4) ;
`sim_odometrie.m` quantifie la derive (biais de rayon de roue + bruit
d'encodeurs).

## Indicateurs de performance (Q7)

`indicateurs_perf.m` retourne : erreur laterale RMS et maximale en phase
SUIVI, erreur de cap RMS, IAE de l'erreur laterale, temps de reponse a 5 % de
Dref, distance parcourue, temps en suivi.

## Resultats de validation de la simulation

Validation effectuee sur une replique exacte du simulateur (4 graines de bruit
independantes, script : `validation/validate_sim.py`, a executer avec
Python + numpy), mur en L avec un coin a 90 deg, Dref = 0.5 m, v0 = 0.15 m/s,
bruit capteur sigma = 5 mm, camera 30 Hz :

- Approche (S1->S2->S3) puis suivi (S4) : regime permanent a
  `D = 0.500 m +- 5 mm` (RMS 4.5 mm, max 1.6 cm), erreur de cap RMS 0.33 deg
- Virage au coin (S5) puis re-convergence sur le second troncon : OK
- Boucle ouverte `vR = 2 vL` : RCIR mesure 0.3525 m = theorique (0.3525 m)

## Transposition vers les modeles Simulink de la manipulation

- `QBot3 Forward Kinematics` : blocs verts (ideal) et jaunes (odometrie) =
  `qbot3_state_model` / `qbot3_kin_direct` ; entrer vR = R*wR etc.
- `QBot3 Inverse Kinematics` : bloc magenta = `qbot3_kin_inverse`
  (`vR = vC + wC*d/2`, `vL = vC - wC*d/2`).
- Les blocs bleus sont les consignes : 0.6/0.3 m/s (cas 1), puis valeurs
  calculees pour wC = 0.1 rad/s et RCIR = 1 m (`vC = 0.1`, `vL = 0.088`,
  `vR = 0.112` m/s avec d = 0.235 m).
- La chaine de `sim_suivi_mur.m` (camera -> commande -> inverse -> roue 1er
  ordre -> directe) correspond a la structure a implanter pour la section 2.6
  Commande.
