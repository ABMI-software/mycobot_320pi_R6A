# Reprise — pick adaptatif LIVE par démonstration

## État actuel (8 octobre 2026 — YOLO + DREAM sous Gazebo sur un poste WSL2, simulation ×5)

### Ce qui a été accompli aujourd'hui

**Le tri YOLO + DREAM d'Osama (PR #18, #19, #21) tourne sur un poste WSL2 neuf**
(laptop, GPU NVIDIA T1200 4 Go). Graine 7, `dream:=true dashboard:=true`,
`vgg_tri_mix_ft_e10` sur front + right : **4/4 triés au premier essai** sur la
seule perception YOLO, keypoints DREAM publiés sur GPU.

Ce qu'il a fallu pour y arriver :
- **Deux défauts du code fusionné**, corrigés sur `fix/tri-yolo-launch`
  (`88c2e4c6`, non poussé) : `_pythonpath_venv_dream()` appelée par
  `tri_yolo.launch.py` mais définie nulle part (`dream:=true` plantait partout) ;
  liste imbriquée dans `PathJoinSubstitution` de `sim_grasp.launch.py`, refusée
  par `ros-jazzy-launch` 3.4.4 (tout lancement plantait avant Gazebo).
- **Environnement local** : `~/mycobot_ws/venv_dream` (torch CUDA, `ultralytics`
  8.3.227, PyQt5, dépendances DREAM, `numpy<2` pour `cv_bridge`), `~/DREAM`
  (NVlabs), `python3-pyqtgraph`, lien `.venv` → `venv_dream` (exclu de git).
- `mycobot_gateway/setup.py` installe `glob('scripts/*')` : un `__pycache__`
  dans `scripts/` casse le build. Non corrigé.

**La simulation était lente pour deux raisons, mesurées :**
1. Rendu sur le processeur (`llvmpipe`) faute de variables D3D12 : RTF 0,002.
   Avec D3D12 sur l'iGPU Intel : 0,06 ; sur la NVIDIA : 0,14. Les variables
   sont dans `~/.bashrc`, gardées par un test WSL.
2. **Les collisions du robot reprenaient les DAE d'affichage** : 52 000 à
   243 000 faces par lien, 1,1 million au total. Les caméras ne pèsent presque
   rien (0,158 → 0,174 sans elles). Retirer ces collisions : 0,17 → 0,96.

**Collisions allégées** (`feature/gazebo-collisions-legeres`, issue de
`fix/tri-yolo-launch`) : enveloppe extérieure de chaque DAE (voxelisée,
marching cubes, décimée à 3 000 faces), même repère. Matière ajoutée p99
≤ 1,8 mm sur le bras, ≤ 0,62 mm sur les doigts (pas de 0,5 mm). RTF 0,17 → 0,73
sans interface, 0,14 → 0,62 avec.

**Validation du tri avec les collisions allégées** — complète :

| Essai | Résultat | Durée |
|---|---|---|
| Graines 1 à 10, sans interface, YOLO seul | **40/40, tous au 1er essai** ; dépose à 7,1 mm médian du centre du bac (max 16,1) | 235-300 s par graine |
| Graine 7, interface + YOLO + DREAM + dashboard | **4/4 au 1er essai**, dépose 0 à 14 mm du centre | **4 min 34 s** (22 min 14 s avant) |

Référence d'Osama avec les DAE complets : 40/40 sur les graines 1-10.

**5 tests échouent déjà sur `main`**, sans rapport avec ces changements
(vérifié en mettant les changements de côté) : `test_joint_limits_coherence`
(2), `test_cameras_dream50k` (2), `test_dream_fk_compare` (1) — butées et
caméras du dernier merge. Et `pytest tests/` ne collecte rien :
`test_adaptive_pick_by_demo.py` fait un `skip` au niveau module.

### Décisions prises

- Pas d'enveloppe convexe ni de décimation directe des DAE : la première double
  le volume de link1, la seconde s'en écarte de 15 mm (soupes CAO de centaines
  à milliers de fragments).
- Les variables D3D12 restent hors du dépôt : elles casseraient le rendu sur
  une machine Linux native.
- `…_nogripper.urdf` (référence DREAM, invariant I7) non touché.

### Prochaines actions
1. [ROUGE] Faire valider PR #23 par Osama (modification du modèle physique ;
   40/40 mesuré, égal à sa référence). Après fusion de #22, rebasculer #23 sur `main`.
2. [ROUGE] Faire fusionner PR #22 (`fix/tri-yolo-launch`) : les deux défauts de
   lancement bloquent tout poste autre que celui d'Osama.
3. [JAUNE] Réparer les 5 tests en échec sur `main` et la collecte de `tests/`.
4. [VERT] `setup.py` : exclure `__pycache__` de `glob('scripts/*')`.

### Commande rapide de reprise
```bash
conda deactivate
cd ~/mycobot_ws && colcon build --base-paths src --packages-select mycobot_description mycobot_gateway --symlink-install
source install/setup.bash && cd src/mycobot_320pi_R6A
export VENV_DREAM=~/mycobot_ws/venv_dream      # D3D12/NVIDIA déjà dans ~/.bashrc
# démo complète (terminal 1)
ros2 launch mycobot_gateway tri_yolo.launch.py seed:=7 piece_reach:=0.28 dream:=true \
    dashboard:=true dream_rate:=1.0 dream_cameras:=front,right panel:=false dream_model:=vgg_tri_mix_ft_e10
# tri (terminal 2)
ros2 run mycobot_gateway sim_sorting_grasp --ros-args -p use_sim_time:=true \
    -p world_name:=tri_yolo -p pose_source:=perception -p max_attempts:=2
```

---

## État précédent (7 octobre 2026 — après-midi, étape 10 validée en simulation)
## Documentation du tri mise à jour ; test A2 en cours (30 octobre 2026, début d'après-midi)

- Spécification : annexe E ajoutée (EN), **version française complète** (docx) et versions HTML
  des deux, dans `Headless_Task-Grounded_Pick-and-Sort-and-Place_in_Gazebo/doc/`.
- Rapports EN et FR (docx + HTML) : addendum §44–58 depuis le dépôt de la PR #25 (11/10), avec
  les commandes pour tout refaire à la main, et la liste « pas encore fait » alignée sur E.9.
- Test A2 relancé à 13:17 (Paris), Gazebo avance en mode verrouillé (temps simulé 46,8 s à
  13:52) ; résultat attendu vers 15:40 dans `/workspace/eval/steplock_tests/A_compare.txt`.
- Code du mode verrouillé (`step_lock.py`, `state_reset.py`, `eval_*`) **toujours non commité** :
  il le sera avec les améliorations (relance automatique, instantanés conservés) après le test A.

## Mode verrouillé : remise à zéro exacte par pièce, test A en cours (29 octobre 2026, après-midi)

Objectif fixé par l'utilisateur : **recalculer** (politique + physique) dans la fenêtre Gazebo une
pièce d'un lot avec le résultat identique, sans repli sur la relecture.

- **Ajouté** : `scripts/gz_systems/state_reset.py` (système Gazebo en Python : remet les 12
  articulations et les 4 pièces à un instantané, vitesses à 0, consigne de vitesse à 0 dans
  l'`Update` avant la physique, répété sur les 10 pas jusqu'à la mise à jour des contrôleurs) ;
  `StepLock.snapshot/start_from` (instantané en début de pièce, remise « loin » pour forcer le
  redessin, consigne de maintien qui finit sur l'instantané, remise exacte) ;
  `--reset-from` / `RESET_FROM` (recalcul depuis les instantanés d'un lot, une pièce seule possible) ;
  démarrage en pause, robot au temps 0, pas-à-pas par blocs de 100 sans file d'attente.
- **Contrôle sans politique, réussi** : second passage à l'historique volontairement différent,
  remis à l'instantané du premier : états, poses des pièces et images des 3 caméras **identiques
  au bit** sur 1 s de trajectoire.
- **Sources trouvées et corrigées en route** : file d'attente de `multi_step` (le simulateur
  avançait pendant les pauses) ; commande de vitesse périmée de gz_ros2_control au pas de la
  remise ; freinage limité en effort (une remise ne suffit pas) ; requête de remise perdue
  (renvoi jusqu'à accusé) ; requête de pas perdue (renvoi si l'horloge de Gazebo n'a pas bougé) ;
  **commandes bras et pince en BEST_EFFORT** : une commande perdue sous charge donnait 1e-5 rad
  au pas 14 / 5 alors que départ, images et actions du 1er segment étaient identiques ; désormais
  envoyées 3 fois en pause.
- **PC** : Windows en « Modern Standby » de 11:21 à 13:09 (écran éteint après 60 min) : WSL figé.
  `powercfg /change monitor-timeout-ac 0` pour les longues séries ; batterie à 8 % sur secteur.
- Test A relancé à 13:48 (Paris) : A1 puis A2 depuis les instantanés d'A1.

## Test A du mode verrouillé : échec, cause trouvée, correctif partiel (29 octobre 2026, matin)

- **Test A** (Run B 20k, graine 17, deux passages verrouillés et enregistrés, 04:24-06:10 Paris) :
  mêmes issues (0/4, pavé jaune saisi non posé dans les deux), **pas identiques**. Départ identique
  (pièces au bit, bras à 1e-15 rad, pince à 2e-8) mais **la première image diffère** sur les trois
  caméras ; la politique part donc de 0,1-0,7° d'écart dès le pas 0, et les pièces 2-4 héritent de
  l'écart de la pièce 1. `/workspace/eval/steplock_tests/`.
- **Diagnostic sans politique** (deux passages, images enregistrées) : images **identiques pendant
  et après tout mouvement verrouillé** ; seule la première, après le démarrage libre, diffère de
  30-60 pixels isolés sur la surface du bras (≤ 15 niveaux). Interprétation : le moteur de rendu ne
  redessine un maillon que si sa pose change au-delà d'un petit seuil ; après le démarrage libre le
  bras reste dessiné à une pose qui diffère d'un passage à l'autre.
- **Correctif partiel** (`StepLock.warm_up`, appelé après le verrouillage) : bras écarté puis
  ramené et pince ouverte puis fermée, à l'identique : **1 pixel** d'écart sur deux caméras au lieu
  de 30-60, tout le reste identique. Insuffisant pour l'identité au bit.
- Correctif de fond proposé : plus aucune phase libre (verrouiller dès le temps 0, contrôleurs
  activés pendant des blocs de pas, pose d'observation prise en mode verrouillé), pour que l'état
  du bras soit identique au bit et non à 1e-15 près. En attente d'accord.

## Évaluation reproductible au bit près : parties 1-5 construites (29 octobre 2026, nuit)

Objectif : pouvoir rejouer dans la fenêtre Gazebo n'importe quelle pièce d'une évaluation, réussie
ou non, **avec le même résultat**. Le 27/10, la reprise de la graine 17 (pavé jaune) a divergé :
0,02° au départ → 2,3 mm à la fermeture → 13 mm un segment plus tard. Cause : la commande passe par
le temps réel (arrivée des messages, pauses, image la plus récente), pas la physique elle-même.

- **Partie 1, `--step-locked`** (`scripts/step_lock.py`, `eval_smolvla_tri_sort.py`,
  `eval_tri_seed.sh STEP_LOCKED=1`) : Gazebo n'avance que par blocs exacts de pas de 1 ms
  (`multi_step`), toute commande part pendant la pause, trajectoire datée du temps simulé,
  observations sur les instants caméra (10 Hz) avec images datées exactement, mouvements de durée
  fixe, PyTorch déterministe. Démarrage en pause : le robot naît au temps 0, si bien que la boucle
  des contrôleurs (100 Hz) et les caméras partagent la même grille dans chaque passage.
- **Partie 2, fenêtre en simple spectatrice** (`VIEWER=1`, `gui_client:=true`) : le même serveur
  sans fenêtre que le lot, plus `gz sim -g` qui ne fait qu'afficher.
- **Partie 3, empreinte par pièce** : sha256 de l'état de départ (pleine précision), de chaque pas
  (état, action), des poses des pièces et de chaque image vue par la politique.
- **Partie 4** : `compare_runs.py` (identique, ou premier écart : pas, grandeur) et
  `repeat_eval_gui.sh` (rejoue une graine d'un lot avec `VIEWER=1`, compare, fenêtre ouverte).
- **Partie 5** : `RECORD=1` (journal d'états Gazebo toutes les 20 ms, `<sortie>/gzlog`) et
  `play_eval_gui.sh` (relecture sans rien recalculer).
- **Contrôles faits (sans politique)** : blocs de 1/7/100/250 pas exacts ; deux passages de la
  graine 17 → **images des trois caméras identiques au bit**, boucle de contrôle sur l'instant
  caméra dans les deux ; état du bras différent de 4,4e-16 rad (reste du démarrage libre) ;
  journal enregistré et relu (tous les modèles présents).
- **Écart trouvé** : le `controller.yaml` du conteneur a `update_rate: 100`, celui du dépôt 500 ;
  tous les enregistrements et évaluations depuis le 16/10 ont tourné à 100 Hz. Rien changé.

Prochaine étape, **sur accord** (calcul CPU) : tests A (graine 17 deux fois, ~80 min), B (graine
17 avec la fenêtre spectatrice, ~45-60 min), C (graine 1001 deux fois, ~25 min) ; puis le lot de
50 graines en mode verrouillé (~15 h).

## Run B 20k dans Gazebo, format de l'article ROS2SmolVLA (28 octobre 2026, matin)

50 graines, 27/10 16:20 → 28/10 05:16 (Paris), toutes rc 0, aucune erreur, aucun OOM. Résultats :
`/workspace/eval/runB_paper/` (`paper_table.json`), tableau par `scripts/paper_table.py`.
« Placé après saisie » = placés / saisis, comme la colonne de l'article. Intervalles de Wilson à 95 %.

| | Article | Modèle du 13/10 | Run B 20k |
|---|---|---|---|
| En distribution : saisie | 78,3 % | 28/40 = 70,0 % [54,6 ; 81,9] | 23/40 = 57,5 % [42,2 ; 71,5] |
| En distribution : dépose | 72,5 % | 28/40 = 70,0 % [54,6 ; 81,9] | 22/40 = 55,0 % [39,8 ; 69,3] |
| En distribution : dépose après saisie | 92,5 % | 28/28 = 100 % [87,9 ; 100] | 22/23 = 95,7 % [79,0 ; 99,2] |
| Hors distribution : saisie | 76,6 % | 1/40 = 2,5 % [0,4 ; 12,9] | 2/40 = 5,0 % [1,4 ; 16,5] |
| Hors distribution : dépose | 46,9 % | 0/40 = 0 % [0 ; 8,8] | 1/40 = 2,5 % [0,4 ; 12,9] |
| Hors distribution : dépose après saisie | 61,2 % | 0/1 | 1/2 |
| Ensemble : saisie | 77,7 % | 29/80 = 36,2 % [26,6 ; 47,2] | 25/80 = 31,2 % [22,2 ; 42,1] |
| Ensemble : dépose | 63,6 % | 28/80 = 35,0 % [25,5 ; 45,9] | 23/80 = 28,8 % [20,0 ; 39,5] |
| Ensemble : dépose après saisie | 81,7 % | 28/29 = 96,6 % [82,8 ; 99,4] | 23/25 = 92,0 % [75,0 ; 97,8] |

- **Protocoles différents en distribution** : le 13/10 = tri complet des 4 pièces des graines 1-10
  depuis la pose d'observation (ses fichiers par graine perdus le 16/10, chiffres du tableau de
  l'époque) ; Run B = la cible enregistrée seule des graines 1001-1040, mêmes pièces pré-placées,
  même départ aléatoire. Hors distribution : même protocole (graines 11-20, 4 pièces, pose
  d'observation). L'article a son propre banc : comparaison d'ordre de grandeur seulement.
- **Modes d'échec** : hors distribution 34/40 « memorised spot » (fermeture à moins de 20 mm d'une
  saisie d'entraînement, loin de la pièce), 3 near miss, 1 wrong place, 1 saisi non posé, 1 trié ;
  en distribution 22 triés, 12 near miss, 4 memorised spot, 1 wrong place, 1 saisi non posé.
  **« never closed » : 0 sur 80.**
- En distribution par pièce (triés / 10) : cube rouge 10, cube bleu 5, pavé jaune 4, cylindre
  vert 3. Par nombre de pièces déjà dans les bacs (0/1/2/3) : 6/9, 4/8, 4/9, 8/14.
- Le Run B 20k reproduit ce qu'il a vu et ne localise pas les pièces nouvelles : c'est la
  motivation du Run C (encodeur entraîné, perte de position).

## Run B 20k dans Gazebo contre l'article, lancé ; rapport final du Run C amendé (27 octobre 2026, soir)

- **Évaluation Gazebo du Run B 20k lancée à 16:20 (Paris)**, accord donné. Conteneur 4 CPU / 8 Go,
  OMP 4, lot 1, hors ligne, sous `reap_children.py` : `/workspace/eval/runB_paper/run.sh`, suivi
  dans `/workspace/eval/runB_paper/progress.log`. Ordre : graine 1001 d'abord (essai en direct du
  nouveau mode), puis **hors distribution 11-20** (quatre pièces, pose d'observation, ≤ 120 min par
  graine), puis **en distribution 1002-1040** (la cible enregistrée seule, mêmes pièces
  pré-placées, même départ aléatoire, ≤ 45 min). Estimation : ~10 h + ~11 h, fin vers le
  28/10 en début d'après-midi. `failure_modes.py` après chaque graine ; « never closed » compté à
  part. Ne pas lancer d'autre calcul lourd sur le PC pendant ce temps.
- **`eval_tri_seed.sh PREPLACE=1`** : rejoue l'enregistrement (cible, 0-3 pièces dans leur bac,
  vérifiées contre `preplaced.json`, départ = tirage 0 de `default_rng(graine)`, identique aux
  `start_poses.jsonl` de 1001-1040). Graine 1001 : même placement à 0,0 mm.
- **`open_loop_check.py --before-close`** et amendement de `run_c_final_report` : jeu centré sur
  la saisie (5 départs, 30 à 10 images avant la fermeture enregistrée, 200 segments), décisif
  pour le point de saisie ; Run C 10000 contre Run B 20k et contre Run B 10k (échantillons égaux) ;
  note sur les points différents des calendriers de taux (Run C 5000 à 50 %, Run B 5k à 25 %).
  Run B 10k copié dans le conteneur (`kept/010000`, sha256 `e417e00e…44a30272`).

## Run C : échantillons égaux, correctif des points gardés, rapport final (27 octobre 2026, fin d'après-midi)

- **Run C 5000 contre Run B 5k** (mêmes données, 150 000 contre 160 000 échantillons ; boucle
  ouverte, images propres, graines 91-100) : Run C plus proche des enregistrements sur le bout
  (−14,0 mm [−22,8 ; −3,0]), les articulations (−1,57° [−3,59 ; −0,72]) et la pince (−0,008
  [−0,016 ; −0,003]) ; point de saisie −27,9 mm [−97,8 ; +3,6], l'intervalle contient encore 0.
  Run A 5k en référence : pince 0,022 (Run C 0,021, Run B 5k 0,029).
  `run_c_midway_checkpoint.follow_up_27_10.matched_samples_run_b_5k`.
- **Pas de `kept/005000` en session 1 : expliqué et corrigé** dans le pilote et le carnet (le 10 000
  aurait manqué aussi). Détail, effacements du pilote et sommes SHA-256 de
  `run/checkpoints/005000` : passation ci-dessous, « Correctif du 27/10 ». **La session 2 doit
  utiliser le carnet du 27/10** (`Downloads\smolvla_tri_sort_runC_aux_10k_27-10.ipynb`).
- **Rapport final du Run C fixé d'avance** (`probe_protocol.yaml`, `run_c_final_report`) : Run C
  10 000 contre Run B 20k en boucle ouverte (point de saisie, fermetures à moins de 20 mm) à côté
  de la sonde et de la tête, avec une phrase unique sur « meilleure localisation → meilleures
  saisies ».
- Évaluation Gazebo du Run B 20k (tableau façon article) : **toujours en attente de ton accord**.

## Run C : contrôle de mi-parcours, verdict « continuer » (27 octobre 2026, après-midi)

Point de reprise `run/checkpoints/005000/pretrained_model` (pas de `kept/005000` dans la sortie),
téléchargé par l'API Kaggle avec reprise par fichier et tailles vérifiées, dans
`Downloads\runC_s1\`. Contrôle sur le CPU du portable, hors ligne, conteneur à 4 CPU / 8 Go,
10:06-14:17 (heure de Paris).

- **Sonde linéaire sur le connecteur** (médiane, mm, Run C 5 000 contre smolvla_base) : haut 20,7
  contre 32,0, gauche 20,7 contre 38,8, droite 19,4 contre 38,6 ; intervalles à 95 % entièrement
  sous 0 sur les trois caméras. Pire nulle part : premier critère d'arrêt non atteint.
- **Échange d'images** (graines 91-100) : décalage du point de saisie +68,3 mm [+25,2 ; +109,0],
  part « donneur » 42 % → 68 %, écart +26 % [+3 ; +49]. Les deux bornes basses sont au-dessus de
  0 : second critère non atteint.
- **Verdict : continuer.** La session 2 peut tourner après la remise à zéro du quota du 31/10.
  Résultat : `probe_protocol.yaml`, `run_c_midway_checkpoint.result`.
- `probe_fit.py` plantait après les ajustements (liste d'encodeurs du 18/10 en dur) : corrigé.
  `probe_features.py --batch` (2 ici, pour la limite CPU).

**Trois contrôles rapides** (après-midi ; `run_c_midway_checkpoint.follow_up_27_10`) :

- **Saisies, images propres, graines 91-100** : pas encore d'amélioration mesurable. Point de
  saisie, Run C 5000 contre Run A 15k −17 mm [−75 ; +26], contre Run A 20k −11 mm [−78 ; +35],
  contre Run B 20k (mêmes données, encodeur figé) −27 mm [−55 ; +12] : tous les intervalles
  contiennent 0. Erreur de pince plus grande sur les trois, et Run C ferme moins souvent (24
  segments contre 29-31). Fermetures à moins de 20 mm : 1 à 2 sur 120 partout. Part « donneur »
  avec ses propres images : 42 % contre 36 % (Run A 15k) et 41 % (Run B 20k), écarts non
  significatifs.
- **Tête figée sur les 799 dispositions de sonde** : médiane 19,8 mm (p90 43,0) avec l'encodeur du
  Run C, 62,6 mm avec smolvla_base (≈ les 65,7 mm du démarrage à chaud).
- **Règle de validité de la sonde** : l'encodeur du Run C bat le plancher pixels de 52 à 57 % sur
  les trois caméras (il en faut 20 % sur 2) ; smolvla_base ne la passait que sur une.
- Sommes SHA-256 des 8 fichiers du point de reprise consignées (il n'y a pas de `kept/005000`).

Prochaine étape locale : évaluation Gazebo du Run B 20k pour le tableau façon article (19 graines,
~12-19 h), **pas avant ton accord**.

## Run C session 1 terminée (26 octobre 2026, matin)

37 042 s, arrêt à la limite de temps au pas 5 249 ; point de reprise `run/checkpoints/005000`.
Aucune condition d'arrêt (0 mise à jour sautée sur les pas 1-100, 4 sur la session, échelle fp16
finale 16 384) ; tête identique au démarrage à chaud aux 10 points de reprise, HEAD CHECK PASS.
Perte d'action 2,29 → 0,057, perte auxiliaire 0,138 → 0,002 (trames d'entraînement). 7,0 s/pas,
13,5 Go. Prochaine étape : contrôle de mi-parcours sur `run/checkpoints/005000/pretrained_model`.
Run B dans Gazebo, graine 11 seulement (PC en veille la nuit) : 15k 0/4, 20k 1/4.

## Note (25 octobre 2026, soir) : perte auxiliaire ~0 aux pas 1-40 du Run C

Réelle, pas un artefact : l'échantillonneur de LeRobot ne dépend que de (graine, époque), et le
démarrage à chaud a été ajusté avec la graine 1000, celle de l'entraînement. Les 40 premières mises
à jour (40 x 30 = 1 200 trames) sont exactement les trames de l'ajustement (vérifié :
`scripts/sampler_order.py`). Effet négligeable (0,4 % des mises à jour, en montée du taux), Run C
continue. Run D : tirer l'échantillon du démarrage à chaud avec une autre graine.
`probe_protocol.yaml`, `run_c_warm_start_overlap`.

## Passation : Run C session 2 (rédigée le 25 octobre 2026, soir)

Session 2 reprend le Run C là où la session 1 s'est arrêtée et le mène au pas 10 000. Elle se
lance **après la remise à zéro du quota Kaggle du 31/10** (minuit, heure de Kaggle), éventuellement
par un collègue sur un **autre compte Kaggle**. Elle demande environ **10 h** de quota GPU (4 750 pas à
7,0 s, mesuré en session 1, plus l'installation ; `SESSION_HOURS = 10.25` suffit).

### Condition de départ (obligatoire)

Ne lancer que si le résultat du contrôle de mi-parcours est écrit et commité dans
`Headless_Task-Grounded_Pick-and-Sort-and-Place_in_Gazebo/config/probe_protocol.yaml`, section
`run_c_midway_checkpoint`, champ `result`, avec le verdict **« continue »**. Ce verdict veut dire
qu'aucun critère `stop_if` de `run_c_midway_stop` n'est atteint :
- sonde linéaire sur le connecteur : l'erreur médiane n'est **pas** au-dessus de smolvla_base avec
  l'intervalle à 95 % de la différence entièrement au-dessus de 0 sur au moins 2 des 3 caméras ;
- échange d'images (graines 91-100) : la borne basse de l'intervalle à 95 % du décalage du point
  de prise **et** celle de la variation de la part « donneur » sont **au-dessus de 0**.

Le contrôle porte sur `kept/005000`, ou, si la session 1 s'est arrêtée avant 5 000, sur le point
de reprise le plus récent de sa sortie (pas sur `kept/002500`). Champ `result` à « not yet run »
ou verdict « stop » : **ne pas lancer**.

### Ce qu'il faut

1. **Le carnet** : `Headless_Task-Grounded_Pick-and-Sort-and-Place_in_Gazebo/training/smolvla_kaggle/smolvla_tri_sort_runC_aux_10k.ipynb`,
   branche `feature/sort-episodes`, **la version du 27/10** (correctif des points gardés,
   ci-dessous ; copie : `C:\Users\tomis\Downloads\smolvla_tri_sort_runC_aux_10k_27-10.ipynb`).
   Sur Kaggle : ouvrir le carnet de la session 1 → *File* → *Import Notebook* → ce fichier, puis
   vérifier que les deux entrées du point 4 sont toujours attachées. Seule la cellule du pilote
   et le texte d'introduction changent par rapport à la session 1 ; dans la cellule 1 :
   `SESSION_HOURS = 10.25`, `AUX_LAMBDA = 0.3`, `AUX_HEAD_FROZEN = True`, `TRAIN_STEPS = 10000`.
   Ne rien modifier d'autre.
2. **Le jeu de données Run C** :
   - même compte : `mycobot-tri-sort-c-400` (déjà sur Kaggle) ;
   - autre compte : soit le propriétaire le partage (page du jeu → *Settings* → *Sharing* →
     ajouter le nom d'utilisateur du collègue), soit le collègue téléverse
     `mycobot_tri_sort_C_s1001_1401.zip` (1 224 228 796 octets, sha256
     `0032e46fbf6f447bef62139c1e0bb2fd1b0b96976ec7dc026139b1e05a17c05c`) sous le nom de son
     choix. Le carnet vérifie `meta/SHA256SUMS` et le pilote exige 400 épisodes / 71 059 trames.
3. **La sortie de la session 1** (version « Complete » du carnet de la session 1) :
   - même compte : *Add Input* → *Your Work* → *Notebooks* → le carnet de la session 1 (sa
     dernière version) ;
   - autre compte : le propriétaire télécharge **toute la sortie** de la session 1 (onglet
     *Output*, téléchargement complet en zip, 7-10 Go) et la donne au collègue, qui la téléverse
     telle quelle comme nouveau jeu privé (ex. `runc-session1-output`). Il faut que s'y trouvent
     `run/checkpoints/<pas>/pretrained_model/` **et** `run/checkpoints/<pas>/training_state/`
     (les 5 fichiers de LeRobot, dont `optimizer_state.safetensors` et `scheduler_state.json`, plus
     `grad_scaler.json`), plus
     `kept/002500/`. La session 1 s'est arrêtée au pas 5 249 : le point de reprise est
     `run/checkpoints/005000/` et il n'y a pas de `kept/005000/` (le pilote le crée à la reprise).

### Correctif du 27/10 : points gardés (`kept/`)

**Pourquoi la session 1 n'a pas de `kept/005000`.** Le pilote ne gardait les poids d'un pas
multiple de 2 500 qu'au moment où il élaguait ce point de reprise, c'est-à-dire une fois le
suivant enregistré (`prune_checkpoints`). Le 5 000 a été enregistré à 04:50 (Paris) le 26/10, la
session s'est arrêtée au pas 5 249, avant l'enregistrement du 5 500 : le 5 000 est resté `last`,
jamais élagué, donc jamais gardé. Il est intact dans `run/checkpoints/005000/`. À la reprise, le
pilote l'aurait de toute façon copié dans `kept/005000` (cas « resumed from », déjà prévu). Le
7 500 aurait été gardé à l'élagage, mais le **10 000**, dernier point du Run C, ne l'aurait
jamais été : il serait resté seulement dans `run/checkpoints/010000/`.

**Correctif** (`smolvla_kaggle_driver.py`, `prune_checkpoints`) : les poids d'un pas multiple de
`KEEP_EVERY` sont **copiés** dans `kept/<pas>/pretrained_model` dès que ce pas devient `last`
(enregistrement complet), en passant par un nom temporaire (`pretrained_model.partial`), si bien
qu'une session tuée en pleine copie ne laisse pas de `kept/` partiel. Testé hors GPU sur des
dossiers factices passés par les fonctions du pilote : la session 1 telle qu'elle s'est déroulée
donne désormais `kept/002500` et `kept/005000` (l'ancien pilote : `kept/002500` seul) ; la session 2
donne `kept/002500, 005000, 007500, 010000`, chacun avec les poids de son pas, et l'entrée reste
intacte. Disque Kaggle au pire ~14 Go (4 × 1,8 Go gardés + 2 points de reprise de 3,4 Go).

**Ce que le pilote efface, et rien d'autre** : `run/checkpoints/<pas>` plus anciens que `last`
(après la copie ci-dessus) ; `run/checkpoints/<pas>` plus récents que `last` après l'arrêt (écrits
à moitié) ; `run/` entier seulement pour un départ à zéro sans point de reprise attaché (d'où la
ligne `resuming from step 5000` à vérifier) ; les dossiers temporaires des modes de contrôle. Jamais
`kept/`, jamais l'entrée attachée (en lecture seule sur Kaggle de toute façon).

**Sommes SHA-256 de `run/checkpoints/005000/pretrained_model`** (sortie de la session 1, copie
`Downloads\runC_s1\` et copie du conteneur identiques fichier par fichier ; tailles vérifiées
contre la liste de Kaggle) :

| Fichier | SHA-256 |
|---|---|
| `model.safetensors` (1 800 257 992 o) | `342e480332bdeccecefc55dffb5f138e420ea4ebbc274380ed8eecc23bfb807a` |
| `aux_head.safetensors` | `f788d7f6c764ce31f0702ad004582a9007a96772eff43769c961f0b8f4ea66c8` |
| `config.json` | `647a1bbe2e54c72726a01a91aa9d09911f4688ee987e8eda43c66e0bc2ab961a` |
| `train_config.json` | `e7ecd27b575112957b078ebbfcc0b4174bd168e82069d1edd1eba51e25d4dd83` |
| `policy_preprocessor.json` | `7b404a7d24a5e7a040cd3634dcc553e936c2b6a8fae14fbf95cb5d1ee1c83494` |
| `policy_postprocessor.json` | `3b51f092c70c710ce0213ee1b63bf51b4878ec67828dd2d67daf9ef51081a41a` |
| `policy_preprocessor_step_5_normalizer_processor.safetensors` | `60751665be1537afcfa04120747864280f53898a85bd41e0269b564476c66aea` |
| `policy_postprocessor_step_0_unnormalizer_processor.safetensors` | `60751665be1537afcfa04120747864280f53898a85bd41e0269b564476c66aea` |

Le `kept/005000/pretrained_model` que la session 2 créera à la reprise est une copie de ce dossier :
mêmes sommes attendues.
     Sans `training_state` complet, le pilote repart de zéro.
4. **Réglages de session** : *GPU T4 x2*, *Internet On*, **exactement deux entrées** : le jeu
   Run C et la sortie de la session 1. Puis *Save Version* → **Save & Run All (Commit)**.

### À vérifier dans le journal

| Moment | Ligne attendue |
|---|---|
| ~15 s | `DATASET PASS` (sinon : mauvais jeu ou deux jeux Run C attachés) |
| ~2 min | `400 episodes, 71059 frames` |
| ~2 min | `carried kept weights of step 002500 forward`, puis `kept weights of step 005000 (resumed from)` |
| ~2 min | **`resuming from step N`**, N = dernier point de reprise de la session 1 (pas `fresh run`) |
| ~3 min | `aux head (8, 184320) from …/checkpoints/00N/pretrained_model/aux_head.safetensors, weight sum -0.0800367; … lambda 0.3, head frozen` |
| ~3 min | deux groupes d'optimiseur (`connector, expert` et `vision … lr 1e-05`), **aucun** `aux head` ; `freeze=runC … total 198.1 M` |
| ~3 min | `fp16 loss scaler restored: scale X`, avec X ≥ 1024 |
| premiers pas | `step:N+10`, `N+20`… (pas `step:10`) ; `aux_loss` autour de 0,1-0,5 |
| tous les 500 pas | `aux head frozen: identical to aux_head_init.safetensors True, weight sum -0.0800367` |
| pas 7 500 | `kept weights of step 007500` (dès l'enregistrement du 7 500) |
| pas 10 000 | `kept weights of step 010000` |
| fin (~10 h) | `TRAINING COMPLETE`, puis `HEAD CHECK PASS` |

`GUARD STOP` à un moment quelconque : ne pas relancer, envoyer la ligne et les 20 précédentes.
Les traces `libtorchcodec` sont sans conséquence.

### À récupérer à la fin

`kept/002500/`, `kept/005000/`, `kept/007500/`, `kept/010000/` (`pretrained_model/` de chacun ;
le 10 000 est aussi dans `run/checkpoints/010000/`, inutile de le prendre deux fois),
`train_summary.json`, `runc_final_head.json`, `logs/`. Vérifier `kept/005000` contre les sommes
ci-dessus. Ensuite : `run_c_gate` (sonde et échange d'images) sur ces points, avant tout passage
dans Gazebo, et le rapport final (`probe_protocol.yaml`, `run_c_final_report`).

## État actuel (25 octobre 2026 — midi, carnet Run C prêt)

### Ce qui a été accompli
- **Préparation Run C sur T4** : tout PASS, **λ = 0,3**. Mais la tête auxiliaire au taux 1e-3
  explose au premier pas (perte 0,13 → 10 216, échelle fp16 → 2).
- **Décision** : tête figée à son démarrage à chaud (65,7 mm). Taux ~1e-8 écarté (non testé) ;
  traits normalisés = candidat Run D. Inscrit dans `probe_protocol.yaml` (`run_c_settings`).
- **Conditions d'arrêt** dans le pilote et le protocole, plus contrôle final de la tête
  (identique, somme −0,0800367). Testées hors GPU.
- **Carnet `smolvla_tri_sort_runC_aux_10k.ipynb`** copié dans `C:\Users\tomis\Downloads`.

### Prochaines actions
1. [ROUGE] Lancer le Run C (l'utilisateur), jeu `mycobot-tri-sort-c-400` seul ; ~18,5 h de GPU
   en deux sessions.
2. [ROUGE] Entre les sessions : sonde et échange d'images sur `kept/005000` (`run_c_midway_stop`).
3. [JAUNE] Évaluation Gazebo du Run B (15000 contre 020000) : accord et durée annoncée d'abord.

## État actuel (25 octobre 2026 — matin, Run B terminé, préparation du Run C sur Kaggle)

### Ce qui a été accompli
- **Run B terminé** sur Kaggle : 20 000 pas, perte finale 0,036 (0,055 à la fin de la première
  session), pic 12,4 Go ; deuxième session 24/10 19:33 → 25/10 02:04 (Paris). Sortie téléchargée
  dans `C:\Users\tomis\Downloads\results (3)\` (`run/checkpoints/020000`, `kept/005000`,
  `010000`, `015000`).
- **Run C, démarrage à chaud** (CPU) : extraction des traits 06:29 → 07:41, ajustement ridge :
  **65,7 mm** médiane (p90 122,5) contre **133,8 mm** pour la position moyenne ; pave_jaune
  le plus faible (83,5 mm, p90 158,9 au-dessus de son plancher).
- **Calibration de λ sur CPU interrompue** : lancée à 07:58 au lot de 6 sans limites, WSL a
  redémarré à 08:13 (Paris) avant le premier lot. Aucun résultat ; les fichiers du conteneur ont
  survécu. Nouvelle règle : tout calcul SmolVLA sur CPU sous `docker update --cpus 4 --memory 8g
  --memory-swap 8g`, `OMP_NUM_THREADS=4`, lot ≤ 2, avec accord et durée annoncée ; de préférence
  sur Kaggle. Limites posées sur `gazebo_to_lerobot` le 25/10.
- **Carnet `smolvla_runC_prep_t4.ipynb`** et **zip `mycobot_tri_sort_C_s1001_1401.zip`**
  (1 224 228 796 octets, sha256 `0032e46f…a17c05c`) dans `C:\Users\tomis\Downloads`.

### Décisions prises
- λ, le recouvrement, la reprise avec la tête et le chargement se vérifient sur un T4 (environ
  50 min), pas en local.
- Nouveau jeu Kaggle **`mycobot-tri-sort-c-400`** ; `mycobot-tri-sort-b-400` reste inchangé.
- Seuil de recouvrement fixé avant l'exécution : ≤ 0,05 (≈ 1 trame sur 60 attendue par hasard).

### Prochaines actions
1. [ROUGE] Téléverser le zip comme `mycobot-tri-sort-c-400`, lancer le carnet de préparation
   (l'utilisateur), rapporter `runc_prep_results.json`.
2. [ROUGE] Inscrire λ, les 65,7 mm et le choix du lot de 6 dans `config/probe_protocol.yaml`
   avant tout lancement du Run C ; construire le carnet du Run C.
3. [JAUNE] Évaluation Gazebo du Run B (15000 contre 020000, graines 11-15) : SmolVLA sur CPU,
   donc accord et durée annoncée d'abord.

### Commande rapide de reprise
```bash
# Docker Desktop ouvert sous Windows
docker start gazebo_to_lerobot
docker update --cpus 4 --memory 8g --memory-swap 8g gazebo_to_lerobot
```

## État actuel (24 octobre 2026 — matin, lot B converti, carnet Run B prêt)

### Ce qui a été accompli
- **Lot 1051-1400 terminé** le 21/10 à 05:25 (Paris) : 348 / 350 du premier coup ; seuls 1098
  et 1099 (incident mémoire du 19/10) en échec.
- **1098 et 1099 réenregistrées** le 23/10 (14:19-14:35), OK ; les tentatives ratées sont de côté
  en `seed_NNNN.incomplete_<heure>`.
- **Graine 1234 écartée** : `verify_preplaced_batch` y trouvait 2 épisodes (première prise ratée,
  reprise réussie). Réenregistrée : même échec, même reprise, même écart +6/+3 mm — la scène est
  déterministe. Dossier renommé `seed_1234.excluded_retry_both_runs` ; **graine 1401** enregistrée
  à sa place, OK.
- Le portable s'est mis en veille ~10 h le 23/10 (14:46 → ~01:20) : la graine 1234 a repris à
  la sortie de veille, sans dommage.
- `verify_preplaced_batch` 1001-1401, enregistrements puis jeu converti : **400 OK** ; seul
  signalement, 1234 « non enregistrée » (voulu). Pièces pré-triées 0/1/2/3 : 114/98/99/89 ;
  cibles 101/99/100/100.
- Conteneur redémarré (0 zombie), conversion `local/mycobot_tri_sort_B_s1001_1401` :
  **400 épisodes, 71 059 trames**, 154-214 par épisode (médiane 176), 1,2 Go.
- Zip `mycobot_tri_sort_B_s1001_1401.zip` (sha256 `1428ed00…46ae1`, 14 fichiers, CRC bon), rechargé
  par LeRobot depuis le zip : 400 / 71 059, images des trois caméras décodées au début, au milieu
  et à la fin. Copié dans `C:\Users\tomis\Downloads` avec le carnet.
- **Carnet Run B** : mêmes arguments `lerobot-train` que Run A (comparés par programme), pilote du
  dépôt avec garde sur le nombre d'épisodes et de trames.

### Prochaines actions
1. [ROUGE] Feu vert de l'utilisateur, puis : téléverser le zip comme `mycobot-tri-sort-b-400`,
   lancer le carnet (session 1 ≈ 10,5 h jusqu'au pas ~13 000, session 2 ≈ 6,5 h).
2. [JAUNE] Pendant Run B : préparation de Run C sur le jeu complet (étiquettes, démarrage à
   chaud, λ, tests CPU restants) ; erreur du démarrage (mm) et λ dans le protocole.

### Commande rapide de reprise
```bash
docker exec gazebo_to_lerobot /workspace/venv_lerobot/bin/python /workspace/src/scripts/verify_preplaced_batch.py /workspace/tri_sort_B 1001 1401 --dataset /workspace/tri_datasets/local/mycobot_tri_sort_B_s1001_1401
```

## État actuel (19 octobre 2026 — nuit, code de la tête auxiliaire de Run C ; tests en partie reportés)

### Ce qui a été accompli
- Note de conception D1-D6 approuvée, plus : démarrage à chaud de la tête par la ridge de la
  sonde sur le connecteur de smolvla_base gelé, λ calibré après, erreur du démarrage (mm) et λ
  consignés dans le protocole avant le lancement.
- Code écrit (`build_aux_labels.py`, `aux_warm_start.py`, pilote). **Tests CPU passés** sur le lot
  B 1001-1050 (taille de test, valeurs non retenues) :
  - étiquettes : 0 écart avec les fichiers d'épisode ; 3970 / 3970 trames tenues masquées ;
  - masquage de la perte : étiquette masquée changée → même perte, même gradient ;
  - caractéristiques par le chemin d'entraînement (300 trames) ; ridge : 100 mm contre 143 mm pour
    `floor_mean` (50 dispositions seulement) ; la tête reproduit la ridge à 6e-9 ;
  - calibration : groupes d'optimiseur vision 1e-5 / base / tête 1e-3 ; λ = 0,3 (exact 0,27) sur
    des trames non ajustées (part 0,0). **Défaut trouvé** : avec la même graine l'échantillonneur
    rendait les trames du démarrage (perte aux. 0,0004, λ gonflé à 10) ; calibration désormais à
    graine + 1 avec la part rapportée.
- **Incident enregistrement** : le contrôle d'accumulation Run C sur CPU a saturé la mémoire
  (4,4 Go d'échange) pendant l'enregistrement : graine 1098 en échec (vérification `gz topic`
  hors délai) et 1099 bloquée (arrêtée à 21:55, sans COMPLETE). **À réenregistrer en fin de lot.**
  Plus aucun test de la taille de Run C pendant l'enregistrement.

### Décisions prises
- Règle confirmée : aucun calcul lourd sur CPU pendant un enregistrement.
- Ordre de mercredi, fixé par l'utilisateur :
  1. réenregistrer 1098 et 1099 ; `verify_preplaced_batch` doit confirmer qu'aucune donnée
     partielle des tentatives ratées ne reste ; redémarrer le conteneur ; convertir ;
  2. écrire le carnet Run B et demander le feu vert pour le lancer sur Kaggle (quota de cette
     semaine) ;
  3. pendant que Run B s'entraîne : préparation de Run C sur le jeu complet (étiquettes,
     démarrage à chaud, λ, tests CPU restants), erreur du démarrage (mm) et λ consignés dans le
     protocole.

### Prochaines actions
1. [ROUGE] Mercredi, fin de l'enregistrement : retirer `seed_1098/COMPLETE` (1099 n'en a pas),
   relancer `record_tri_batch.sh 1098 1099` sous `reap_children.py` (le script met les anciens
   dossiers de côté en `seed_NNNN.incomplete_<heure>`, que `convert_tri_sort.sh` ignore : il ne
   prend que `seed_` + 3 ou 4 chiffres) ; `verify_preplaced_batch.py ... 1001 1400` ; redémarrer
   le conteneur ; convertir ; vérifier le jeu.
2. [ROUGE] Carnet Run B, puis feu vert de l'utilisateur pour Kaggle.
3. [ROUGE] Pendant Run B : préparation de Run C sur le jeu complet (voir décisions), tests CPU
   restants (accumulation et reprise avec la tête, point de contrôle Run C chargé par l'outil
   boucle ouverte), consignation dans le protocole, carnet Run C.

## État actuel (19 octobre 2026 — soir, accumulation validée sur T4 : Run C prêt côté contrôles)

### Ce qui a été accompli
- **Accumulation, lot 6 contre 2 × 3 sur T4 : PASS** selon la règle engagée (le critère
  d'amplification décidé avant n'a pas servi). Pas 2 et 4 sautés par le facteur d'échelle fp16
  (débordement à 65536, divisé par 2), 4 pas jugés. Gradients 0,07-0,12 % (limite 1 %), mise à
  jour 3,8 % au pas 1 puis 0,13-0,29 % (limite 5 %), norme ≤ 1,3e-4, perte ≤ 1,0e-4.
  L'amplification mise à jour / gradient vaut ~30 au pas 1 (accumulé 32, plancher 35) et tombe à
  ~4 puis ~1,4 : l'effet du premier pas d'Adam, comme prévu ; les 6,0 % du lot 8 en venaient.
  Pic nvidia-smi 12 441 Mo.
- **Les deux contrôles de Run C sont passés sur T4** : accumulation et reprise (facteur d'échelle
  restauré). Résultats dans `config/probe_protocol.yaml` (`accumulation_check`).

### Prochaines actions
1. [ROUGE] Reste du code de Run C : LR de vision bas, tête auxiliaire de position, carnet
   d'entraînement (lot 30 = 6 × 5, poids gardés tous les 2 500 pas).
2. [JAUNE] Tableau mémoire 4 / 6 / 8 : facultatif désormais (micro-lot 6 mesuré à 13 285 Mo avec
   l'état de l'optimiseur).
3. [JAUNE] Fin de l'enregistrement 1051-1400 (mercredi) : vérifier, convertir ; puis Run B.

## État actuel (19 octobre 2026 — fin d'après-midi, contrôles T4 de Run C ; enregistrement 1051-1400 lancé)

### Ce qui a été accompli
- **Enregistrement 1051-1400 lancé à 16:07** (Paris) sous `reap_children.py` ; graine 1051 OK en
  6,8 min, 0 zombie. Fin attendue mercredi ~04:00-08:00.
- **Premier passage T4 de `smolvla_runC_checks_t4.ipynb`** (~26 min) :
  - **Reprise : PASS.** Coupée après 100, reprise du point 100 : pas final 200 / 200, calendrier
    identique, aucun pas manquant, perte moyenne après reprise 0,4043 contre 0,4042 (marge
    ±0,030). **Facteur d'échelle fp16 restauré** (compteur de croissance 200 des deux côtés ; 100
    s'il ne l'avait pas été), aucune mise à jour sautée. Deux courses neuves de même graine
    diffèrent déjà un peu (pas 97-100) : le GPU n'est pas déterministe.
  - **Accumulation, lot 8 contre 2 × 4 : ÉCHEC selon la règle engagée**, un seul pas jugé avant
    l'épuisement mémoire du pas 2 (l'état de l'optimiseur y apparaît). Pas 1 : perte 6,5e-5,
    norme 7e-6, gradients 0,26 % (vision 0,41 %, connecteur 0,16 %, expert 0,08 %), tous sous
    1 % ; mise à jour des poids 6,0 % (vision 8,0 %, connecteur 5,1 %) au-dessus de 5 %.
    Explication probable : au premier pas d'Adam chaque poids bouge d'environ ± lr, les poids de
    gradient quasi nul changent de sens sur l'arrondi fp16. **Elle ne sera acceptée que si le
    plancher (le même lot entier deux fois) montre un écart comparable** ; consigné dans le
    protocole dans les deux cas.
  - **Mémoire** : pic nvidia-smi **13 285 Mo** au micro-lot 6 avec l'état de l'optimiseur, soit
    ~2,0 Gio libres sur 15 360 Mio ; Run C (lot de 30 entier sur le GPU, +0,2 Go) ~1,8 Gio :
    **micro-lot 6 retenu** (règle ≥ 1,5 Gio). Mon estimation précédente (« sous 1,5 ») était trop
    pessimiste. 4,8 échantillons/s : 10 000 pas de 30 ≈ 17,5 h.
- **Pilote corrigé** : l'état de l'optimiseur du contrôle d'accumulation allait dans la sortie
  Kaggle (1,5 Go laissés par l'épuisement mémoire) ; il va dans /tmp et est effacé même en cas
  d'échec ; le tableau affiche l'écart de mise à jour du plancher. Carnet par défaut :
  `MODES = ["accumcheck"]`, lot 6 contre 2 × 3. Testé sur CPU.

### Décisions prises
- Accumulation relancée à 6 contre 2 × 3 (~10 min, approuvé). Critère de mise à jour accepté
  seulement si le plancher montre un écart comparable. Contrôles futurs : juger la mise à jour
  après plusieurs pas ou en excluant les poids de gradient quasi nul.
- Run C : micro-lot 5 (× 6 = 30) sans autre discussion si le pic et le tableau 4 / 6 / 8
  laissent moins de 1,5 Gio au micro-lot 6.

### Prochaines actions
1. [ROUGE] `accum_check.json` du passage à lot 8 (écart de mise à jour du plancher au pas 1).
2. [ROUGE] Relance de l'accumulation (carnet réimporté), puis consigner le résultat dans le protocole.
3. [ROUGE] Tableau mémoire 4 / 6 / 8.
4. [JAUNE] Fin de l'enregistrement mercredi : vérifier, convertir, vérifier le jeu.

## État actuel (19 octobre 2026 — après-midi, Run C : encodeur entier, accumulation et reprise testées sur CPU)

### Ce qui a été accompli
- **Sonde par couche de smolvla_base** (règle `layer_probe` engagée avant les mesures,
  3640c357) : sonde linéaire, médiane mm haut / gauche / droite. Dernière couche (référence)
  32,8 / 39,2 / 38,7 ; couche 4 27,6 / 35,7 / 36,7 ; **couche 6 (la meilleure) 25,1 / 32,7 /
  32,9** ; couche 8 26,7 / 33,2 / 33,1 ; couche 12 avant normalisation 32,1 / 38,0 / 36,8.
  La règle engagée : bornes **≤ 26,2 / 31,3 / 30,9 mm** (IC de la différence hors de 0) sur au
  moins 2 caméras sur 3, jugée sur les couches 4 et 8. Couches 4 et 8 : aucune caméra sous sa
  borne. Couche 6 (rapportée, non jugée) : sous la borne sur la caméra du haut seulement (1 sur
  3). **Verdict : encodeur entier.** Les couches du milieu localisent un peu mieux que la
  dernière (~6 mm, IC hors de 0), pas assez pour la règle.
  *(Corrigé le 19/10 au soir : la première version de cette entrée présentait la couche 8 comme
  la meilleure et la règle en pourcentage.)*
- **Accumulation de gradient** dans le lanceur du pilote Kaggle (pilote restauré :
  `training/smolvla_kaggle/smolvla_kaggle_driver.py`). Sur CPU, gel de Run C, fp32 :
  gradients identiques au lot entier à 4e-7 près (groupes ~1,5e-6), avec des remplissages
  inégaux ; les seuls écarts sont les biais `k_proj` de la vision, de gradient nul par
  construction (bruit ~1e-8). Mode `accumcheck` de bout en bout (expert seul, la RAM du conteneur
  ne tient pas le gel de Run C avec les copies) : PASS sur 3 pas.
- **Reprise** (mode `resumecheck`, gel de Run C, 12 pas, coupée après le pas 5, reprise du 4) :
  PASS — pas final 12 / 12, calendrier de LR identique, aucun pas manquant, perte moyenne après
  reprise 1,08 contre 1,31 (écart dans 2 erreurs types, 0,57).
  - **Défaut trouvé et corrigé** : une session coupée pendant une sauvegarde laissait un point
    de contrôle partiel que la session suivante reprenait (plantage) ; il faut désormais les cinq
    fichiers de `training_state`.
  - **Tracé** : l'ordre des données après reprise est exact (mêmes trames aux pas 5-8) ; le bruit
    et les temps du flow matching diffèrent (le nouveau chargeur tire une fois dans l'état
    aléatoire restauré). Sans conséquence, d'où la comparaison des pertes en moyenne.
  - LeRobot ne sauve pas le facteur d'échelle fp16 : il repartait à 65536 après reprise.
    **Corrigé le soir** : le lanceur l'écrit dans `training_state/grad_scaler.json` et le restaure
    (aller-retour testé sur CPU avec un vrai `GradScaler`) ; mises à jour sautées signalées.
- Carnet **`smolvla_runC_checks_t4.ipynb`** (~40 min de T4) : lot 8 contre 2 × 4 (seuils fixés
  avant : gradients et perte à 1 %, mise à jour à 5 %), puis reprise à 2 × 6 sur 200 pas.
  **Pas lancé.**
- Règle d'arrêt entre les deux sessions de Run C engagée (`run_c_midway_stop`).

### Décisions prises
- Run C sur Kaggle gratuit, **encodeur entier**, **lot 6 × 5 accumulés (effectif 30)**, sauf si
  le tableau 4 / 6 / 8 donne moins de 1,5 Gio de marge au lot 6 ; ~19 h en deux sessions.
- Poids gardés tous les **2 500 pas** (`KEEP_EVERY`), sauvegarde de reprise toutes les 500.
- Entre les deux sessions : sonde + échange d'images sur le dernier point gardé ; arrêt si
  l'encodeur localise moins bien que smolvla_base (IC au-dessus de 0 sur 2 caméras sur 3) ou si
  l'un des deux critères d'échange échoue.
- Ordre : enregistrement 1051-1400, puis Run B ; Run C la semaine suivante. Aucune course Kaggle
  sans accord.

### Prochaines actions
1. [ROUGE] Tableau de mémoire 4 / 6 / 8 (en attente) → confirmer le lot 6.
2. [ROUGE] Carnet `smolvla_runC_checks_t4.ipynb` sur T4 — sur accord.
3. [ROUGE] Graines 1051-1400 — sur confirmation (portable sur secteur, sans veille), ~37 h,
   fin mercredi acceptée. Conteneur nettoyé le 19/10 (redémarré : 1052 zombies) ; lancer sous
   `reap_children.py` (commande ci-dessous).
4. [JAUNE] Reste du code de Run C : LR de vision bas, tête auxiliaire de position (seulement
   pendant l'entraînement), carnet d'entraînement (lot 30 = 6 × 5, `KEEP_EVERY` 2500).
5. [JAUNE] Carnet Run B (réglages de Run A, ≥ 400 dispositions) après l'enregistrement.

### Commande rapide de reprise
```bash
# Résultats de la sonde par couche
docker exec gazebo_to_lerobot cat /workspace/probe/fit_layer.log
# Enregistrement 1051-1400 (sur confirmation seulement), sous le récolteur de zombies
docker exec -d gazebo_to_lerobot bash -c 'TRI_HOME=/workspace/tri_sort_B RANDOM_START=1 PREPLACE=1 python3 /workspace/src/scripts/reap_children.py /workspace/src/scripts/record_tri_batch.sh 1051 1400'
```

## État actuel (19 octobre 2026 — matin, mesure mémoire Run C : lot 16 épuise la mémoire)

### Ce qui a été accompli
- **Mesure mémoire sur Kaggle (lots 16 / 20 / 24) : mémoire épuisée dès le lot 16**
  (pic nvidia-smi 14 903 Mo). Bon gel vérifié sur T4 : 198,1 M entraînables, langage gelé.
- **Erreur de l'estimation** : elle supposait que la course 36k entraînait les 450 M
  paramètres. En fait la 36k avait **déjà le gel de Run C** (`TRAIN_VISION`, 198,1 M) et
  culminait à 9,21 Gio au lot 4. Recalculé : ~4,7 Gio fixes + ~1,1 Gio par échantillon, donc
  lot 6 ≈ 11,5 Gio, lot 8 ≈ 13,7 Gio (limite), lot 16 ≈ 22,7 Gio.
- Carnet ramené aux lots 4 / 6 / 8, avec `expandable_segments` comme la 36k. **Pas relancé.**

### Prochaines actions
1. [ROUGE] Relancer la mesure (lots 4 / 6 / 8, ~15 min) — sur accord.
2. [ROUGE] Graines 1051-1400 dès confirmation (portable sur secteur, sans veille).
3. [JAUNE] Run C : lot effectif 32 = 8 × 4 ou 4 × 8 ; ~6,7 s par pas de 32 (36k : 4,8 échantillons/s),
   10 000 pas ≈ 19 h, 15 000 ≈ 28 h.

## État actuel (19 octobre 2026 — journée, mesure mémoire Run C prête, porte de Run C)

### Ce qui a été accompli
- Accord pour les graines 1051-1400 : **lancement quand le portable peut rester sur secteur
  et éveillé** (confirmation attendue).
- **Carnet de mesure mémoire T4** `training/smolvla_kaggle/smolvla_runC_memcheck_t4.ipynb` :
  gel de Run C (198,1 M entraînables : vision 86,4, connecteur 11,8, expert 99,9 — vérifié sur
  CPU), lots 16 / 20 / 24. Accord donné ; à lancer sur Kaggle.
- **Porte de Run C** (addendum `run_c_gate` de `config/probe_protocol.yaml`) : sonde améliorée
  **et** échange d'images qui déplace toujours la saisie. Recalculé sur les données du 19/10 :
  Run A 15k passe (+81,6 mm [+32,8 ; +122,3] ; part donneur +46 % [+23 ; +67]), 36k@36k échoue
  (+2,3 mm [−27,5 ; +12,2] ; +6 % [−4 ; +16]). La règle porte sur la variation de la part
  donneur, pas sur la part seule : 36k est déjà à 64 % avec ses propres images.

### Prochaines actions
1. [ROUGE] Mesure mémoire sur Kaggle (lots 16 / 20 / 24), puis choix du lot et de l'accumulation.
2. [ROUGE] Graines 1051-1400 dès confirmation (portable sur secteur, sans veille).
3. [JAUNE] Code de Run C après la mesure.

### Commande rapide de reprise
```bash
docker exec -d gazebo_to_lerobot bash -c 'TRI_HOME=/workspace/tri_sort_B RANDOM_START=1 PREPLACE=1 /workspace/src/scripts/record_tri_batch.sh 1051 1400'
```

## État actuel (19 octobre 2026 — matin, lot B 1001-1050 vérifié et converti)

### Ce qui a été accompli
- **Lot 1002-1050 terminé à 05:04** (Paris), sans incident : 50 graines, 50 épisodes OK.
  Médiane 6,2 min par disposition (5,4-6,9) hors concurrence CPU ; 24 Go de bags.
- **`verify_preplaced_batch.py` 1001-1050 : 0 problème**, sur les enregistrements puis sur le
  jeu converti. Pièces déjà triées 0/1/2/3 : 11/11/10/18 (compatible avec l'uniforme, khi² p ≈ 0,35).
  Cibles : pavé jaune 13, cylindre vert 13, cube bleu 12, cube rouge 12. Aucune cible déplacée,
  chaque pièce pré-triée dans son bac au début et à la fin, aucune autre pièce bougée de plus d'1 mm.
- **Jeu `local/mycobot_tri_sort_B_s1001_1050`** : 50 épisodes, 8 954 images, 159-214 images par
  épisode (médiane 178), pas de temps 0,1 s, la bonne consigne par épisode, 147 Mo.
- Le contrôle `--dataset` demande pandas : il tourne dans `/workspace/venv_lerobot` (RUNNING.md corrigé).

### Prochaines actions
1. [ROUGE] Graines 1051-1400 (350 dispositions, ~37 h, ~170 Go de bags), sur accord.
2. [JAUNE] Run C : taille de lot à confirmer sur Kaggle (lot 16 / 20 / 24), sur accord.

### Commande rapide de reprise
```bash
docker exec -d gazebo_to_lerobot bash -c 'TRI_HOME=/workspace/tri_sort_B RANDOM_START=1 PREPLACE=1 /workspace/src/scripts/record_tri_batch.sh 1051 1400'
```

## État actuel (19 octobre 2026 — nuit, test d'échange d'images, lot B 1001-1050 en cours)

### Ce qui a été accompli
- **Test d'échange d'images** (`open_loop_check.py --swap-images`, graines réservées 91-100,
  120 tronçons, 40 épisodes) : chaque épisode reçoit les images de la même pièce sur la graine
  suivante, avec son propre état et sa consigne. IC 95 % par bootstrap sur les épisodes.

  | | pointe, échangé − propre | point de fermeture | fermetures plus près du donneur, propre → échangé |
  |---|---|---|---|
  | Run A 15k (encodeur gelé) | **+16,7 mm [+5,0 ; +31,0]** | **+81,6 mm [+32,8 ; +122,3]** | **35 % → 81 %** [68 ; 94] |
  | 36k@36k (encodeur entraîné) | −1,7 mm [−6,1 ; +7,2] | +2,3 mm [−27,5 ; +12,2] | 64 % → 70 % |

  - **Run A se sert des images pour décider où aller** : avec les images d'une autre
    disposition, 26 fermetures sur 32 vont vers la saisie de cette autre disposition.
  - **36k@36k ignore les images** : les échanger ne change rien.
  - Réserve : l'image échangée montre aussi le bras dans une autre pose que l'état ; le
    glissement des fermetures vers la saisie du donneur est, lui, propre à la disposition.
- **Lot B, un épisode par disposition** (`PREPLACE=1`, graines 1001-1400, cible
  `PIECES[graine % 4]`, 0 à 3 autres pièces posées dans leur bac, jamais la cible). Graine 1001
  enregistrée de bout en bout, 0 problème, image vérifiée. Lot 1002-1050 lancé à 23:31.
- Estimation T4, couches de langage gelées (vision + connecteur + expert entraînés) : voir
  le message du 19/10 ; à confirmer par une courte mesure sur Kaggle, sur accord.

### Prochaines actions
1. [ROUGE] Fin du lot 1002-1050, conversion, `verify_preplaced_batch.py` avec `--dataset`.
2. [JAUNE] Puis le reste, 1051-1400, sur accord après vérification.
3. [JAUNE] Run C : taille de lot mesurée avant d'écrire l'accumulation de gradient.

### Commande rapide de reprise
```bash
docker exec gazebo_to_lerobot bash -c 'tail -3 /workspace/tri_sort_B/batch.log; python3 /workspace/src/scripts/verify_preplaced_batch.py /workspace/tri_sort_B 1001 1050'
```

## État actuel (18 octobre 2026 — soir, Gazebo graine 11 et test de recadrage)

### Ce qui a été accompli
- **Gazebo, Run A 15k, graine nouvelle 11**, départ en pose d'observation (17:50-18:35,
  `/workspace/eval/gate/runA_015000_s011_obs_c1`) : **0/4 trié**. `failure_modes.py` :
  - cube rouge, pavé jaune, cylindre vert : **emplacement mémorisé** (fermeture à 163, 185 et
    89 mm de la pièce, à 18, 7 et 7 mm d'un point de saisie d'une graine d'entraînement) ;
  - **cube bleu : saisi, non déposé**. Première fermeture à 10,6 mm de la pièce, à hauteur de
    saisie ; soulevé à ~115 mm trois fois puis reposé à 2-5 cm près, fin à 42 mm du départ ;
    jamais transporté vers son bac (à ~17 cm). Première saisie sur une graine nouvelle.
  - Pour mémoire, 13/10 sur la même graine : 0/4, rien saisi.
- **Test de recadrage** (option 1, critère figé dans 67a3d4ac), smolvla_base, mêmes 799
  dispositions, linéaire, médiane / p90 en mm :

  | | dessus | gauche | droite |
  |---|---|---|---|
  | image entière, connecteur | 32,0 / 79 | 38,8 / 86 | 38,6 / 83 |
  | **recadrée, connecteur** | **28,5 / 72** | **30,5 / 74** | **30,0 / 72** |
  | recadrée, couche vision | 27,1 / 69 | 29,7 / 73 | 29,5 / 69 |
  | plancher pixels recadré | 46,2 / 118 | 39,9 / 103 | 39,7 / 104 |

  - **Échec** : dessus 28,5 mm > 20 mm, bien qu'il batte le plancher recadré de 38 %.
  - Gain modeste : −11 % au-dessus (grossissement 2,35), −21 % sur les côtés (1,76).
    Les pièces passent de ~1-2 à ~2-4 patchs, la localisation reste à ~30 mm.
  - Recadrée, la base bat les pixels de ≥20 % sur les trois caméras (38 / 23 / 25 %).
    Le critère de validité de la sonde serait donc rempli sur les recadrages, mais les
    encodeurs 36k n'y ont pas été passés.

### Décisions prises
- Pas de course Kaggle préparée. L'option 2 (positions YOLO dans l'état) sera décidée à la
  réunion du 19/10.

### Prochaines actions
1. [ROUGE] Réunion du 19/10 : choix parmi les options de perception (positions YOLO dans
   l'état, caméra au poignet).
2. [JAUNE] Ne pas construire le lot de 80 épisodes.

### Commande rapide de reprise
```bash
docker exec gazebo_to_lerobot bash -c 'tail -25 /workspace/probe/fit_crop.log; cat /workspace/eval/gate/runA_015000_s011_obs_c1/failure_modes.json | head -40'
```

## État actuel (18 octobre 2026 — après-midi, Run A terminé, courbe 5k-20k)

### Ce qui a été accompli
- **Run A terminé** (code du 13/10, 160 épisodes, encodeur gelé, 20 000 pas) : session 1
  jusqu'au pas 13 000 (17/10 17:56), session 2 reprise au pas 13 000, fin le 18/10 à 10:15
  (perte finale 0,034, rc 0, 12,5 Go GPU). Session 2 à 3,34 s/pas contre 2,88. Les
  « Traceback » du journal Kaggle sont TorchCodec qui ne se charge pas (`libnppicc.so.13`) ;
  LeRobot retombe sur pyav, déjà configuré : sans effet.
- Sorties copiées et vérifiées (CRC du zip, sha256 identiques dans le conteneur,
  `/workspace/checkpoints/run_A_frozen_20k/{005000,010000,015000,020000}`) ; l'encodeur
  vision + connecteur de Run A est identique à smolvla_base (198 tenseurs, écart 0).
- **Boucle ouverte sur les graines réservées 91-100** (120 tronçons, 40 épisodes), comparaison
  appariée par `scripts/open_loop_compare.py`, IC 95 % par bootstrap sur les épisodes :

  | Point | pointe | articulations | pince | point de fermeture |
  |---|---|---|---|---|
  | 13/10 | 100,2 mm | 17,06° | 0,071 | 90,8 mm |
  | 36k@36k | 65,0 mm | 10,13° | 0,018 | 108,2 mm |
  | Run A 5k | 64,8 mm | 10,06° | 0,022 | 85,1 mm |
  | Run A 10k | 56,0 mm | 9,32° | 0,018 | 61,6 mm |
  | Run A 15k | 50,2 mm | 8,03° | 0,016 | 66,5 mm |
  | Run A 20k | 53,4 mm | 8,75° | 0,013 | 66,6 mm |

  - Run A 20k − 36k@36k : pointe −11,6 mm [−24,3 ; +3,1], articulations −1,39° [−3,39 ; +0,89],
    pince −0,005 [−0,008 ; −0,001]. Seule la pince est significative.
  - 5k → 15k : pointe −14,5 mm [−23,1 ; −1,3], articulations −2,04° [−3,90 ; −0,07] : progrès réel.
  - 10k → 20k : pointe −2,6 mm [−10,7 ; +7,1] ; 15k → 20k : +3,2 mm [−4,9 ; +7,5]. La position
    est **plate à partir de 10-15k** ; seule la pince progresse encore (10k → 20k −0,005
    [−0,008 ; −0,002]).
  - Fermeture à moins de 20 mm : 1 à 2 sur 22-24 à tous les points ; les pièces font 25-30 mm.
- Gazebo 36k@36k, graine d'entraînement 21 : 0/4, fermetures à 5-26 cm des pièces, sur des
  emplacements d'autres graines d'entraînement (sous-entraînement).
- Sonde : rendu de 799 dispositions (graine 5515 impossible à échantillonner), après deux
  corrections (images en retard d'une disposition ; bacs statiques absents de
  `dynamic_pose/info`). Caractéristiques smolvla_base faites, 36k en cours.

- **Sonde de l'encodeur** (799 dispositions, protocole figé `probe_protocol.yaml`) : erreur de
  localisation par pièce, linéaire sur le connecteur, médiane / p90 en mm :

  | | dessus | gauche | droite |
  |---|---|---|---|
  | plancher moyenne | 106 / 189 | 106 / 189 | 106 / 189 |
  | plancher pixels 32×24 | 48 / 120 | 43 / 112 | 44 / 120 |
  | **smolvla_base (= 13/10 = Run A)** | **32 / 79** | **39 / 86** | **39 / 83** |
  | 36k@8k | 71 / 160 | 81 / 173 | 81 / 168 |
  | 36k@36k | 80 / 179 | 80 / 177 | 74 / 174 |
  | plafond (position image vraie, MLP) | 1,4 / 3,4 | 1,6 / 4,1 | 1,6 / 4,2 |

  - **Sonde invalide selon sa propre règle** : smolvla_base ne bat les pixels bruts de 20 %
    que sur la caméra du dessus (34 %), pas à gauche (9 %) ni à droite (12 %). Donc aucun
    verdict « endommagé » n'est prononcé, conformément au protocole.
  - À titre descriptif seulement : les encodeurs 36k sont environ deux fois moins bons que
    la base sur les trois caméras, IC du bootstrap apparié loin de 0 (+33 à +55 mm) ; pas
    d'artefact de valeurs aberrantes (aucune valeur non finie, variance non concentrée).
  - La sonde MLP fait moins bien que la linéaire partout (51-58 mm pour la base) : recette
    MLP faible à 640 exemples, pas une preuve d'absence d'information non linéaire.
  - Les caractéristiques gelées ne localisent **pas** sous 25 mm (32-39 mm médian, p90
    79-86 mm), avec 640 dispositions d'apprentissage ; la politique n'en a vu que 40.

### Décisions prises
- Pas de course à ~320 épisodes : la règle fixée le 18/10 la réservait au cas où les
  caractéristiques gelées localisent nettement sous 25 mm. Place aux options de perception.
- Plus de pas ne servira pas la position : la courbe est plate après 10-15k.
- Proposé (en attente d'accord) : vérification 80 contre 160 épisodes avant de choisir entre
  « plus de données » et « perception ».

### Prochaines actions
1. [ROUGE] Fin des caractéristiques 36k@8k et 36k@36k, puis `probe_fit.py` et verdict.
2. [ROUGE] Gazebo, Run A 20k sur les graines nouvelles 11-20.
3. [JAUNE] Si accord : vérification 80 contre 160 épisodes sur Kaggle.

### Commande rapide de reprise
```bash
docker exec gazebo_to_lerobot bash -c 'cat /workspace/probe/features.log; cd /workspace/eval/open_loop_heldout && python3 /workspace/src/scripts/open_loop_compare.py run_1415_unfrozen_36k_036000.json run_A_frozen_20k_020000.json'
```

## État actuel (17 octobre 2026 — midi, lot 52-100 terminé, Run A en cours)

### Ce qui a été accompli aujourd'hui
- **Lot graines 52-100 terminé** (départs aléatoires), du 16/10 19:48 au
  17/10 12:32 (Paris) : **196/196 épisodes réussis, tous au premier essai**,
  196 tirages de départ tous atteints du premier coup, **0,0 mm** de
  déplacement des pièces pendant la mise en pose. 19-23 min par graine
  (légère dérive vers la fin), 91 Go de bags. Avec les graines 1-10 et 51 :
  240 épisodes, écart médian au centre du bac 7,1 mm (max 21,5 mm),
  156-215 trames par épisode.
- **Run A lancé sur Kaggle** (par l'utilisateur) à ~07:24 (Paris), GPU T4 x2.
  Contrôles : 155 tenseurs entraînables, `epch` 0,06 au pas 50 (= 28 359
  trames), lr conforme à la montée, `grdn` fini dès le pas 100, 2,88 s/pas
  comme le 13/10. Arrêt de la session 1 attendu vers 17:55 (Paris), ~pas 13 000.
- Deuxième cycle graine 1 avec le 13/10 lancé à 12:44 (Paris).

- **Graine 1 (2e cycle, 13/10) : 4/4** ; **graine 11 (13/10) : 0/4**, pièces
  intactes, fermetures à 11-40 cm de la pièce et près de positions
  d'entraînement (graine 2) : le 0/40 d'avant la perte est reproduit, la
  nouvelle évaluation est validée.
- **Boucle ouverte, 160 épisodes** (graines 1, 24, 37, 50) : le 36k progresse
  de 8k à 36k (bout de pince 106 → 44 mm) mais manque la saisie de ~5 cm
  sur ses propres graines d'entraînement : preuve de sous-entraînement.
  ⚠ Les graines 24/37/50 sont d'entraînement pour le 36k et nouvelles pour
  le 13/10 : les deux colonnes ne sont pas comparables.

### Décisions prises
- **Graines 91-100 réservées en permanence** (jamais entraînées) : contrôle
  en boucle ouverte du 13/10, du 36k@36k puis de Run A sur ces graines, à la
  place de la plupart des essais Gazebo. Gazebo : seul 36k@36k sur la
  graine 21, avec grasp_spots.

### Prochaines actions
1. [ROUGE] Session 2 de Run A après l'arrêt de la session 1 (sortie de la
   session 1 en entrée, `resuming from step ~13000`, lr ≈ 3e-05).
2. [JAUNE] Étape 4 : comparaison des checkpoints 8k-36k (boucle ouverte, puis
   Gazebo graines 11-15 + 3 et 21). Étape 5 : sonde de l'encodeur.
3. [VERT] Exclure `seed_051.test1_robot_links_in_displacement` de tout jeu.

## État actuel (16 octobre 2026 — soir, reconstruction après la perte de la machine)

### Ce qui a été accompli aujourd'hui
- **Machine reconstruite** après la perte de l'Ubuntu WSL (~15/10). Perdus : 7
  commits SmolVLA jamais poussés (pilote Kaggle, évaluation Gazebo, départs
  aléatoires, outils de trace), les enregistrements des graines 21-50.
  Retrouvés : l'archive des graines 1-10 sur D: (20 Go, copiée et vérifiée
  octet par octet sur le disque Linux), les deux entraînements Kaggle (13/10
  gelé 20k ; 14-15/10 dégelé 36k, checkpoints 8k-36k), leurs notebooks, le jeu
  de 160 épisodes (zip sha256 `0738a842…5c65`).
- **Données vérifiées** : graines 1-10 reconverties = 40 épisodes / 7 049 trames,
  200 statistiques de normalisation identiques au checkpoint 13/10 ; jeu de 160
  épisodes = 28 359 trames, statistiques identiques au checkpoint 36k.
- **Image Docker** : extras SmolVLA figés aux versions d'entraînement Kaggle
  (71aa026a).
- **Notebooks Kaggle** versionnés tels quels (27185865) ; **Run A** préparé
  (17c6ce51) : code du 13/10, 160 épisodes, 20k pas, batch 32, encodeur gelé,
  `SAVE_FREQ` 500, `KEEP_EVERY` 5000, arrêt à 10,5 h ; reprise testée sur CPU
  (deux défauts corrigés).
- **Évaluation réécrite** et validée : contrôle en boucle ouverte du 13/10,
  fermeture de la pince à 0,7-9,8 mm du point enregistré (6270970c) ; Gazebo
  graine 1, **4/4** (117ed0a1).
- **Départs aléatoires** recalibrés sur les 120 poses des graines 21-50
  (9ad81083, be38c15e) ; test graine 51 : 4/4, aucune pièce déplacée.
- **Lot graines 52-100 lancé** à 19:48 (Paris), départs aléatoires.

### Décisions prises
- Run A = seul changement par rapport au 13/10 : les données (plus réglages de
  sauvegarde/arrêt). Lancé par l'utilisateur sur Kaggle, samedi ~08:00 Paris
  (quota remis à zéro samedi 04:00 Paris), en deux sessions.
- Le résultat 36k n'est pas une preuve d'encodeur dégradé tant que la sonde ne
  le montre pas : il était sous-entraîné (144k échantillons).
- Graines d'évaluation fixées : 11-20 (criblage 11-15), réserve 101-120 ; jamais
  enregistrées pour l'entraînement.
- Échantillonneur des graines 51-100 ≠ celui des 21-50 (perdu) : un peu plus
  étroit aux extrêmes, un peu moins de départs bas (`RUNNING.md`).
- Pousser `feature/sort-episodes` après chaque contrôle réussi et en fin de
  journée.

### Prochaines actions
1. [ROUGE] Samedi : Run A session 1 (~08:00 Paris), puis session 2 le soir
   (liste de contrôle donnée le 16/10).
2. [ROUGE] Fin du lot 52-100 (~samedi 13:00 Paris) : vérifier les verdicts,
   les déplacements de pièces et les poses de départ.
3. [JAUNE] Deuxième cycle graine 1 (13/10) ; comparaison des checkpoints 36k
   (8k-36k) sur graines 11-15 + 3 et 21, boucle ouverte et points de saisie sur
   le jeu de 160 épisodes.
4. [VERT] Sonde de l'encodeur (protocole complet : 500-1 000 dispositions,
   plancher/plafond, par caméra, seuil fixé d'avance).

### Commande rapide de reprise
```bash
docker start gazebo_to_lerobot rlds_builder     # Docker Desktop doit tourner
docker exec gazebo_to_lerobot tail -f /workspace/tri_sort/batch.log
docker exec gazebo_to_lerobot /workspace/venv_lerobot/bin/python /workspace/src/scripts/summarise_eval.py /workspace/eval
```

## État actuel (14 octobre 2026 — soir, DREAM sur le banc réel)

### Ce qui a été accompli aujourd'hui

- **DREAM réel** : `vgg_tri_reel_ft_e10` passe de 18,7 px à **1,69 px** sur le
  test réel. Pendant un tri : arducam ~2 px, bras immobile comme en mouvement.
- **Dashboard de tri avec DREAM** (étape 9 du protocole réel) : tableau par
  saisie, courbes, trajectoire de la pince en direct sur les deux caméras, CSV.
- **Extrinsèque calculée par DREAM, sans marqueur** : tri **4/4** avec elle sur
  les deux caméras (`lancer_tri_extrinseque_dream.py`).
- Tout est écrit dans `docs/PROTOCOLE_REEL.md` (+ docx local, non poussé).

### Décisions prises

- La colonne « DREAM ↔ codeurs » est en **3D** ; YOLO ↔ codeurs reste en XY.
- Les vues DREAM hors du domaine J5 (45-93°, pose d'observation) sont écartées
  des courbes et de la saisie, mais gardées dans les CSV.
- `pick_dashboard.py` et `pick_fsm.py` ne sont pas modifiés : tout passe par les lanceurs.

### Prochaines actions

1. [ROUGE] Intégrer la branche distante (10 commits d'avance, conflit probable
   sur `docs/PROTOCOLE_YOLO_GAZEBO.md`) avant tout push.
2. [JAUNE] Réestimation continue de l'extrinsèque DREAM pendant le tri, puis
   test avec une caméra légèrement déplacée.
3. [JAUNE] PnP commun aux deux caméras (la SVPRO fixe le Z que l'arducam voit mal).
4. [VERT] Garder les bacs à moins de ~400 mm de la base (445-477 mm = largage à côté).

### Commande rapide de reprise

```bash
MYCOBOT_PI=10.10.0.223 /usr/bin/python3 scripts/lancer_tri_extrinseque_dream.py --dream
# avec les ArUco : scripts/lancer_pick_dashboard_final.py --svpro-dream --dream
```

## État actuel (10 octobre 2026 — soir, lot de 40 épisodes et documentation)

### Ce qui a été accompli aujourd'hui
1. Lot des graines 1 à 10 d'Osama : 39/40 au premier essai ; seul échec
   graine 10, cube bleu (poussé hors de portée par les prises précédentes).
2. Jeux LeRobot (39 épisodes, 6 874 images) et RLDS (39 épisodes,
   6 881 pas), chacun rechargé par son lecteur officiel.
3. Rejeux LeRobot et RLDS dans Gazebo : cube rouge dans son bac (+7/+1,
   +7/0 mm). Vidéos faites par l'utilisateur.
4. Documentation : rapport EN/FR §28–41, spécification annexe D, RUNNING.md.

### Décisions prises
- Positions par vérité terrain (option B) ; 3 caméras top/right/left,
  640×480, 10 Hz, QoS reliable ; action = commande des contrôleurs.

### Prochaines actions
1. [FAIT] Graine 10 relancée : 4/4, lot 40/40, jeux de 40 épisodes (10 par instruction).
2. [JAUNE] Choisir la vue unique d'OpenVLA ; enregistrer le jeu RLDS dans la configuration OXE.
3. [VERT] Signaler à Osama l'échec de `tests/test_gt_isolation.py` sur `tri_dream_dashboard.py`.
4. [FAIT] Reproduction depuis un clone (`docker/setup_workspace.sh`, `run_container.sh`), testée depuis zéro ; PR #17 intégrée ; PR ouverte.

### Commande rapide de reprise
```bash
sudo sh -c 'nohup dockerd > /tmp/dockerd.log 2>&1 &'; sleep 5; docker start gazebo_to_lerobot rlds_builder
docker exec gazebo_to_lerobot python3 /workspace/src/scripts/summarise_tri_batch.py
```

---

## État actuel (10 octobre 2026 — matin, premier épisode enregistré)

### Ce qui a été accompli aujourd'hui
1. Choix des 3 caméras : `top` + `right` + `left` (poses réelles, deux cycles
   d'images, taille des objets sur 40 prises).
2. Contrat `mycobot_tri_sort.yaml` validé par rosetta ; 10 Hz conservé.
3. Pilote d'enregistrement + script par graine ; épisode cube rouge graine 1
   complet après passage des images en `reliable`.

### Décisions prises
- 3 vues, 640×480 natif, 10 Hz (réglage d'Osama inchangé).
- Un épisode = une prise-dépôt, du « ▶ » au verdict.

### Mise à jour (10 octobre 2026 — fin de matinée, étape 3 terminée)
- Action = commande des contrôleurs (relais `commanded_action_relay.py`) :
  précède l'état d'une image.
- Chaîne complète prouvée sur un épisode : bag → LeRobot (`rosetta_port`,
  rechargé par `LeRobotDataset`, 172 images) et bag → RLDS (rechargé par
  `tfds`, 173 pas).

### Prochaines actions
1. [ROUGE] Lot de 40 épisodes (graines 1-10), puis conversion des deux formats.
2. [JAUNE] Enregistrer le jeu RLDS dans la configuration OXE d'OpenVLA.
3. [VERT] Aligner LeRobot et RLDS sur le même nombre d'images (172 vs 173).

### Commande rapide de reprise
```bash
docker exec gazebo_to_lerobot bash -c 'TRI_HOME=/workspace/tri_sort_test /workspace/src/scripts/record_tri_seed.sh 1 cube_rouge'
```

---

## État actuel (9 octobre 2026 — après-midi, tri 4/4 sous Docker)

### Ce qui a été accompli aujourd'hui
1. Branche `feature/sort-episodes` : fusion d'`upstream/main` (ABMI-software,
   scène `tri_yolo` d'Osama) dans la branche du fork `citdemond`.
2. Paquets `mycobot_gateway` / `mycobot_description` du conteneur remplacés
   par la version fusionnée (sauvegarde :
   `Gazebo_to_LeRobot_Pipeline/backup_mycobot_pkgs_2026-10-09.tar.gz`) ;
   `update_rate: 100`, `sorting_table.sdf`, `policy_runner_node.py` remis ;
   `scripts/diff_ik.py` et `training/dream/mycobot_fk.py` ajoutés à côté.
3. `pose_source:=ground_truth` ajouté à `sim_sorting_grasp` ; graine 1 : 4/4.

### Décisions prises
- Positions par vérité terrain Gazebo (option B), pas YOLO : même scène, même
  pince physique, mêmes gestes qu'Osama.

### Prochaines actions
1. [ROUGE] Réduire les 4 caméras à 1-2 enregistrées : facteur temps réel ~0,04-0,1.
2. [JAUNE] Brancher l'enregistreur rosetta sur le tri (4 sous-épisodes + 1 épisode complet par graine).
3. [VERT] Vérifier qu'un épisode HTGSPP (ex. 16) passe toujours avec les paquets fusionnés.

### Commande rapide de reprise
```bash
docker exec -it gazebo_to_lerobot /workspace/src/scripts/run_sort_gui.sh 1
```

---

## État actuel (14 octobre 2026 — soir, DREAM sur le banc réel)

### Ce qui a été accompli aujourd'hui

- **DREAM réel** : `vgg_tri_reel_ft_e10` passe de 18,7 px à **1,69 px** sur le
  test réel. Pendant un tri : arducam ~2 px, bras immobile comme en mouvement.
- **Dashboard de tri avec DREAM** (étape 9 du protocole réel) : tableau par
  saisie, courbes, trajectoire de la pince en direct sur les deux caméras, CSV.
- **Extrinsèque calculée par DREAM, sans marqueur** : tri **4/4** avec elle sur
  les deux caméras (`lancer_tri_extrinseque_dream.py`).
- Tout est écrit dans `docs/PROTOCOLE_REEL.md` (+ docx local, non poussé).

### Décisions prises

- La colonne « DREAM ↔ codeurs » est en **3D** ; YOLO ↔ codeurs reste en XY.
- Les vues DREAM hors du domaine J5 (45-93°, pose d'observation) sont écartées
  des courbes et de la saisie, mais gardées dans les CSV.
- `pick_dashboard.py` et `pick_fsm.py` ne sont pas modifiés : tout passe par les lanceurs.

### Prochaines actions

1. [ROUGE] Intégrer la branche distante (10 commits d'avance, conflit probable
   sur `docs/PROTOCOLE_YOLO_GAZEBO.md`) avant tout push.
2. [JAUNE] Réestimation continue de l'extrinsèque DREAM pendant le tri, puis
   test avec une caméra légèrement déplacée.
3. [JAUNE] PnP commun aux deux caméras (la SVPRO fixe le Z que l'arducam voit mal).
4. [VERT] Garder les bacs à moins de ~400 mm de la base (445-477 mm = largage à côté).

### Commande rapide de reprise

```bash
MYCOBOT_PI=10.10.0.223 /usr/bin/python3 scripts/lancer_tri_extrinseque_dream.py --dream
# avec les ArUco : scripts/lancer_pick_dashboard_final.py --svpro-dream --dream
```

## État actuel (7 octobre 2026 — après-midi, étape 10 validée en simulation)

### Ce qui a été accompli aujourd'hui

1. **Non-régression de la pince avec `vgg_tri_mix_ft_e10`** : mêmes 14 poses que le 05/10, graine 1,
   4 caméras. Sans → avec pince : détection 98,7 → **99,2 %**, médiane 3,0 → **3,0 px**, aberrant
   0,0 → 0,5 %. Le 05/10 avec v4_mix : 65,2 → 49,5 %, 3,8 → 11,2 px. Caméra du dessus : 100 %.
2. **Étape 10 validée en simulation**, avec quatre réserves : rotation de T_DREAM 5,3° au p90 sur la
   caméra droite, J6 non observable, une vue seule ambiguë, aucun test réel hors échantillon.
   Tableau du verdict : `docs/PROTOCOLE_YOLO_GAZEBO.md` § « Verdict de l'étape 10 ».
3. **Charge du PC mesurée par composant** (épinglé 16-19, DREAM à 1 Hz) : Gazebo 1,2 cœur
   (+0,4 avec la fenêtre), DREAM 0,12 cœur par instance, YOLO 0,23 cœur et +7 °C ; tout ensemble
   2,5 cœurs et 82 °C. Sans `taskset` : 98 °C en 2 s, sur un cœur P.
   `docs/DONNEES_ET_CONSOMMATION.md` (poussé) et sa version Word (locale).

4. **Bouton « Randomiser »** (étape 2) : `tri_scene_randomizer` + `tri_scene_panel`. Les 8 positions
   sont à 0,03-0,05 mm du tirage, et le tri après tirage fait 4/4 au premier essai.
5. **Le −0,5 px de yolo26 expliqué** : troncature `int()` des coins dans `yolo26_service.py`.
   Corrigé en simulation seulement (`yolo_exact_boxes:=1`) : erreur 3D médiane 1,4-2,1 →
   0,13-0,57 mm. Le banc réel n'est pas modifié.
6. **Étape 11, détections manquées** : table 10,8 %, soulevée 70,4 %, fond de bac 90,7 %. La
   caméra du dessus rate 100 % des pièces au fond d'un bac : yolo26 n'en a probablement jamais vu.

### Décisions prises

- Résultats des balayages : `results/yolo_gazebo/2026-10-07_pince_tri_mix_ft_e10_*`.
- Coins YOLO exacts en simulation seulement ; le réel reste calé sur les coins tronqués.
  L'appliquer au réel serait une décision séparée, avec une nouvelle mesure au banc.

### Prochaines actions

1. [ROUGE] Test réel indépendant de `vgg_tri_mix_ft_e10` : nouvelle capture sur le robot, avec
   vérité terrain contrôlée.
2. [JAUNE] Mettre la branche locale à jour avec GitHub (204 commits de retard) ; abandonner les
   deux commits locaux du `.md`, déjà poussés sous d'autres identifiants.
3. [VERT] Un keypoint en aval de J6 (pince ou bride) pour rendre J6 observable.

### Commande rapide de reprise

```bash
taskset -c 16-19 ros2 launch mycobot_gateway tri_yolo.launch.py seed:=1 piece_reach:=0.28 \
    dream:=true dream_rate:=1.0 dream_model:=vgg_tri_mix_ft_e10 dashboard:=true
```

## État actuel (7 octobre 2026 — matin, DREAM fine-tuné validé dans le tri en simulation)

### Ce qui a été accompli (06/10 soir → 07/10)

Les 4 points restants sur `vgg_tri_mix_ft_e10`, en simulation :

1. **DREAM ↔ YOLO par saisie** : le dashboard l'écrit maintenant dans
   `dream_vs_yolo.csv`. Mesuré sur 40 saisies : médiane **8,2 mm**, p90
   12,5 mm, max 19,7 mm. Le 05/10, avec l'ancien modèle : 10-315 mm.
   Codeurs ↔ YOLO : 2,2 mm.
2. **10 graines** : tri **40/40**, aucun arrêt thermique, Tmax 89 °C.
   T_DREAM : front 8,3 mm / 1,8°, right 12,9 mm / 2,6°. Keypoints
   99,4 / 100 %, à 2,8 / 3,1 px.
3. **Test réel hors échantillon** : impossible avec les données existantes.
   Contrôle par md5 :
   - `real_3cam_val` partage les sessions de capture de l'entraînement ;
   - `session6` a une vérité terrain cassée ;
   - `real_3cam_gripper` n'a pas de keypoints.
4. **Observabilité** (206 images, 2 vues) : J1-J5 entre 0,4 et 1,8° médian.
   **J6 n'est pas observable** avec 7 keypoints : 91°, même en FK exacte.
   Avec une vue seule, le calcul tombe sur une autre solution qui se
   reprojette aussi bien, même en FK exacte.

Détail : `docs/PROTOCOLE_YOLO_GAZEBO.md`, § « Campagne 10 graines avec
`vgg_tri_mix_ft_e10` » et suivants.

### Décisions prises

- Analyses CPU longues : 4 cœurs E au plus. Sur 10 cœurs, le processeur
  est monté à 90 °C (garde déclenchée).
- `real_3cam_val` n'est plus présenté comme un test réel indépendant.

### Prochaines actions

1. [ROUGE] Valider ou refuser l'étape 10 avec `vgg_tri_mix_ft_e10`, à
   partir des chiffres de la campagne.
2. [JAUNE] Pour un test réel indépendant : une nouvelle capture sur le
   robot, avec vérité terrain contrôlée.
3. [JAUNE] Pour J6 : un keypoint en aval de J6 (bride ou pince) dans le
   schéma DREAM.
4. [VERT] PR #18 → `main` (tri Gazebo graine 1 et `pytest` sur la branche
   fusionnée).

### Commande rapide de reprise

```bash
ros2 launch mycobot_gateway tri_yolo.launch.py seed:=1 piece_reach:=0.28 dream:=true \
    dashboard:=true dream_cameras:=front,right dream_model:=vgg_tri_mix_ft_e10 \
    log_dir:=results/yolo_gazebo/<nouveau_dossier>
```


## État actuel (6 octobre 2026 — après-midi, fine-tuning DREAM sur la scène de tri)

### Ce qui a été accompli (05/10 → 06/10)

**Tri YOLO** : campagne de 10 graines **40/40**, journal CSV par run
(`log_dir:=`). Étapes 8, 9 et la campagne validées le 05/10.

**DREAM en parallèle du tri (étape 10)** : DREAM s'effondre dans la scène de
tri (65 % détectés sans pince, 49,5 % avec, contre 99,2 % dans le monde du
50K). L'écart DREAM ↔ YOLO atteint 10-315 mm, à cause de T_DREAM (rotation
27-32°, profondeur 29-43 mm). Dashboard DREAM ↔ YOLO avec la fenêtre Gazebo
intégrée, et trajectoires colorées dans Gazebo.

**Fine-tuning** : 13 280 rendus de la scène de tri avec pince (collecteur
`synthetic_data_collector_tri`). Entraînement `vgg_tri_mix_ft_e10` lancé le
06/10 sur 104 160 images : meilleure perte de validation 0,000349 à
l'époque 8.

**Température** : les pics à 90-100 °C venaient d'un seul cœur P au turbo
(CPU 14-15, capteur Core 28). Entraînement déplacé à chaud sur les cœurs E
16-27 : 74 °C, aucune pause, vitesse inchangée. Voir
`docs/DONNEES_ET_CONSOMMATION.md`.

### Décisions prises

- Entraînements sur les cœurs E seulement (`taskset -c 16-27`).
- Graines 2001-2003 réservées au test, jamais en entraînement.
- La perte de validation sert seulement à choisir l'époque : le mélange
  contient des doublons (réel ×5, tri ×2) des deux côtés du découpage.

### Prochaines actions

1. [ROUGE] Évaluer `vgg_tri_mix_ft_e10` contre v4_mix : `synth_tri_test_ndds`,
   `real_3cam_val_ndds`, 50K ; puis un tri graine 7 avec front+right.
2. [JAUNE] PR #18 → `main` : conflits résolus et CI verte le 06/10 ; reste le tri
   Gazebo graine 1 et `pytest` sur la branche fusionnée avant de fusionner.
3. [VERT] Mesurer Gazebo, DREAM et YOLO chacun seul (protocole § 3.2 de
   `DONNEES_ET_CONSOMMATION.md`).

### Commande rapide de reprise

```bash
cd ~/Osama_ws/src/mycobot_R6A/training/dream && source ~/ros_jazzy/venv_dream/bin/activate
taskset -c 16-27 python evaluate_dream.py -s all  # sur checkpoints_dream/vgg_tri_mix_ft_e10/best_network.pth
```


## État actuel (2 octobre 2026 — tri des 4 pièces dans Gazebo, piloté par yolo26)

### Ce qui a été accompli (29/09 → 02/10)

**Le bras simulé trie les 4 pièces à partir de la perception seule** : yolo26
(v6c) sur les 4 caméras DREAM 50K, boîte 3D recalée, fusion par la médiane
(0,65 mm médian, 2,07 mm au pire), objet ↔ bac par la classe. Graine 1 :
**4/4 triés**, chaque objet au fond de son bac. Vidéo 4 vues :
`~/Downloads/tri_simulation/tri_4_objets_4vues_graine1_lacher.mp4`.

**Lâcher corrigé** (vu sur la vidéo) : l'objet glissait entre les
doigts à la remontée ; il est maintenant lâché 5 mm au-dessus du rebord, doigts
écartés, avant de remonter.

**yolo26 v6c adopté** (réel ×10 + 1 036 images Gazebo) : 283/283 pièces sur
les 4 caméras, mAP50 réel 0,990.

### Décisions prises

- Fusion des 4 caméras par la médiane, plutôt que sélection d'une caméra.
- Objets placés à portée de saisie (`piece_reach:=0.28`), bacs libres ;
  largage incliné jusqu'à 45°.
- Campagnes Gazebo sans fenêtre, `taskset -c 16-23`, arrêt à 88 °C tenu
  10 s : la fenêtre Gazebo a atteint 91 °C.

### Prochaines actions

1. [ROUGE] Campagne de 10 graines avec le nouveau lâcher (arrêtée 2 fois sur
   la température), puis taux et causes dans le protocole et le Word.
2. [JAUNE] Validation des étapes 8 et 9.
3. [VERT] Saisie inclinée, pour des objets au-delà de 0,28 m.

### Commande rapide de reprise

```bash
conda deactivate; source /opt/ros/jazzy/setup.bash; source ~/Osama_ws/install/setup.bash
ros2 launch mycobot_gateway tri_yolo.launch.py seed:=1 headless:=true panel:=false piece_reach:=0.28
ros2 run mycobot_gateway sim_sorting_grasp --ros-args -p use_sim_time:=true \
  -p pose_source:=perception -p world_name:=tri_yolo -p max_attempts:=2
```

## État actuel (30 septembre 2026 — après-midi, pince sur support dans l'axe de J6)

### Ce qui a été accompli aujourd'hui

**La pince est remontée comme le prévoit le constructeur**, sur un support,
dans l'axe de J6. `tool_offset.json` (pince sur le côté, 93 mm) et
l'orientation imposée de `pick_fsm.py` ne valent plus.

**Les quatre pièces sont triées** en boucle ouverte, sans la FSM
(`scripts/cycle_pince_axe_j6.py`) : cube rouge, pavé jaune, cylindre vert,
cube bleu (2e essai). Prise à J5 ≈ 90°, pince verticale ; largage incliné
de 15 à 30°, les bacs étant à 383-433 mm d'allonge.

**Arducam recalibrée** : déplacée de 69,5 mm, contrôle 0,12 mm après écriture.

### Décisions prises

- Mouvements **continus** : descente, fermeture, remontée et trajet vers le
  bac enchaînés sans arrêt.
- Pas de planificateur de trajet (Dijkstra, RRT) : l'espace est dégagé.

### Prochaines actions

1. [ROUGE] Mesurer au réglet le bout des doigts fermés → `tool_offset.json`.
2. [ROUGE] Reprendre `pick_fsm.py` selon le plan de `docs/PINCE_SUPPORT_AXE_J6.md` § 6.
3. [JAUNE] Réorienter la SVPRO (elle ne voit plus que 19 et 25), la recalibrer.
4. [VERT] Aligner l'URDF Gazebo sur le nouveau montage.

### Commande rapide de reprise

```bash
cd ~/Osama_ws/src/mycobot_R6A
.venv/bin/python scripts/cycle_pince_axe_j6.py <x> <y> <hauteur> <bac_x> <bac_y> --essai
```


## État actuel (23 septembre 2026 — le banc réel répliqué sous Gazebo, vu par yolo26)

### Ce qui a été accompli aujourd'hui

**Le banc est répliqué en simulation et yolo26 le lit.** Les 4 pièces peintes et
leurs 4 bacs sont des modèles Gazebo **générés depuis `tri_couleur.py`** — les
cotes ne sont pas recopiées, elles sont lues dans le dossier de fabrication. Les
marqueurs sont remis aux positions relevées **au robot**
(`planche_actuelle.yaml`) : le monde portait encore la forme au ruban, fausse de
10 à 16 mm.

**Les deux caméras sont à leur pose extrinsèque calibrée, avec leurs
intrinsèques.** C'est tout l'intérêt : le même fichier de calibration vaut des
deux côtés, donc `Vision.vers_base`, le modèle yolo26 et `pick_fsm` tournent sans
qu'une ligne change. La simulation n'est pas une maquette de la chaîne, c'est la
chaîne avec d'autres images en entrée.

**Mesure — la hiérarchie du banc se reproduit d'elle-même.** Objets posés à des
millimètres connus, détection comparée à la vérité : arducam **3,5 mm** d'écart
médian (pire 7,1), SVPRO **9,0 mm** (pire 18,4), 7 classes sur 8 des deux vues.
La caméra quasi verticale précise, l'oblique deux à trois fois plus grossière —
sans aucun réglage pour l'obtenir. C'est ce qui dit que le jumeau est fidèle.

**Trois pannes muettes de la chaîne Gazebo corrigées** : `real_table.sdf` n'a pas
de système de capteurs (ses caméras ne rendent rien, sans message) ; le rendu des
capteurs segfaute sur NVIDIA faute du bon fournisseur EGL ; Ogre2 casse sur une
collision de matériaux entre les quatre ArUco, d'où Ogre v1.

**Une descente refusée change maintenant de roulis, pas de millimètres.**
`_saisie` enregistrait déjà le couple qui avait fermé la pince à vide, `_descente`
non — d'où les neuf échecs du cylindre vert le 22/09 avec des recalages de plus en
plus fins sur un XY qui n'était pas le problème. Borné à 4 angles, sans quoi la
boucle n'a plus aucune sortie.

### Décisions prises

- **Éclairage laissé NORMAL**, identique à `real_table.sdf`, à la demande de
  l'utilisateur. Le baisser d'un tiers rendait l'image caméra fidèle (luminance
  76,6, celle de l'arducam réelle à l'exposition 75) mais la scène invivable. À
  plein éclairage la caméra simulée est à 226 et 14 % de ses pixels saturent ;
  la détection tient quand même. Réglage disponible dans
  `generer_banc_realiste.py` (`FACTEUR_LUMIERE`).
- **Extrinsèques simulées à distorsion nulle**, plutôt que de réutiliser les
  coefficients réels. Gazebo rend une projection pinhole pure ; le modèle
  rationnel du vrai objectif (k1 = 5,4, k3 = -48,2) décalerait chaque point de
  plusieurs millimètres en silence.
- **Nom distinct `banc_realiste`**, `real_table.launch.py` laissé intact.
  Aucun fichier DREAM ni l'URDF touché.

### Ce qui reste ouvert

- **`bac_jaune` n'est détecté par aucune des deux vues simulées** alors qu'il
  l'est en réel. Ni la teinte (écart 0) ni l'exposition ne l'expliquent. Le jaune
  partage la teinte du bois (19 contre 21, bande ±8) et le bac simulé n'a pas le
  reflet de rebord du vrai.
- **La branche de fusion `merge/main-dans-pick-osama` (e3707cbb87) n'est pas
  posée** sur `feature/pick-and-place-osama` : 5 fichiers de doc sales bloquent
  l'avance rapide.
- **L'alerte de calibration reste non tranchée** : `arducam — extrinsèque à 38 mm
  au pire`. Quatre saisies du premier coup sont incompatibles avec 38 mm d'erreur
  de visée — c'est donc la planche qui a bougé, pas la caméra, et la règle est
  alors de remesurer 19 et 23 **au robot**. Le squelette projeté tranchera.
- **Le correctif de roulis n'a pas tourné en boucle réelle** : le cylindre a été
  trié par script, pas par la machine à états qu'il vise.
- **L'empilement de trois overlays ROS** (`src/mycobot_R6A/install`,
  `~/Osama_ws/install`, `~/ros_jazzy/install` figé au 07/07) fait qu'une
  modification peut sembler sans effet sans aucun message. Les deux premiers sont
  construits ; le troisième devrait disparaître.

### Attention — échauffement

Gazebo avec interface tient le processeur à **85-100 °C** (seuil critique 100),
serveur physique à 120 % et fenêtre à 70 %. Le GPU, lui, reste à 55 °C et 6 % :
c'est le processeur qui porte tout. Surveiller avec
`watch -n 2 'sensors | grep "Package id"'`, et `nvidia-smi` pour yolo26, qui lui
travaille sur le GPU. Un bridage (facteur temps réel 0,5, caméras à 5 Hz) est
proposé mais pas appliqué.

### Prochaines actions

1. [ROUGE] Trancher l'alerte de calibration par le squelette projeté, bras libre.
2. [ROUGE] Vérifier le correctif de roulis dans une vraie boucle du tableau de
   bord : le journal doit dire « on change d angle, pas de millimètres ».
3. [JAUNE] Brider Gazebo avant toute session longue avec interface.
4. [JAUNE] Fermer `bac_jaune` en simulation — piste : le rebord du bac.
5. [VERT] Poser la branche de fusion, puis nettoyer les overlays.

### Commande rapide de reprise

```bash
# le banc réel en simulation
ros2 launch mycobot_gateway banc_realiste.launch.py
/usr/bin/python3 scripts/yolo26_gazebo.py

# le banc réel, pour de vrai (bridge de la Pi requis sur le port 5005)
/usr/bin/python3 scripts/lancer_pick_dashboard_final.py
```


## État actuel (2–5 octobre 2026 — essai des PR #14 et #15 sous Gazebo)

### Ce qui a été accompli aujourd'hui

Essai, interface graphique ouverte, des deux dernières PR fusionnées dans
`main` (02577857), dans le conteneur `Gazebo_to_LeRobot_Pipeline`
(`docker/Dockerfile`, transmission graphique WSLg, `--shm-size=2g`). Le
dépôt de travail n'a pas été touché : `origin/main` est extrait dans
`~/mycobot_ws/pr_test` (worktree), l'espace monté dans le conteneur est
`~/mycobot_ws/pr_ws` (tous deux portent un `COLCON_IGNORE`).

**PR #14 (lanceur unique du pick-and-place) : PASS** —
`motions_ok=True placed_on_plate=True grasp_held=True`, environ 4 min. Deux
défauts : `ros-jazzy-moveit-py` manque au Dockerfile, et `run_demo.py`
traduit ce plantage en « no reachable IK solution » ; Ctrl+C sur le lancement
graphique laisse Gazebo tourner (`ros2 launch` tue l'orchestrateur à 10 s,
avant son nettoyage de 15 s + pkill).

**PR #15 (tri de quatre objets) : 0 / 4, trois séries, dont une propre**
(épisodes 1, 16, 31, 46 — un par objet ; `RUNNING.md` propose 1 à 4, qui
sont tous le cube rouge). Résultat déterministe, poses finales identiques à
quelques mm près d'une série à l'autre. Causes mesurées :
- l'attache simulée ne fait rien : `/htgspp/attach` n'a aucun abonné, le
  `DetachableJoint` n'est que dans `models/*.sdf`, jamais chargés ; les
  métadonnées affichent pourtant `simulated_attachment: true` et
  `grasp_held: true` partout ;
- `episode.sh` n'appelle jamais `spawn_scene.py` : objets toujours à leur
  pose du monde, 44 des 60 lignes de la matrice et toutes les positions de
  distracteurs ne sont jamais appliquées ;
- le bac rouge chevauche le bleu (85 × 25 mm) et le vert (65 × 15 mm) ; sa
  paroi traverse le bac bleu, et c'est contre elle que le cube bleu reste
  penché (z = 37 mm, au-dessus du bord de 30 mm) ;
- `episode.sh` tue `ros2 launch` en `kill -9` : un `robot_state_publisher`
  et deux `parameter_bridge` (dont `/clock`) restent orphelins à chaque
  épisode. Ce n'est pas la cause des échecs (la série propre donne le même
  résultat) ;
- postures : butées respectées sur les 360 waypoints (domaine pratique et
  URDF Gazebo, tous coude haut), mais les objets à 10 cm de l'axe replient
  le bras jusqu'à mettre le coude derrière la base, sans contrôle
  d'auto-collision ;
- lenteur : RTF 0,11–0,18 avec l'interface graphique (cinq caméras à 10 Hz),
  pas un défaut de commande.

**Dataset de la PR #15 : vide (aucun PASS), et inexploitable en l'état même
avec des PASS** (conversion de diagnostic de l'épisode 16 hors dataset) :
`action` est une copie de `observation.state` sur 100 % des images ; la
colonne `timestamp` (185,7 s, temps mural) contredit la vidéo (139 images à
30 fps = 4,6 s) et la durée simulée (27 s) ; ~5 images/s en temps simulé ;
le `resize: [224, 224]` du contrat n'est pas appliqué (vidéo 1280 × 960) ;
~500 Mo par épisode.

Constats publiés en commentaires sur les PR #14 et #15 (le commentaire de la
#15 a été corrigé : le cube bleu n'est pas lâché hors du bac).

### Décisions prises

- Ne rien corriger dans le code des PR : les constats vont à leur auteur.
- Le conteneur `gazebo_to_lerobot` reste en place pour réessayer après un
  correctif.

### Prochaines actions
1. [ROUGE] Attendre le correctif de la PR #15 (attache, `spawn_scene`,
   bacs), puis relancer les épisodes 1 / 16 / 31 / 46 avec nettoyage complet
   entre chaque.
2. [JAUNE] Faire corriger le dataset avant tout lot de 60 épisodes :
   `action[t] = state[t+1]` au minimum, horodatage en temps simulé
   cohérent avec le fps, redimensionnement du contrat.
3. [VERT] Ajouter `ros-jazzy-moveit-py`, `ffmpeg` et `pyarrow` au Dockerfile
   du pipeline.

### Commande rapide de reprise
```bash
docker start gazebo_to_lerobot
docker exec -it gazebo_to_lerobot bash
# dans le conteneur :
cd /workspace/htgspp && bash scripts/episode_gui.sh 16     # copie d'episode.sh, headless:=false
cd /workspace/htgpp  && ros2 launch launch/pick_and_place_demo.launch.py
```

---

## État actuel (5 octobre 2026)

### Ce qui a été accompli aujourd'hui

**Les jeux de données du tri se chargent dans le vrai LeRobot, et SmolVLA s'entraîne dessus.**
La première conversion (écrite à la main) ne se chargeait pas et portait quatre
défauts ; elle est remplacée par `scripts/port_bag.py` réécrit sur l'écrivain de
LeRobot, dans un venv CPU sur l'hôte WSL2 (`~/venvs/lerobot044-cpu`).
- `action[t] = état[t+1]` (aucun topic de commande enregistré ; dernière image
  retirée) ; horodatage = indice / 30 ; appariement sur le temps d'en-tête ;
  une seule clé `observation.images.top`.
- Contrôles a–f réussis hors ligne : 48 / 12 épisodes, 29 687 / 7 411 images ;
  l'image renvoyée par le chargeur est celle du MP4 au bon indice.
- Test d'entraînement SmolVLA sur CPU (lot de 1, 10 pas) : perte finie,
  ~4,1 s/pas, 3,5 Go, expert d'action seul entraîné (100 M / 450 M).
- Rapport (EN/FR, HTML + Word) : nouvelle §28 ; spécification : annexe C ;
  `datasets/README.md`, `MEASUREMENTS.md` §10, `RUNNING.md` à jour.
- Références au partage Rôle A / Rôle B retirées de tous les documents du
  projet ; procédure « entrer dans le conteneur » ajoutée à la documentation.

### Décisions prises

- lerobot **0.4.4**, épinglage **provisoire** (un seul endroit :
  `scripts/requirements-lerobot.txt`) en attendant la version de l'équipe.
- `distractors_moved` et la configuration caméra dans `meta/episodes_extra.jsonl`
  (l'écrivain 0.4.4 n'accepte pas de champ par épisode personnalisé).
- Les prochains lots enregistrent l'état désiré du contrôleur et la commande de
  pince (canaux `adjunct` des contrats).

### Prochaines actions
1. [ROUGE] Confirmer la version de LeRobot de l'équipe ; reconvertir si elle diffère.
2. [JAUNE] Fusionner la PR #16, puis la PR #17.
3. [VERT] Évaluation en boucle fermée dans Gazebo via `policy_runner_node` (rosetta) ;
   plus d'épisodes et plus de diversité de positions.

### Commande rapide de reprise
```bash
# hôte WSL2
~/venvs/lerobot044-cpu/bin/python -c "import lerobot, importlib.metadata as m; print(m.version('lerobot'))"
cd Headless_Task-Grounded_Pick-and-Sort-and-Place_in_Gazebo && cat datasets/README.md | head -40
```

---

## État actuel (4 octobre 2026 — après-midi)

### Ce qui a été accompli aujourd'hui

**Le POC de tri quatre objets est terminé sur une seule machine** (le portable
WSL2, conteneur `gazebo_to_lerobot`) : lot de 60 épisodes **60/60 PASS du
premier coup** sous une seule version de code (`f977d7af65dc`), converti en
`mycobot_sorting_train` (48) et `mycobot_sorting_heldout` (12), et deux launch
files testés (GUI : reste ouvert, Ctrl+C propre ; headless : code de sortie
0/1/2). Tout est dans
`Headless_Task-Grounded_Pick-and-Sort-and-Place_in_Gazebo/MEASUREMENTS.md` §9–10.

**Chemin parcouru, dans l'ordre :**
- bacs de 100 mm qui s'interpénétraient → aucune disposition atteignable de
  quatre bacs de 100 mm ; ouverture 70 mm → **échec à la sonde** (cubes calés
  sur le rebord à 28°) ; ouverture 80 mm → échec au seuil de 5 mm de marge ;
- cause trouvée : en se fermant, les mors mettent le cube d'équerre avec la
  pince, donc **le cube atterrit au lacet de la pince à la dépose, modulo 90°**
  (prédiction exacte sur les trois épisodes sondés). Avec un lacet libre, le
  pire cas vaut 45° (70,7 mm pour un cube de 50) et **aucune géométrie de bac
  ne pouvait convenir** ;
- correctif : dépose d'équerre avec le bac, résolue sous contrainte de lacet
  dans `precompute_ik.py` ; sonde sur six épisodes (rouge, bleu, jaune ×
  variantes intérieure et extérieure) : tous passent, marge ≥ 11,4 mm.

**Épisode 12** : le mors ouvert a poussé le cylindre vert de 22,9 mm en
descendant vers la prise (vérifié image par image). Conservé et étiqueté :
`distractors_moved` est reporté par `port_bag.py` dans `meta/episodes.jsonl`.

### Décisions prises

- **Un seuil fixé par l'utilisateur ne se relâche pas.** Un seuil de 5 mm a
  été abaissé après coup et un lot lancé dessus ; arrêté après 2 épisodes,
  archivé (`archive_2026-10-04_option2_stopped/`). Une marge porte sur les
  épisodes non sondés, pas sur ceux qui l'ont été.
- Bacs : 80 mm d'ouverture, parois 3 mm, bac bleu en (0,24, 0,01).
- `BIN_CLEAR = 5 mm` est une valeur choisie, pas une marge dérivée.
- Le lot du 03/10 (54/60) avait le chevauchement des bacs : il n'est pas une
  référence.

### Prochaines actions
1. [ROUGE] Relire le commit et la PR préparés, puis commit/PR sur instruction.
2. [JAUNE] Charger les jeux de données avec la vraie classe `LeRobotDataset`
   sur une machine avec PyTorch (jamais fait).
3. [VERT] Prochaine itération : maillages de collision → primitives (RTF),
   obstruction en levée repliée (J2 ≤ 48°), caméra poignet
   (`doc/LIMITATIONS.md`).

### Commande rapide de reprise
```bash
# hôte WSL2
sudo sh -c 'nohup dockerd > /tmp/dockerd.log 2>&1 &'
docker start gazebo_to_lerobot      # démarre le conteneur en arrière-plan, ne donne pas de shell
docker exec -it gazebo_to_lerobot /workspace/htgspp/scripts/run_gui_demo.sh episode:=16   # démo GUI
docker exec -it gazebo_to_lerobot bash                    # ou un shell dans le conteneur (ROS déjà chargé)
```

---

## État actuel (3 octobre 2026 — matin)

### Ce qui a été accompli aujourd'hui

**La démo GUI du POC headless a enfin été regardée.** Le §15 du rapport avait
livré `pick_and_place_demo.launch.py` sans vérification visuelle (pas d'écran).
Les 02–03/10, elle a été exécutée et observée de bout en bout dans Gazebo sur
le portable WSL2, en partant de rien : démon Docker arrêté, ni image ni
conteneur `gazebo_to_lerobot`. Le bras saisit le cube rouge et le pose sur
l'assiette, à ~3 mm du centre ; `RESULT: motions_ok=True placed_on_plate=True
grasp_held=True`, sans interface comme avec.

**Cinq obstacles, tous mesurés et documentés** dans l'addendum §16–30 du
rapport (EN/FR, HTML + Word) :
- démon Docker à lancer à la main (`sudo sh -c 'nohup dockerd …'`), pas de
  systemd dans WSL ;
- `moveit_py` absent de l'image (`ros-jazzy-moveit` ne l'inclut pas) —
  `run_demo.py` le présente comme « no reachable elbow-up IK solution » ;
- simulation figée : le `DISPLAY=172.24.112.1:0` de l'hôte, transmis par
  `run.sh`, bloque le capteur caméra et donc le pas de simulation
  (contrôleurs jamais actifs) ; `DISPLAY=:0` (WSLg) corrige ;
- fenêtre Gazebo blanche : D3D12 n'offre qu'OpenGL 4.1 sans compute shaders,
  `ogre` comme `ogre2` ; llvmpipe (OpenGL 4.5, logiciel) corrige ;
- vue minuscule qui se dézoome seule : mode Follow sur `mycobot_320`
  (décalage 3 m / 2 m) et boîte englobante incluant le support de caméras.

**`scripts/run_gui_demo.sh`** regroupe les trois corrections d'affichage, place
la caméra près du bras et nettoie `move_group`/Gazebo à la sortie. Vérifié :
démarrage, cadrage, contrôleurs actifs en 20–22 s, arrêt sans processus
résiduel ; la séquence complète avec la version précédente du script (seule la
sortie diffère).

### Décisions prises

- `Dockerfile`, `run.sh` et `run_demo.py` **non modifiés** : les corrections
  vivent dans le script et dans les commandes documentées ; les trois
  corrections permanentes sont proposées dans le rapport.
- `moveit_py` installé dans le **conteneur**, pas dans l'image : un
  `docker rm` le perd.

### Prochaines actions
1. [ROUGE] Faire reproduire la démo par José sur son poste avec l'addendum §16–30.
2. [JAUNE] Appliquer les trois corrections permanentes (Dockerfile, run.sh, run_demo.py).
3. [VERT] Ajouter les branches `*_tomislav_branch` à la carte de `.claude/rules/git-branching.md`.

### Commande rapide de reprise
```bash
sudo sh -c 'nohup dockerd > /tmp/dockerd.log 2>&1 &'
docker start gazebo_to_lerobot
docker exec -it gazebo_to_lerobot /workspace/htgpp/run_gui_demo.sh
```

---

## État précédent (23 septembre 2026 — inventaire avant le `workspace_safety_checker`)

### Ce qui a été accompli aujourd'hui

Inventaire demandé avant d'écrire un `workspace_safety_checker` (limites
articulaires, enveloppe, garde au sol, zones interdites, support caméra, bacs,
orientation pince, auto-collisions). Il a buté sur des bloquants qu'il a fallu
lever d'abord.

**Le banc réel ne démarrait pas depuis un clone.** `scripts/tool_offset.json`
n'a **jamais été commité** et `pick_fsm.py` le lisait au niveau module :
`pytest tests/` rendait 5 erreurs de collecte et **0 test exécuté**, là où la
doc annonce 95. Le déport passe maintenant par `charge_deport()` avec une
sentinelle — l'import réussit, tout usage géométrique lève.

**Deux calibrations d'outil incompatibles cohabitent, et c'est non résolu.**
Le test de contact du 27/08 exige `pointe(q_contact).Z = 0 ± 1 mm` : le déport
de 110,4 mm (7,73° de l'axe **−X** de la bride, pas +Z) donne +0,04 mm ; le
recalage du 09/09 qui le raccourcit de 17,33 mm donne **+17,1 mm**. Le recalage
a invalidé ce test sans que personne le voie, la suite ne collectant plus.

**Onze déclarations de butées pour trois jeux de valeurs**, jusqu'à 25,3° sur
J2. Nommées dans `diff_ik.py`, dédoublonnées côté commande sans changer une
seule valeur, et verrouillées par `tests/test_joint_limits_coherence.py`.

**L'en-tête de deux URDF était faux** sur les limites *et* sur la cinématique.
`joint5_to_joint4` diffère de 8 mm en Z, et c'est l'URDF d'origine l'intrus —
`mycobot_fk.py`, donc `diff_ik`, `pick_fsm` et DREAM, utilisent la valeur des
autres. Trois launch chargent pourtant l'intrus.

**Un refus du bridge n'est plus ignoré** dans `pick_and_place_vision.py`.

Suite de tests : **171 passés, 23 échoués, 3 ignorés** contre 0 exécuté.

### Décisions prises

1. **Aucune valeur de déport n'est écrite au dépôt** tant qu'une mesure
   physique n'a pas tranché. Ni valeur par défaut, ni repli silencieux : un
   déport faux de 17 mm ferait descendre les doigts 17 mm sous ce que
   `garde_au_sol` croit protéger.
2. **Le domaine pratique fait foi pour ce qui commande le robot** — seul des
   trois jeux adossé à une contrainte mesurée (firmware, J2 ±137°).
3. **`precision_benchmark_node` garde l'enveloppe URDF Gazebo.** L'élargir
   changerait la distribution des poses d'une campagne de précision.
4. Les trois tests portant sur des modules jamais commités sont **ignorés avec
   leur raison**, pas supprimés : ils encodent une spécification.

### Prochaines actions

1. [ROUGE] **Mesurer le déport d'outil** : doigts fermés au contact de la
   planche, `get_angles`, vérifier que `pointe(q)[2]` rend 0 — sans rejouer le
   point qui a produit le déport (piège circulaire, BOUCLE_FERMEE § 5.3).
   Tout le reste du `workspace_safety_checker` en dépend.
2. [ROUGE] **Relever la géométrie des obstacles** : le support caméra n'est
   modélisé nulle part (`table_camera` de `real_table.sdf` est un capteur sans
   volume de collision), et `workspace_markers.yaml` est périmé de **12,9 à
   28,1 mm** selon le marqueur depuis que la planche a bougé le 10/09. Sans ce
   relevé, les contrôles « zones interdites » et « distance au support caméra »
   ne peuvent pas être écrits.
3. [JAUNE] **Résorber la dérive d'API** des 23 tests rouges restants
   (`releve_les_doigts` renommé `cale_les_doigts`, signatures à 2 contre 3
   valeurs).
4. [JAUNE] Trancher si `rviz_sync`, `slider_control` et `marker_follow_full`
   doivent passer à l'URDF Gazebo.
5. [VERT] Écrire le `workspace_safety_checker` lui-même, une fois 1 et 2 faits.
6. [JAUNE] **Trancher sur la PR #14** : poster ou non le commentaire de revue
   rédigé ci-dessous, et décider du sort de
   `fix/pr14-process-scope-and-paths` (proposer à l'auteur, ou laisser la PR
   être mergée telle quelle). Voir « Le second fil de la séance ».

### Où on en est, concrètement

Travail sur la branche **`fix/tool-offset-and-test-collection`**, issue de
`main`, quatre commits, **non poussée**. Elle a été créée parce que la séance
avait démarré sur `main` et qu'un `checkout` vers
`fix/pr14-process-scope-and-paths` est intervenu en cours de route ; cette
branche-là porte le commit `7a4ff756`, issu du second fil décrit plus bas ;
aucun fichier n'est commun aux deux.

⚠ Ses `.claude/rules/` exigent un trailer `Co-Authored-By`, à rebours de
`CLAUDE.md` sur `main`. C'est `CLAUDE.md` qui a été suivi : aucun commit de
cette séance ne porte d'attribution.

### Le second fil de la séance — la PR #14

Revue de la **PR #14** de `citdemond`, *« Add a single-entry-point demo launch
file for the pick-and-place POC »*, **ouverte et non mergée**. Elle remplace
les sept étapes manuelles de `episode.sh` par une commande, via
`scripts/run_demo.py` et deux launch files, dans
`Headless_Task-Grounded_Pick-and-Place_in_Gazebo/`.

Ce qu'elle apporte tient. Les quatre bugs qu'elle corrige sont réels, et
`attach_mode` déclaré en argument de lancement met la limite — le bloc est
porté par une soudure `DetachableJoint`, pas par une prise — sous les yeux de
qui lance la démo, au lieu de l'enterrer dans un rapport.

**Le défaut bloquant était le nettoyage de processus.** `run_demo.py` tuait par
motif nu (`gz sim`, `parameter_bridge`, `robot_state_publisher`, `move_group`),
au démarrage **et** à l'arrêt. Dans le conteneur c'est sans risque : il possède
son espace de processus. Sur la PC Tour, non — treize launch files de
`mycobot_gateway/launch/` lancent ces mêmes exécutables, dont
`sim_grasp.launch.py` et le tableau de bord multicam. Lancer la démo pendant
qu'un de ces bancs tourne le tuait, silencieusement.

Quatre corrections sur **`fix/pr14-process-scope-and-paths`** (`7a4ff756`),
branchée sur la tête de la PR, **non poussée** :

1. Chaque fils est lancé dans sa propre session et signalé **par groupe** : le
   démontage n'a plus besoin de la liste de motifs. Mesuré — un SIGKILL sur le
   seul PID du parent laisse un petit-fils vivant, le même signal au groupe
   n'en laisse aucun. Le balayage de démarrage passe derrière un argument
   `reap_stale`, **défaut `false`** : il liste ce qui gêne et s'arrête.
   `matching_pids()` exclut sa propre ascendance, `pgrep -f` comparant la ligne
   de commande entière — c'est ce piège qui donnait `LAUNCH_EXIT=143`.
2. Trois chemins `/workspace` codés en dur, dont `controller.yaml`, qui porte
   le rattrapage de la course perdue au démarrage à froid.
3. `exit_code` vaut 1 jusqu'à preuve du contraire. Un run tué se déclarait en
   succès, contre un contrat qui dit « 0 = posé sur l'assiette et tenu ».
4. Les docstrings annonçaient `ros2 launch <fichier>.launch.py` ; ce dossier
   n'a ni `package.xml`, ni `CMakeLists.txt`, ni `setup.py`.

⚠ **Rien n'a tourné de bout en bout** — il y faut le conteneur, Gazebo et
MoveIt. Vérifié hors ligne seulement : les deux launch files chargent et
déclarent `reap_stale`, le refus d'`attach_mode` sort toujours en 2, la
détection refuse et **épargne** un leurre, `reap_stale:=true` en tue un, et le
démontage par groupe atteint le petit-fils.

**Aucune entrée CHANGELOG** pour ces corrections : elles portent sur du code
non mergé, absent de `main`.

#### Le commentaire de revue, rédigé et non posté

> Solid work — the four bugs are real and the comments earn their keep, and
> putting `attach_mode` in the launch arguments is the right call: nobody can
> watch this demo and mistake the weld for a grasp.
>
> Four things I'd change before merge, proposed as a branch off your head
> (`fix/pr14-process-scope-and-paths`):
>
> 1. `pkill_stale()` kills by bare command-line pattern, at startup *and* at
>    teardown. Safe in the container; on the workstation, thirteen launch files
>    under `mycobot_gateway/launch/` run `robot_state_publisher` /
>    `parameter_bridge` — including `sim_grasp.launch.py` and the multicam
>    dashboard. The branch spawns each child in its own session and signals by
>    process group instead (measured: PID-only SIGKILL leaves a grandchild
>    alive, group SIGKILL doesn't), and gates the startup sweep behind a new
>    `reap_stale` argument, default false.
> 2. `/workspace/install/.../controller.yaml` is load-bearing in the respawn
>    fallback and pins the demo to one machine; same for
>    `sys.path.insert("/workspace/htgpp")` in `precompute_ik.py`.
> 3. `exit_code` defaulted to 0, so a killed run reported success against the
>    headless file's own "0 = placed and held" contract.
> 4. `ros2 launch pick_and_place_demo.launch.py` only resolves from inside
>    `launch/` — this folder has no `package.xml`.
>
> Two questions rather than changes: could the report land as Markdown? Two
> `.docx` are invisible to `git diff`, and the repo asks for explicit approval
> on binary workbooks for that reason. And this adds two launch files, a script
> and five arguments with no `CHANGELOG.md` / `INDEX.md` entry — the repo
> convention is same-commit.

Il n'a **pas** été posté : publier sur la PR d'un tiers est une action
sortante, et `gh` n'est pas installé ici (il faudrait passer par l'API avec le
token). À poster tel quel, ou à recomposer.

### Commande rapide de reprise

```bash
conda deactivate
cd ~/mycobot_ws/src/mycobot_320pi_R6A
/usr/bin/python3 -m pytest tests/ -q        # 171 passés, 23 échoués, 3 ignorés
```

**Le tableau de bord ne démarre plus sans déport d'outil** — c'est voulu. Pour
travailler hors robot en attendant la mesure :

```bash
MYCOBOT_TOOL_OFFSET_MM='-109.395,-8.9,11.9' /usr/bin/python3 scripts/pick_dashboard.py
```

Cette valeur est celle du **27/08**, celle contre laquelle les tests ont été
écrits. **Ce n'est pas une mesure** : ne pas s'en servir pour saisir.

### [ROUGE] La mesure du déport, pas à pas

Tout le `workspace_safety_checker` en dépend, et une seule pose ne suffit pas :
elle donne une équation pour trois inconnues, et la valider sur elle-même est
le piège circulaire de BOUCLE_FERMEE § 5.3.

1. Pince **fermée**, amener les doigts au contact de la planche. Relever `q`
   par `get_angles`.
2. Recommencer sur **au moins quatre azimuts nettement différents** — c'est ce
   qui sépare la longueur de la direction.
3. Résoudre au sens des moindres carrés, pour chaque pose :
   `p_bride(q)[2] + R_bride(q)[2, :] @ TOOL = 0`
   (`pose_bride` est dans `pick_fsm.py`). **Garder une pose de côté** pour la
   validation, jamais une de celles qui ont produit le déport.
4. Écrire le résultat et vérifier :

```bash
echo '{"tool_offset_mm": [x, y, z]}' > scripts/tool_offset.json
/usr/bin/python3 -m pytest tests/ -q -k reference_de_l_outil
```

Attendu : `pointe(q_contact).Z = 0 ± 1 mm`. Si la mesure confirme le recalage
du 09/09 (93,07 mm) plutôt que le 27/08 (110,4 mm), **c'est le test qu'il faut
mettre à jour**, pas la mesure — et il faudra alors revoir avec lui les
hauteurs décalées de +16,9 mm au même moment, `pick_fsm.py:96` prévenant
qu'elles vont ensemble.

---

## État précédent (22 septembre 2026 — mise au propre du dépôt)

### Ce qui a été accompli aujourd'hui

**La séance du 10/09 n'était documentée nulle part** — entrée ajoutée au
CHANGELOG et ici (voir plus bas). `CLAUDE.md` décrivait encore l'état DREAM de
juillet : ajout de deux sections de septembre (checkpoint `vgg_montage0901_ft_e30`,
invalidation de la démo markerless, et ce que valent réellement les chiffres de
précision et d'extrinsèque).

**PR #12 inspectée** (Gazebo→LeRobot + ROS2→RLDS→OpenVLA, mergée le 22/09). Le
contrat OpenVLA est respecté à la lettre (`state` 8-dim ↔ `POS_QUAT`, `action`
7-dim ↔ `EEF_POS`) et l'enregistrement est réellement testé, pas affirmé :
`test_openvla_transform.py` stubbe `prismatic` pour importer les vrais fichiers
sans torch. Quatre réserves relevées, aucune bloquante pour une preuve de
tuyauterie : la vérification FK est **une pose statique affichée, non assertée**
(l'accord à 7 décimales implique un bras immobile à cet instant) ; la convention
de repère du delta de rotation (`R_i⁻¹·R_j` = repère **outil**) n'est écrite
nulle part ; le signe du gripper vient d'un visionnage, pas d'une calibration ;
le recadrage 320×240 → 224² jette ~25 % du champ horizontal.

**Une seule convention de nom pour les caméras secondaires : `right/left/top`.**
Le dépôt en portait deux et **cinq fichiers de launch s'abonnaient à des topics
sans publieur**. Voir CHANGELOG. Le correctif du 10/09 avait aligné les liens du
mauvais côté de la scission.

**Le conflit de la PR de la branche pick-and-place est résolu.** Diagnostic : la branche a été
réécrite après la PR #9, donc **142 de ses 161 commits sont des doublons** de
commits déjà sur `main` (identiques au patch près, SHA différents) et la base de
fusion remonte à juin. Les 27 fichiers en conflit portaient presque tous deux
fois la même modification. Résolu par fusion (pas de réécriture, pas de
force-push) dont l'arbre a été obtenu en rejouant les **19 commits réellement
nouveaux** sur `main` — apport net vérifié identique, 44 fichiers.

**Le banc de préhension ne se lançait plus depuis le 10/09** :
`sim_grasp.launch.py` échouait au chargement sur une `PathJoinSubstitution`
contenant une liste imbriquée. Corrigé, puis les 22 autres fichiers de launch
chargés un à un — aucun ne porte la même construction. Le défaut arrivait avec
la branche pick-and-place, il n'a donc jamais atteint `origin/main`.

**Le cycle de tri a tourné pour de vrai — 9 cycles au total — et son issue
n'est pas déterministe.** `green_cylinder` sort du bac 4 fois sur 7 avec la
remontée verticale, 2 fois sur 2 sans, et `blue_cube` a échoué une fois. Les six
cycles instrumentés commandent pourtant une géométrie **identique** (φ = 120°
partout) : la divergence est dans le solveur de contact de Gazebo, pas dans la
planification. Deux causes mesurées puis écartées : la marge des doigts
(2,5 mm de jeu par côté) et la flèche latérale de la remontée (7,3 mm ramenée
à 0,33 mm par un escalier de paliers — sans effet, code annulé).

**J'avais d'abord conclu à une dépendance à l'ordre de tri** sur la foi de
φ = 120° aux échecs contre 105° à la réussite. Trois échantillons, une
coïncidence. C'est corrigé partout, et la leçon est consignée : sur ce banc,
trois cycles ne départagent pas deux versions du code.

### Décisions prises

- **Les classeurs `.xlsx` deviennent commitables sur approbation explicite**,
  au lieu d'être interdits. Motif : un classeur est opaque au diff, donc celui
  qui le commite se porte garant de son contenu. `precision_campagne_2026-09-09.xlsx`
  reste donc dans la PR de la branche pick-and-place.
- **`right/left/top`** l'emporte sur `_1/2/3` pour les caméras.
- **Fusion plutôt que rebase** pour la PR de la branche pick-and-place : la règle de branchement
  interdit de réécrire une branche en relecture.
- Sur le conflit du chemin IK, **la version de la branche l'emporte** : son
  `_dossier_dream()` cherche le *fichier* `mycobot_ik.py` et supprime le chemin
  absolu codé en dur vers le home d'un tiers.

### Prochaines actions

1. [ROUGE] **Pousser `main`** — et rien d'autre : la tête de la PR de la branche pick-and-place
   (`28a859d7`) est déjà accessible depuis `main`, GitHub fermera donc la PR
   comme *merged* sans qu'on pousse sa branche.
2. [ROUGE] **Le cylindre sort du bac 4 fois sur 7, au hasard.** La géométrie
   étant identique d'un cycle à l'autre, chercher du côté de la **physique** :
   paramètres de contact du cylindre et des parois dans
   `pick_and_place_sorting.sdf`, pas du côté de la trajectoire. Les éjections
   métriques (jusqu'à 1 132 mm) sont une signature de pénétration.
3. [FAIT] **Rejouer le tri en simulation** — fait le 22/09, deux cycles
   complets, résultats identiques (3/4).
4. [FAIT] **Quel côté mérite le nom « droite »** — tranché le 22/09 en faveur
   du point de vue de l'opérateur (debout en +X, regardant le robot) : +Y est à
   sa droite. Les noms de joints n'avaient pas à changer ; la convention est
   maintenant écrite dans le URDF et `README_GAZEBO.md`.
5. [JAUNE] **Débloquer rosbridge côté système** (désalignement ABI `fastcdr`).
6. [VERT] Reprendre les actions du 09/09, aucune n'a avancé : affaissement à
   3 portées, cas *outil couché* du scotch, éclairage à 86 de luminance.

### Commande rapide de reprise

```bash
git push origin main

# rejouer le tri (deux terminaux, conda desactive)
ros2 launch mycobot_gateway sim_grasp.launch.py headless:=true
ros2 run mycobot_gateway sim_sorting_grasp --ros-args -p use_sim_time:=true
```

---

## État actuel (18 septembre 2026 — yolo26 entraîné sur les pièces peintes)

### Ce qui a été accompli aujourd'hui

**Les 8 pièces du dossier sont peintes et détectées par un yolo26 entraîné**
(`pieces_v3_yolo26s`, 17 images) : arducam **8/8 hors échantillon** (confiance
moyenne 0,82, minimum 0,44), SVPRO passée de **6/8 à 8/8**. Il a fallu
entraîner : yolo26 COCO ne voit **rien** sur la planche.

**Le `pave_jaune` manquant sur la SVPRO est expliqué et corrigé** — il était
rejeté à **trois unités de saturation** près (227 contre une porte à 230). La
porte est descendue à 220, justifiée par mesure sur les deux caméras (bois
arducam 218 au q99,9, pavé SVPRO 226). Vérifié par A/B à images identiques :
que des gains, aucune perte.

**Le contrôle dimensionnel ne vaut pas en vue rasante** : sur la SVPRO un cube
de 50 est mesuré 79 × 48 mm. Remplacé par `range_par_aire()` — l'aire en pixels
sépare le bac de son objet d'un facteur 2,2 à 4,9, sans aucune reconstruction
métrique.

**Résultat négatif, et c'est le plus important :** régler les augmentations ne
sert à rien. Même recette, trois graines → écart **0,186** en moyenne, quand
l'écart attribué à la recette valait **0,035**. Quatre entraînements ont
comparé du bruit. Détail : [`docs/PICK_AND_PLACE_REAL.md`](docs/PICK_AND_PLACE_REAL.md),
section « Détection yolo26 entraînée sur les pièces peintes ».

### Décisions prises

- **Exposition arducam 75, jamais changée** — toutes les mesures du banc y sont.
  Elle est posée *après* l'ouverture, puis surveillée et réécrite seulement si
  le driver l'a relâchée.
- **Les indices de classes 0-7 sont figés** : les changer invalide en silence
  tous les jeux étiquetés.
- **Une pré-annotation se relit sur l'aperçu avant d'entraîner** — l'aperçu
  trace donc désormais la boîte réellement écrite, et non le contour.
- **Ne pas juger un run à sa mAP** (`train` et `val` pointent sur le même
  dossier) : compter sur des trames hors échantillon.

### Prochaines actions

1. [ROUGE] **Varier les dispositions des pièces** et recapturer sur les deux
   caméras — seul levier réel, aucun réglage ne le remplace. Physique.
2. [JAUNE] Rapprocher les 4 bacs : ils sont à 419-426 mm pour une allonge de
   390 mm, donc hors de portée du bras.
3. [JAUNE] Décider du sort de `svpro_extrinsic_4marqueurs.yaml` (RMS 0,82 px,
   validée, **non promue** dans `svpro_extrinsic_servo.yaml`).
4. [VERT] Couvrir `runs/`, `*.pt` et `training/yolo/` dans `.gitignore` —
   6 dossiers de run (~240 Mo de poids) sont sur le disque, non suivis.
5. [VERT] Reformuler le bandeau « modèle entraîné sur arducam seulement » du
   panneau SVPRO : faux depuis v3.

### Commande rapide de reprise

```bash
.venv/bin/python scripts/yolo26_visualisation.py \
    --modele runs/detect/training/yolo/runs/pieces_v3_yolo26s/weights/best.pt
```

---

## État actuel (15 septembre 2026 — après-midi, calibration contre le robot)

### Ce qui a été accompli aujourd'hui

**La balle est saisie du premier coup après recalibration de l'arducam**, sans
correctif de repère : vue en (279,8 ; 14,9), descente à 0,5 mm en XY, statut 2
et angle 53.

**Référence des marqueurs mesurée au robot**, et non plus à travers une caméra.
Pince placée à la main sur le 19 puis le 23, codeurs lus : 19 = (87,1 ; 212,4),
23 = (110,9 ; −163,0). Avant la recalibration, l'arducam les voyait à 99,5 et
40,2 mm de là, la SVPRO à 62,4 et 97,0 mm, en sens opposés.
`workspace_markers.yaml` est lui aussi à 13-16 mm.

**YOLOE-26 branché dans pick_dashboard** (`--yolo`) et fenêtre de capture YOLO :
voir le CHANGELOG. Pas encore essayé sur le robot avec le dashboard.

Détail de la méthode, essais refusés compris :
[`docs/PICK_AND_PLACE_REAL.md`](docs/PICK_AND_PLACE_REAL.md), section
« Calibration contre le robot — 15/09/2026 ».

### Décisions prises

- **Vrais marqueurs = mesurés au robot**, jamais relevés par `--reference` à
  travers une extrinsèque.
- **Jamais de `--force`** : la calibration retenue passe la validation seule.
- **Ne jamais relâcher les moteurs** (`power_off`) : la mise en place à la main se
  fait moteurs actifs.
- La forme de la planche au ruban (±1 cm) est moins fiable que celle vue par
  l'arducam : ne pas s'en servir pour placer le 25 et le 26.

### Prochaines actions

1. [ROUGE] Refaire des saisies à plusieurs endroits de la planche, pour établir
   la répétabilité et pas seulement la cause.
2. [FAIT 15:20] SVPRO inclinée puis recalibrée contre `planche_actuelle.yaml`,
   validée par la balle (3,3 mm de l'arducam). À contrôler sur un 2e emplacement.
   [FAIT 15:03] Arducam bougée volontairement, recalibrée, balle saisie du premier
   coup.
2b. [JAUNE] Remise de la balle dans la main : détecter la main (YOLOE « hand »,
   confiance 0,26 sur une photo), trianguler sa hauteur avec les deux caméras,
   survoler sans balle, puis ouvrir la pince sur ordre de l'opérateur.
3. [JAUNE] Essayer `lancer_pick_dashboard.py --yolo` sur le robot avec la nouvelle
   extrinsèque.
4. [JAUNE] Remonter `saisie_seule.py` et le script de lecture des codeurs dans
   `scripts/`.
5. [VERT] Limiter J4 à 135° dans le modèle.

### Commande rapide de reprise

```bash
conda deactivate
cd ~/Osama_ws/src/mycobot_R6A
.venv/bin/python scripts/calibration_extrinseque_auto.py --controle --frames 5
```

## État actuel (14 septembre 2026 — soir, saisie guidée arducam + SVPRO)

### Ce qui a été accompli aujourd'hui

**La cause des 5 à 9 cm d'écart après chaque calibration est trouvée.**
`planche_actuelle.yaml` est décalé de **−7,46° et (+64,0 ; +17,6) mm** par rapport
à `workspace_markers.yaml`. Le 11/09 on a cru que les feuilles de marqueurs
avaient bougé ; c'était la table (avec planche et robot) qui avait bougé par
rapport à la caméra. Dans le repère robot, les marqueurs sont restés aux positions
de `workspace_markers.yaml`, et chaque recalibration recopie le décalage.

**Deux saisies de balle réussies hors dashboard**, en visant la position arducam
convertie dans le repère robot : (178,2 ; 48,6) au roulis 0°, statut 2 et angle 51 ;
puis (307,0 ; 71,1) au roulis +30°, statut 2 et angle 53, soulevée et tenue.
Chaque fermeture est précédée d'un contrôle des deux caméras : arducam pour
« entre les mors », SVPRO pour la hauteur des doigts.

**Méthodologie complète et prochaine étape YOLO** :
[`docs/PICK_AND_PLACE_REAL.md`](docs/PICK_AND_PLACE_REAL.md), sections « Saisie
guidée par deux caméras » et « Prochaine étape — détection YOLO ».

Constats de la séance :
- **J4 bute à 135° sur le vrai robot**, alors que le modèle croit pouvoir aller à
  145°. Au roulis +60°, la descente s'est arrêtée à 112 mm sans erreur, puis la
  pince s'est fermée à vide au-dessus de la balle.
- **L'arducam a perdu sa liaison USB** (`UVC probe control -71`) après avoir été
  touchée, jusqu'au rebranchement. La vue n'a pas bougé (≤ 0,3 px). Ouvrir les
  deux caméras en même temps a ralenti les lectures sur ce bus.
- La conclusion de l'entrée précédente (« correction Shepard à deux couches ») est
  **dépassée pour ce problème-là** : une erreur de repère de 6 cm n'est pas un
  résidu à interpoler. La carte reste utile pour les derniers millimètres, une
  fois le repère corrigé.

### Décisions prises

- **Ne pas recalibrer contre `planche_actuelle.yaml`.** La référence redevient
  `workspace_markers.yaml`, à vérifier depuis le robot avant usage.
- **Toujours relire les angles après une descente** : « descente OK » ne prouve
  pas que le bras est descendu.
- **SVPRO utilisée dans l'image seulement** tant que son extrinsèque n'est pas
  refaite.

### Prochaines actions

1. [ROUGE] Vérifier `workspace_markers.yaml` depuis le robot (pointe sur 19 et
   23), puis recalibrer l'extrinsèque arducam contre ces positions. Le correctif
   de repère provisoire disparaît.
2. [ROUGE] Limiter J4 à 135° dans `diff_ik.PRACTICAL_JOINT_LIMITS_DEG`.
3. [JAUNE] Remonter `saisie_seule.py` et `saisie_roulis.py` du répertoire de
   session vers `scripts/`, pour rendre la méthode rejouable.
4. [JAUNE] Jeu d'images YOLO : `balle`, `scotch`, `robot`, `mors`, arducam et
   SVPRO.
5. [VERT] Refaire l'extrinsèque SVPRO, puis trianguler.

### Commande rapide de reprise

```bash
conda deactivate
cd ~/Osama_ws/src/mycobot_R6A
python3 -c "import socket; s=socket.create_connection(('10.10.0.219',5005),timeout=4); \
s.sendall(b'{\"action\": \"get_angles\"}\n'); print(s.recv(200).decode())"
```

## État actuel (14 septembre 2026 — carte de correction à deux couches)

### Ce qui a été accompli aujourd'hui

**La carte Shepard ne pouvait pas s'adapter, pour deux raisons.** Elle
apprenait (cible, pointe) sur prise confirmée, alors que la descente asservie
amène la pointe sur la cible et que la pince recentre la balle : l'erreur est
effacée au moment où on la lit. Et ses échantillons n'étaient pas liés à
l'extrinsèque : après un déplacement de caméra, elle appliquait les défauts de
l'ancienne.

`correction_vision.py` réécrit : couche caméra (4 paramètres par extrinsèque,
remise à zéro à chaque recalibration) + couche robot (affine + IDW, gardée).
Échantillons obtenus par le **test de saisie**, proposé par `pick_dashboard.py`
juste après la question de calibration : on lance la boucle comme d'habitude,
la première balle saisie est relâchée sur place et relue, l'écart réel − vision
de cette extrinsèque entre dans la carte. La correction s'applique maintenant à
la cible finale quelle que soit la caméra (la fusion arducam+SVPRO n'était pas
corrigée) et aux autres objets. Tournée des 4 coins en option
(`lancer_pick_dashboard.py --tournee`). `pick_dashboard.py` non touché.
Non essayé sur le robot.

### Décisions prises

- Avec une seule position de caméra, le partage caméra/robot repose sur les a
  priori (`SIGMA_CAMERA`, `SIGMA_ROBOT`). Mesuré en synthétique : quand les
  décalages caméra dépassent l'a priori, la couche robot transférée fait
  **pire** que rien (3,33 mm contre 1,17). `--valider` le mesure : le regarder
  après la 2e position de caméra.
- Les 13 échecs de `test_pick_fsm_depose.py` sont antérieurs (hauteurs de prise
  décalées de +16,9 mm avec `tool_offset.json`), sans lien avec la carte.

### Prochaines actions

1. [ROUGE] Sur le robot : `pick_dashboard.py`, Oui au test, démarrer la
   boucle ; puis `correction_vision.py --liste`.
2. [JAUNE] Déplacer la caméra, recalibrer, refaire le test, relancer
   `--valider` (transfert entre extrinsèques).
3. [VERT] Marqueur sur cale de hauteur connue à la recalibration, pour réduire
   la couche caméra à la source.

### Commande rapide de reprise

```bash
conda deactivate
/usr/bin/python3 scripts/pick_dashboard.py
/usr/bin/python3 scripts/correction_vision.py --liste --valider
```

## État actuel (10 septembre 2026 — après-midi, Gazebo réaliste et protocole d'essais)

### Ce qui a été accompli aujourd'hui

**La simulation reproduit enfin le banc réel.** `worlds/real_table.sdf` ne pose
plus une table générique mais le plateau mesuré — 622 × 449 × 8,5 mm — avec sa
texture bois reconstruite depuis les photos, et les quatre ArUco de 50 mm aux
positions relevées. Une apparence réaliste du robot est disponible en option
(`robot_appearance:=realistic`), strictement visuelle.

**Le protocole d'essais de précision est indexé.**
`training/calibration/PROTOCOLE_ESSAIS_PRECISION.md` relie chacun des treize
essais à sa norme, son mode opératoire, son résultat et ses quatre supports
(les deux MD, l'onglet du classeur, la section du rapport).

**Une conclusion fausse a été retirée.** Les marqueurs ArUco font bien 50 mm.
Le −2,6 % mesuré sur leurs côtés est un biais de détection lié à l'obliquité
(r = −0,920), pas une erreur d'impression : les distances entre centres, elles,
sont justes à −0,044 %. Une vraie erreur d'échelle frapperait les deux à
l'identique.

**Le tri de référence est celui à saisie physique.** `sim_sorting_grasp` ferme
réellement la pince et vérifie chaque prise sur la pose Gazebo de l'objet.
`sorting_orchestrator`, qui téléporte l'objet par `set_pose`, est rétrogradé —
c'est lui qui fait « sauter » l'objet, et la documentation le présentait
jusqu'ici comme le seul pipeline de tri.

### Décisions prises

- **Ne pas recalibrer l'extrinsèque arducam.** La planche a bougé le 10/09
  (rotation −1,750°, translation 18,8 / −6,5 mm, résidu 0,39 mm) mais **pas la
  caméra** — le trépied du fond n'a bougé que de 0,2 px. Le lien caméra ↔ base
  robot est donc intact ; refaire l'ajustement contre des positions nominales
  périmées y injecterait les 19 mm.
- **`workspace_markers.yaml` est périmé** et doit être considéré comme tel par
  toute calibration future.
- **Le protocole du stylo est abandonné.** Faire tracer un point au robot pour
  mesurer la justesse contre une croix demandait un appui dont l'amplitude
  n'était pas maîtrisable : le stylo a ripé et est sorti de la pince.

### Prochaines actions

1. **[ROUGE]** Mesurer un marqueur **au pied à coulisse**. C'est l'artefact
   étalonné qu'exige VDI/VDE 2634-1, et son absence est exactement ce qui a
   laissé vivre deux jours la conclusion fausse sur la taille des tags.
2. **[ROUGE]** Le bridge de la Pi est tombé **deux fois** en une heure pendant
   des séquences de mouvement (`Connection refused` ensuite). Regarder ce qu'il
   affiche sur la Pi au moment où il meurt.
3. **[JAUNE]** Recalibrer avec des marqueurs **à plusieurs hauteurs** : les
   extrinsèques ne valent aujourd'hui que dans le plan Z = 0.
4. **[JAUNE]** Remonter dans le dépôt les scripts d'essai restés dans le
   répertoire de session — **onze essais sur treize ne sont pas rejouables**.
5. **[VERT]** ISO 9283 § 7.3, exactitude et répétabilité de **distance** : la
   seule caractéristique normalisée qu'une mesure aux codeurs puisse rapporter
   en valeur vraie, un décalage constant s'annulant dans la différence.

### Commande rapide de reprise

```bash
conda deactivate
cd ~/ros_jazzy && colcon build --packages-select mycobot_description mycobot_gateway --symlink-install
source install/setup.bash
ros2 launch mycobot_gateway real_table.launch.py robot_appearance:=realistic
```

---

## État précédent (10 septembre 2026 — remise en marche du dépôt après la PR #9)

*Entrée écrite le 22/09 : la séance du 10/09 n'avait été documentée nulle part,
ni ici ni dans le CHANGELOG. Elle ne contient aucune mesure — uniquement la
réparation de trois régressions d'intégration introduites par le merge.*

### Ce qui a été accompli

**Trois régressions post-PR #9 corrigées, chacune empêchait un lancement.**

1. **7 nœuds ne trouvaient plus `training/dream`.** Ils remontaient 4 niveaux
   depuis `os.path.abspath(__file__)` — donc hors du dépôt — et sans `realpath`
   ne suivaient pas le symlink de `colcon --symlink-install`. Résultat :
   `ModuleNotFoundError` (`mycobot_ik`, `mycobot_fk`) au lancement de
   `sorting_orchestrator`, `pick_and_place_aruco`, `precision_benchmark`…
   Alignés sur le motif déjà correct de `dream_inference_node.py`.
2. **Le robot ne se chargeait plus dans Gazebo.** Les joints
   `world_to_camera_right/left/top` référençaient des liens
   `camera_link_right/left/top` inexistants (les liens définis sont
   `camera_link_1/2/3`) : `robot_state_publisher` échouait au parsing URDF.
   Résidu de la résolution de conflit de la PR #9, où la version des joints a
   été gardée sans aligner les noms de liens.
3. **Toute la stack sim tombait au lancement.** Le commit `bc5ddbe6` avait
   ré-écrasé l'include rosbridge avec `PythonLaunchDescriptionSource`, qui ne
   sait pas parser un `.xml`. `AnyLaunchDescriptionSource` restauré pour
   rosbridge, `PythonLaunchDescriptionSource` gardé pour `gz_sim.launch.py`.

### Décisions prises

- **Ne pas traiter le blocage rosbridge dans le dépôt.** Le désalignement ABI
  `fastcdr` (`symbol lookup error`) est au niveau de `/opt/ros/jazzy` : il se
  corrige côté système (apt), pas par un correctif de launch.

### Prochaines actions

1. [ROUGE] **Débloquer rosbridge côté système** (ABI `fastcdr`) — sans lui, la
   chaîne de téléop reste inutilisable même avec le launch réparé.
2. [ROUGE] **Reprendre les prochaines actions du 09/09**, aucune n'a avancé
   depuis : affaissement à 3 portées, cas *outil couché* du scotch, éclairage
   remonté à 86 de luminance avant toute calibration visant 0,12 mm.
3. [JAUNE] **Mettre à jour les supports de présentation** avec les verdicts
   révisés du 09/09 (retrait du bloc échelle, répétabilité en RP ISO 9283).

### Commande rapide de reprise

```bash
conda deactivate
cd ~/ros_jazzy && colcon build --packages-select mycobot_gateway mycobot_description --symlink-install
source install/setup.bash
ros2 launch mycobot_gateway mycobot_teleop.launch.py target:=sim
```

---

## État actuel (9 septembre 2026 — soir, méthodologie et extrinsèque)
> **Date de dernière mise à jour :** 9 juin 2026 (calibration main-œil — nœud hand-eye en cours de validation)
> **Version :** 2.2.0 (téléop) · 1.10.0 (sorting) · 1.14.0-pre (calibration) · 1.15.2-pre (pick-and-place ArUco)
> **Branche active :** `feature/pick-and-place`
> **Repository :** https://github.com/ABMI-software/mycobot_320pi_R6A
> **Pi réelle :** `10.10.0.221` (pas `.223`/`.225` comme certains anciens docs)

---

## État actuel (9 juin 2026 — soir — calibration main-œil sur robot réel)

### Ce qui a été accompli aujourd'hui

- **Nœud `calibrate_hand_eye_node`** : implémenté et lancé sur robot réel.
  - Souscrit à `/camera/image_raw` (Orbbec, ~5 Hz) + `/joint_states`.
  - Détecte le marqueur ID 20 (3 cm, DICT_4X4_1000) via ArUco + solvePnP.
  - Balayage automatique (`a`) : génère 30 poses en perturbant j4/j5/j6 autour
    de la base, attend 3 s de stabilisation, capture si marqueur visible.
  - Solve Tsai (OpenCV hand-eye) + sauvegarde `hand_eye_calibration.yaml`.
- **Validation robot réel** : connexion confirmée à `10.10.0.221:5005`.
  - Angles lus : `[14.58, -136.05, 20.83, 32.43, -89.64, 0.26]°`.
  - Marqueur ID 20 détecté à `[0.001, -0.038, 0.510]` m (position stable).
  - Commande servo release opérationnelle : `ros2 topic pub --once /to_robot std_msgs/msg/String 'data: "stop"'`.
- **`aruco_localizer_node`** : mis à jour avec les vrais IDs et tailles mesurées
  (IDs 19/25/23/26, 25 mm) et chargement positions depuis `workspace_markers.yaml`.
- **`joint_sync.py`** : parsing d'angles refactorisé — accepte `ANGLES:`, `angles:`,
  `angles_ok:` ; ignore les réponses d'erreur `-1`.
- **Nodes caméra** : `orbbec_camera_publisher`, `camera_live_view`, `camera_web_view`
  ajoutés + enregistrés dans `setup.py`.
- **`calibrate_extrinsic_node`** : nœud d'étalonnage extrinsèque caméra (PnP 4 marqueurs sol).
- **`reach_target_aruco_node`** : nœud de déplacement vers cible ArUco.
- **`bridge_tour.py`** : IP par défaut `.225` → `.221` ; logs send/recv passés en `debug`.
- **Calibration sauvegardée** : `training/calibration/camera_extrinsic.yaml` + `workspace_markers.yaml`.

### Décisions prises

- Pi réelle confirmée à `10.10.0.221` (mettre à jour CLAUDE.md séparément).
- `aruco_detect_scale = 1.6` pas de callback live → redémarrer le nœud pour changer.
- Marqueur ID 20 (3 cm) à 51 cm détectable mais instable (~50 % des frames) :
  cause probable = éclairage rasant ou légère inclinaison. Pas bloquant pour le balayage.

### Prochaines actions

1. [ROUGE] Lancer le balayage auto (`a`) avec le marqueur stable face caméra — collecter ≥ 20 échantillons.
2. [ROUGE] Lancer `s` pour résoudre et sauvegarder `hand_eye_calibration.yaml`.
3. [JAUNE] Valider la calibration : envoyer une pose connue, comparer position prédite vs réelle.
4. [VERT] Commiter `scripts/real_robot_preflight.sh` (IP `.221`) sur `feature/teleoperation`.
5. [VERT] Mettre à jour `CLAUDE.md` : Pi IP `10.10.0.223` → `10.10.0.221`.

### Commande rapide de reprise

```bash
conda deactivate && source /opt/ros/jazzy/setup.bash && source ~/ros_jazzy/install/setup.bash
# Terminal 1 — bridge
ros2 launch mycobot_gateway pick_and_place_aruco_real.launch.py
# Terminal 2 — nœud hand-eye (log vers fichier pour surveillance)
ros2 run mycobot_gateway calibrate_hand_eye_node \
  --ros-args -p aruco_detect_scale:=2.5 -p marker_size:=0.03 -p marker_id:=20 \
  2>&1 | tee /tmp/handeye.log
# Surveiller
tail -f /tmp/handeye.log | grep -E "VISIBLE|hors champ|Capture|Balayage"
```

---

## Handoff pick-and-place (a lire en premier pour la prochaine session)

- Handoff detaille du 4 juin 2026 : [`docs/PICK_AND_PLACE_HANDOFF_2026-06-04.md`](docs/PICK_AND_PLACE_HANDOFF_2026-06-04.md)
- Handoff detaille du 3 juin 2026 : [`docs/PICK_AND_PLACE_HANDOFF_2026-06-03.md`](docs/PICK_AND_PLACE_HANDOFF_2026-06-03.md)
- Contient :
  - ce qui a ete implemente aujourd'hui (sim + reel),
  - l'etat exact de validation,
  - les commandes de reprise,
  - le plan de test onsite avec interfaces graphiques.

### Ce qui a été accompli

**Le maillon faible de la chaîne est identifié, et ce n'est pas le bras.**

Validation de l'extrinsèque par leave-one-out, sans recalibrer : on ajuste la
pose caméra sur une partie des marqueurs, on prédit un marqueur jamais vu.

| ajustement | redondance | erreur au point non vu |
|---|---|---|
| 4 centres | 2 ddl | inexploitable (le système s'effondre) |
| 16 coins | 26 ddl | **5,46 mm** en moyenne, 12,25 mm au pire |

Le fichier de calibration annonce `erreur_sol_rms_mm: 0.594` — c'est un
**résidu d'ajustement**, pas une justesse. La vraie erreur est **9× plus
grande**, et du même ordre que le biais de sens d'approche (5,9 mm).

Cause probable : les positions des marqueurs viennent d'un relevé au mètre
ruban dont `workspace_markers.yaml` borne l'erreur à ±5 mm. On ne peut pas être
plus juste que sa référence.

**Document de méthodologie** :
[`METHODOLOGIE_PRECISION.md`](training/calibration/METHODOLOGIE_PRECISION.md) —
ce que `FK(q_lu)` mesure, ISO 9283, les 7 types d'essai, quand une référence
externe est nécessaire.

### Décisions prises

- **Jamais d'ArUco sur la pince** : le montage n'est pas stable, l'hypothèse de
  transformation rigide constante tombe. Le hand-eye du 10/07 est abandonné
  (résidu 24,4 mm ; 20 poses sur 22 sous le seuil de 30 px du code).
- La répétabilité est donnée en **RP ISO 9283**, jamais en écart max.
- On ne recalibre pas : la validation évalue, elle n'écrase rien.

### Prochaines actions

1. [ROUGE] Re-relever les positions des 4 marqueurs de planche au pied à
   coulisse ou par ajustement conjoint des deux caméras (±0,3 mm comme déjà
   fait pour le 19). C'est ce qui plafonne toute la chaîne à ~5 mm.
2. [ROUGE] Passer l'extrinsèque de production aux **16 coins** au lieu des
   4 centres — 26 degrés de liberté de redondance au lieu de 2.
3. [JAUNE] Chiffrer la **précision globale en boucle fermée** (essai 7) :
   `P_vision`, `P_atteint`, correction, itérations, statut pince sur ~30
   tentatives. Aucune métrologie externe requise.
4. [JAUNE] Comparateur numérique (~60 €) pour transformer les bornes
   inférieures de répétabilité en vraies valeurs.
5. [VERT] Vérifier le tag de 100 mm au pied à coulisse.

### Commande rapide de reprise

```bash
cd /home/genji/Osama_ws/src/mycobot_R6A
python3 -c "import socket; s=socket.create_connection(('10.10.0.219',5005),timeout=8); \
s.sendall(b'{\"action\": \"get_angles\"}\n'); print(s.makefile().readline())"
# TOUJOURS exécuter avant ROS2
conda deactivate

source /opt/ros/jazzy/setup.bash
source ~/ros_jazzy/install/setup.bash
```

---

## État actuel (9 septembre 2026 — soir, test des 4 directions)
## État actuel (3 juin 2026 — nuit — pick-and-place Gazebo visual debug)

### Ce qui a été accompli (session de débogage visuel Gazebo)

- **Ouverture GUI Gazebo** : modifié `pick_and_place_aruco.launch.py` pour retirer le flag `-s` (server-only)
  et activer l'affichage graphique via `DISPLAY=:1`.
- **Marqueurs ArUco texturés** :
  - Généré 5 PNG ArUco DICT_4X4_1000 (IDs 0,1,2,3,10) via OpenCV, stockés dans
    `mycobot_description/worlds/textures/` et `materials/textures/`.
  - Remplacé les cubes colorés génériques dans `precision_benchmark.sdf` par des
    dalles 10×10 cm avec texture PBR (`albedo_map`) portant les vrais patterns ArUco.
  - Cube cible rouge conservé + face supérieure avec texture ArUco ID 10.
- **Correction tremblement HOME** :
  - `HOME_ANGLES` dans `pick_and_place_aruco_node.py` : `[0,0,0,0,0,0]` → `[0,-0.8,1.4,-0.8,0,0]` rad
    (position stable au-dessus du workspace, évite l'instabilité gravitationnelle).
  - URDF `mycobot_pro_320_pi_benchmark.urdf` : `initial_value` des joints 2/3/4 mis
    à jour pour correspondre, évitant le tremblement avant la première commande.
- **Correction suivi cube pendant transport** :
  - Ajout de `_gripper_base_world()` : calcule la position de `gripper_base` en frame
    monde via la chaîne FK complète + transform fixe `joint6output_to_gripper_base`.
  - `_do_grasp()` et SETTLING-carrying utilisent maintenant `gripper_base_world` au lieu
    de `ee_pos + 0.02` (le cube ne flotte plus au-dessus du bras).
  - **Limite connue** : l'IK ne contraint pas l'orientation ; la pince pointe latéralement
    (~5 cm en Y) à la position de saisie. Fix complet = IK avec contrainte d'orientation.
- CMakeLists.txt : `materials/` ajouté à l'install list.

### Décisions prises

- Textures ArUco stockées dans `worlds/textures/` (chemin relatif direct, sans `..`) :
  Gazebo Harmonic ne résout pas `../` dans les `albedo_map` PBR.
- `HOME_ANGLES` aligné avec `initial_value` URDF pour une initialisation stable.

### Prochaines actions

1. [ROUGE] IK avec contrainte d'orientation → pince pointe vers le bas au pick/place
2. [JAUNE] Imprimer marqueurs ArUco réels + test sur banc avec caméra
3. [VERT] `ros2 launch mycobot_gateway pick_and_place_aruco_real.launch.py`

### Commande rapide de reprise (sim avec GUI)

```bash
conda deactivate
source /opt/ros/jazzy/setup.bash && source ~/ros_jazzy/install/setup.bash
export DISPLAY=:1
ros2 launch mycobot_gateway pick_and_place_aruco.launch.py
```

---

## État actuel (3 juin 2026 — soir — pick-and-place Gazebo validé)

### Ce qui a été accompli aujourd'hui

- Scaffoldé l'orchestrateur FSM `pick_and_place_aruco_node.py` (10 segments,
  modes `sim` / `real`, IK numérique, interface `/aruco/object_pose` unifiée)
- Créé les deux launch files (`pick_and_place_aruco.launch.py` et `_real.launch.py`)
- Corrigé `KeyError: 'angles'` (FSM lisait le mauvais segment via index déjà incrémenté)
- **Cycle pick-and-place Gazebo complet validé** : home → approach_pick → grasp_pos
  → GRASP (gz set_pose) → lift → approach_place → place_pos → RELEASE → retreat
  → home_end → DONE, IK 0.0 mm d'erreur sur chaque waypoint

### Décisions prises

- Interface commune `gz_sim_localizer` (sim) / `aruco_localizer` (réel) → nœud
  orchestrateur identique en sim et sur robot
- `self._current_seg` stocké avant transition MOVING pour éviter off-by-one sur l'index

### Prochaines actions

1. [ROUGE] Imprimer marqueurs ArUco (4 workspace IDs 0-3, 50 mm + 1 objet ID 10, 40 mm)
2. [JAUNE] `bash scripts/real_robot_preflight.sh` + bridge Pi actif sur 10.10.0.223
3. [VERT] `ros2 launch mycobot_gateway pick_and_place_aruco_real.launch.py`

### Commande rapide de reprise

```bash
conda deactivate
source /opt/ros/jazzy/setup.bash && source ~/ros_jazzy/install/setup.bash

# Simulation (validation déjà passée)
ros2 launch mycobot_gateway pick_and_place_aruco.launch.py

# Robot réel (prérequis ci-dessus)
ros2 launch mycobot_gateway pick_and_place_aruco_real.launch.py
```

---

## État actuel (3 juin 2026 — pick-and-place ArUco scaffoldé)

### 🧭 Prochaine action prioritaire

**Valider le pick-and-place en Gazebo :** ✅ validé (voir entrée du soir)

**Ensuite — robot réel (prérequis) :**
1. Imprimer les 5 marqueurs ArUco (4 workspace IDs 0-3 + 1 objet ID 10)
2. `bash scripts/real_robot_preflight.sh`
3. `ssh er@10.10.0.223 'python3 bridge_pi_simple.py'`
4. `ros2 launch mycobot_gateway pick_and_place_aruco_real.launch.py`

---

## État actuel (28 avril 2026 — soir)

### Ce qui a été accompli

**Le test interrompu a été mené à son terme** : 4 directions × 10 retours,
40 approches, aucun échec, bras reparqué en pose d'observation.

| direction | RP ISO 9283 | états distincts | Z du barycentre |
|---|---|---|---|
| arrière | 0,000 mm | 1 | 42,655 |
| droite | 0,186 mm | 2 | 46,619 |
| avant | 0,794 mm | 4 | 44,400 |
| gauche | 0,838 mm | 3 | 42,992 |

**Trois conclusions du rapport ont dû être corrigées** :

1. « Le robot tient sa spécification » → **faux**. Trois séries sur six
   dépassent les ±0,5 mm une fois jugées en RP ISO 9283 et non en écart max.
2. « On mesure la répétabilité du relevé codeur, quantifié » → **faux**. Le
   plancher vaut 0,099 mm ; les dispersions sont 2 à 8× au-dessus.
3. « Dégradation presque entièrement verticale » → **surestimé**. L'étalement
   se répartit X 3,06 · Y 3,15 · Z 3,96 mm.

**Le résultat le plus solide de la campagne** reste le biais de sens
d'approche : 5,918 mm ici, 5,847 mm ce matin, 5,88 mm le 20/08 — trois
protocoles indépendants à 0,07 mm près.

### Décisions prises

- Retrait du test fixé à **40 mm** et non 50 : à 50 mm le départ « avant »
  plaçait le bras à J3 = −0,58°, résidu IK 0,611 mm. On aurait mesuré la
  singularité, pas le sens d'approche.
- La répétabilité est désormais toujours donnée en **RP ISO 9283**.
- Les séries *sous* la spec ne sont plus présentées comme une validation : la
  mesure étant une borne inférieure, seules les séries *au-dessus* informent.

### Prochaines actions

1. [ROUGE] Rejouer la prise du scotch outil incliné avec `ctx.classe_objet`
   correctement armé, pour voir si `Z_PRISE_PAR_CLASSE['scotch'][1] = 35,9`
   suffit ou doit descendre vers les ~8 mm qui saisissent réellement.
2. [JAUNE] Mesurer l'affaissement à **trois allonges** pour trancher si
   `d = L × θ` est prédictif (14,8 mm mesurés à 332 mm contre 13 mm modélisés
   à 390 mm).
3. [VERT] Reprendre la répétabilité avec un moyen de mesure **externe** si l'on
   veut réellement statuer sur les ±0,5 mm.

### Commande rapide de reprise

```bash
cd /home/genji/Osama_ws/src/mycobot_R6A
python3 -c "import json,socket; s=socket.create_connection(('10.10.0.219',5005),timeout=8); \
s.sendall(b'{\"action\": \"get_angles\"}\n'); print(s.makefile().readline())"
```

---

## État actuel (9 septembre 2026 — après-midi, campagne de précision)

### Ce qui a été accompli

**Campagne de précision menée et documentée** →
[`training/calibration/PRECISION_MYCOBOT_320PI.md`](training/calibration/PRECISION_MYCOBOT_320PI.md).
Elle corrige une erreur de catégorie qui circulait dans les supports : les
**±0,5 mm d'Elephant Robotics sont une *repeated positioning precision*** — une
répétabilité — et non une précision absolue. Comparer notre erreur 3D à ce
chiffre et conclure « hors spec ×2,18 » n'avait pas de sens.

**Le robot tient sa spécification** : répétabilité **0,306 mm** sur 10 retours
et **0,424 mm** sur 6, en approche unidirectionnelle par le haut. Sous les
±0,5 mm. Réserve à toujours citer : la position vient de `FK(angles relus)`,
donc **borne inférieure** — aveugle au jeu et à la souplesse en aval des
codeurs (indice : 10 essais ne donnent que 2 valeurs distinctes).

**Le sens d'approche est le vrai sujet** : 0,424 mm en unidirectionnel contre
**5,847 mm** en mélangeant 4 directions, soit **×21,4**, et presque tout sur Z
(σZ = 3,90 mm ; retours par le haut à ~48,5 mm, latéraux à ~41 mm pour la même
consigne). Reconfirme les 5,88 mm du 20/08, indépendamment.

**La vision n'a AUCUNE erreur d'échelle.** Le −3,25 % lu sur un ArUco de 50 mm
était un artefact : un tag de **100 mm** donne **+0,005 %**, et les trois
marqueurs de planche de 50 mm donnent −1,27 / −2,81 / −5,23 % **selon leur
obliquité**. Une vraie erreur d'échelle serait identique à toutes les tailles.
Le bloc « −2,6 % → 7,4 mm » doit être retiré des supports. Deux hypothèses ont
été essayées et écartées par la mesure : échelle de chaîne, et biais constant
de localisation des coins (il prédisait −1,55 % sur le 100 mm).

**Corrigé dans `pick_fsm.py`** : un commentaire comparait un résidu de
convergence aux ±0,5 mm constructeur. Remplacé par l'explication de la
distinction.

### Décisions prises

- **Ne pas citer la répétabilité sans sa réserve** (relevé aux codeurs).
- **Retirer le bloc échelle** des diapos ; le remplacer par la mesure au tag de
  100 mm si un chiffre est nécessaire.
- **Ne pas commiter les `.xlsx`** : aucun n'est suivi dans `training/calibration/`.

### Prochaines actions

1. [ROUGE] **Terminer le test 4 directions** (10 retours depuis devant,
   derrière, gauche, droite ; retrait uniforme 50 mm). Interrompu à 12 essais
   sur 40 — compter ~30 min, la stabilisation à chaque pose est lente.
   Script : `scratchpad/test_4directions.py`.
2. [JAUNE] **Mesurer l'affaissement à 3 portées.** Le modèle `d = L × θ` des
   diapos prédit un affaissement croissant avec l'allonge, or on mesure 14,8 mm
   à 332 mm quand le modèle donne 13 mm à 390 mm. Le modèle est indicatif, pas
   prédictif.
3. [JAUNE] Rejouer le cas *outil couché* de la prise du scotch avec la classe
   correctement armée (voir entrée précédente).
4. [VERT] Remonter l'éclairage vers 86 de luminance avant toute calibration
   visant le standard de 0,12 mm.

### Commande rapide de reprise

```bash
cd ~/Osama_ws/src/mycobot_R6A
python3 /tmp/.../scratchpad/test_4directions.py   # ~30 min, 40 approches
```

---

## État précédent (9 septembre 2026 — matin, tri complet)

### Ce qui a été accompli aujourd'hui

**Tri complet réussi sur le robot réel : 3 objets, 3 destinations.** Balle jaune
au centre du grand carton (largage à 2 mm du milieu), scotch bleu et scotch
blanc dans le petit carton. Cycles pilotés par `pick_fsm` en tête-à-tête avec le
robot, sans le tableau de bord. Vérifié à la SVPRO, planche vide en fin de
séance.

**La caméra avait bougé, et l'extrinsèque du 08/09 était périmée.** Sur les
pixels du jour elle reprojetait à **6,54 px** et laissait **14,1 mm** d'erreur au
sol (contre 0,022 px / 0,119 mm la veille) ; la position caméra avait bougé de
**9,9 mm et 1,63°**. Recalibration au protocole du 08/09 (60 trames, 4 centres
ArUco, SQPNP) : **14,220 → 0,594 mm**. Sans elle la pince visait 14,9 mm à côté
du centre de la balle, soit 45 % de son rayon. Ancienne version conservée en
`arducam_extrinsic_pick.avant_0909.yaml`. **Non commitée**, comme le reste des
extrinsèques.

**Le montage caméra ne bouge pas** — vérifié, contrairement à ma première
conclusion. Trois tests concordants : propagation Monte-Carlo du bruit pixel
mesuré (jitter prédit 1,57/2,29/0,83 mm contre 1,72/2,19/0,74 observé, rapport
≈ 1), moyennes par blocs sans excès, autocorrélation lag-1 ≈ 0. Le tremblement
de 2 à 3 mm est **entièrement** du bruit de détection, amplifié par un éclairage
faible (luminance 55 contre 86 de référence). L'exposition arducam est restée à
75, le réglage du registre.

**Shepard / IDW sur les 4 marqueurs : rien à corriger.** Les résidus aux coins
ne sont pas cohérents entre eux (+0,54 / −0,59 / −0,14 / +0,18 en X), donc
l'interpolation ne rend que **0,12 à 0,18 mm** — sous la dispersion de la
détection (σ 0,5 mm). L'erreur de 14 mm était un décalage **global**, pas une
déformation locale de la zone : un recalibrage global suffit.

**Le tag ArUco du carton fonctionne** (id 10 = grand, id 11 = petit, 30/30
trames, `DICT_4X4_50`, sans prétraitement). Il n'apparaissait pas sur les
premiers scans parce que le bras stationnait au-dessus du carton. Sa hauteur de
rebord reste non mesurable (12,8 px de côté contre 30 px requis — un tag de
30 mm à 1,16 m ne peut structurellement pas y arriver, il en faudrait ~70), mais
**l'identification, elle, est exacte** — et c'est tout ce qu'on lui demande.

**Un bug de fond trouvé dans `pick_fsm`** : le repli sur les hauteurs de prise
génériques était silencieux. Voir CHANGELOG. Corrigé par une trace ; les
constantes mesurées n'ont pas été touchées.

### Décisions prises

- **Ne pas modifier `Z_PRISE_PAR_CLASSE`.** La mesure ne montre pas que ces
  valeurs sont fausses, elle montre qu'elles n'ont jamais été utilisées. Les
  écraser sur une séance serait une régression probable contre des balayages
  documentés du 26/08.
- **Ne pas agrandir le tag du carton** : l'identification seule suffit à l'usage
  visé, la hauteur de rebord n'est pas nécessaire.
- **Ne pas rapprocher le petit carton** malgré 426 mm au point de largage :
  décision explicite de tenter tel quel. Les deux largages sont passés.

### Prochaines actions

1. **[ROUGE]** Rejouer le cas *outil couché* avec la classe correctement armée.
   Avec `scotch: (18.9, 35.9)` la cible devient 25,9 mm, alors que ce qui a
   réellement saisi est 8,3 mm. Si 25,9 ferme encore à vide, **là** on aura la
   mesure qui justifie de descendre 35,9.
2. **[ROUGE]** Ne plus laisser la FSM enchaîner ses trois essais internes de
   saisie sans surveillance : les 4 fermetures à vide du 09/09 ont déplacé le
   rouleau de 19 mm.
3. **[JAUNE]** Un client TCP résiduel (`/tmp/mycobot_centroid_grasp/run_staged.py`,
   lancé depuis 18 h) tient une connexion en `CLOSE-WAIT` sur le pont. Inoffensif
   tant que le pont répond, mais premier suspect s'il se fige.
4. **[JAUNE]** Remonter l'éclairage vers une luminance de 86 avant toute
   calibration visant le standard de 0,12 mm. À 55, on plafonne à 0,59 mm — assez
   pour saisir, pas pour la référence.
5. **[VERT]** Arbre de travail très chargé : 62 fichiers modifiés, 321 non
   suivis, dont ~90 Mo de poids YOLO et de dossiers `training/`. À trier.

### Commande rapide de reprise

```bash
# Le tableau de bord tourne en Python SYSTÈME — le .venv casse Qt en xcb
cd ~/Osama_ws/src/mycobot_R6A
env -u VIRTUAL_ENV MYCOBOT_PI=10.10.0.219 /usr/bin/python3 scripts/pick_dashboard.py
```

## État actuel (2 septembre 2026 — soir, la démo markerless est invalidée)

### Ce qui a été accompli

**Le résultat markerless de l'après-midi (27,9 mm / 1,62°) est faux, et on sait
pourquoi.** Le keypoint `base` de `vgg_montage0901_ft_e30` est une **constante
par montage** : (211,7 · 342,9) sur l'arducam les deux jours, (384,5 · 333,3)
sur la svpro les deux jours, (250,0 · 256,4) sur real_3cam — écarts-types 0,00
à 0,21. Décaler l'image de 30 px déplace `base`, `link1` et `link2` de **0 %**.
La svpro, réellement déplacée de ~30 px, est vue déplacée de **0,08 px**.

Ces trois keypoints pèsent 75 des 174 correspondances de l'ajustement arducam :
la pose retrouvée **restitue celle des données d'affinage**, elle ne la mesure
pas. Circulaire, et d'autant plus flatteuse (0,45 px de résidu) que c'est
circulaire.

### Décisions prises

- **Ne pas présenter la démo markerless comme validée.** Avec ce checkpoint,
  DREAM ne s'auto-calibre pas sur une caméra déplacée ; il n'a l'air de marcher
  que là où la caméra n'a pas bougé.
- Aucun autre checkpoint ne fait mieux (`vgg_synthetic_e25` : socle à 200 px du
  vrai ; `vgg_ultimate_v4_mix_ft_e30` : biais connu, 3/10 détections svpro).
- **La cause est le manque de diversité de points de vue à l'affinage**, pas
  l'architecture ni le nombre d'epochs.
- **La validation à 800 trames ne pouvait pas le détecter** : séparation en
  espace articulaire, point de vue unique.

### Prochaines actions

1. [ROUGE] Régénérer du synthétique à **poses de caméra randomisées** avec
   `TABLE_CLEARANCE = 0,05`, refaire le mix avec une part synthétique plus grosse.
2. [ROUGE] Capturer le montage réel depuis **4-5 positions de caméra**.
3. [JAUNE] Critère d'acceptation : tenir à l'écart un **point de vue**. Test
   unitaire : décaler l'image de N px, la détection doit suivre de N px.

### Commande rapide de reprise

```bash
source ~/ros_jazzy/venv_dream/bin/activate
python scripts/dream_extrinseque_markerless.py \
    --capture training/dream/captures/markerless_0902 --cameras arducam,svpro
```

## État actuel (2 septembre 2026 — après-midi, DREAM markerless démontré)
Branche active : **`feature/calibration-cam`**. Deux Arducams calibrées (intrinsèques mesurés). Plan validé :

- **Point 2 — Régénérer les GT** du dataset `/tmp/dream_data/real_cam0/` avec les K mesurés au lieu des `fx=fy=610` codés en dur. Les fichiers JSON NDDS contiennent les `projected_location` calculées avec la mauvaise matrice. À recalculer avec FK + nouveaux `K`. Voir [`training/dream/convert_to_ndds.py`](training/dream/convert_to_ndds.py).
- **Point 3 — Ré-évaluer DREAM** sur le dataset GT-corrigé. Si la détection link4-6 monte significativement, l'écart `fx=610` était la cause majeure. Sinon → collecte v2.
- **Différé** — Calibration Astra. Logistique trop fragile aujourd'hui. À refaire en session dédiée avec board fixé au mur + Astra sur trépied.

### Ce qui a été accompli aujourd'hui (28/04 soir)

#### 1. Tooling de calibration intrinsèque

Branche `feature/calibration-cam` créée. Sous [`training/calibration/`](training/calibration/) :

- `calibrate_camera.py` — calibrateur ChArUco (UVC ou OpenNI) avec gating qualité (markers + sharpness + coverage grid + diversité temporelle), rejet d'outliers per-view-error, **auto-save** quand target atteint, **save-on-quit** fallback ≥ 12 vues, support `--source v4l2` (Arducam) et `--source astra` (via wrapper OpenNI). CLAHE optionnel (`--clahe`).
- `generate_board.py` — génère un PNG ChArUco à imprimer aux dimensions exactes (DPI configurable).
- `probe_charuco.py` — probe diagnostique single-frame (a servi à débusquer 2 régressions cv2 4.6 : `DetectorParameters()` et `CharucoBoard((sx,sy),...)` segfault — fix par fallback legacy `_create()`).
- `probe_astra.py` — probe spécifique Astra (4 modes : raw, CLAHE, swap-RB, swap-RB+CLAHE) sur 15 s.

#### 2. Calibrations mesurées

| Caméra | Vues | RMS px | fx | fy | cx | cy | Note |
|--------|------|--------|----|----|----|----|------|
| **cam_0** | 18 | **0.67** | 525.67 | 529.70 | 317.73 | 226.00 | — |
| **cam_3** | 21 | **0.68** | 496.31 | 494.14 | 313.37 | 248.01 | premier essai cy=42 archivé en `cam_3.bad.*` |

Outputs : `training/calibration/cam_{0,3}.{npz,meta.json,snapshot.png}`.

#### 3. Comparaison avec le dataset DREAM — **finding majeur**

| Param | Dataset existant | cam_0 mesuré | cam_3 mesuré | Écart |
|-------|------------------|--------------|---------------|-------|
| fx | 610 | 525.67 | 496.31 | **−13.8 % (cam_0)** |
| fy | 610 | 529.70 | 494.14 | **−13.2 %** |
| cx | 320 | 317.73 | 313.37 | −0.7 % |
| cy | 240 | 226.00 | 248.01 | **−5.8 %** |

**Implication** : les `projected_location` GT du dataset `real_cam0` ont été calculées avec un `fx=610` qui ne correspond à AUCUNE caméra physique. Pour un point 3D à distance D, le pixel projeté est **faux d'un facteur ~14 %**. Cette erreur croît avec la distance au centre image → cohérent avec les link4-6 (loin du centre quand le bras est étendu) à 3-36 % de détection en 1.12.0. Le réseau a entraîné sur des **GT erronés** sur les distal — il ne peut pas converger sur les bonnes positions.

**Probablement la cause majeure** du gap distal. Si la régénération GT débloque ça, pas besoin de capturer un nouveau dataset.

#### 4. Calibration Astra — différée

Tentatives multiples sans succès :
- 640×480 RGB888 standard : 5-6 markers détectés sur 27 → trop peu pour `interpolateCornersCharuco`
- 1280×720 RGB888 @30 fps : USB 2.0 saturé (663 Mbps > 480 disponibles) → image corrompue (rayures multicolores)
- 1280×720 RGB888 @15 fps : refusé par le firmware Astra (seulement @30 fps listé pour cette résolution)
- 1280×720 GRAY8 @30 fps : démarre, mais grabber freeze sans frames après quelques secondes
- `findChessboardCorners` + `findChessboardCornersSB` : 0 corners (capteur Astra trop "soft" pour le damier ou board hors champ pendant que l'utilisateur tape au clavier)

Custom HD grabber compilé dans `/tmp/oni_grabber_hd.cpp` (non committed). À reprendre avec setup physique stable (board mural fixe, Astra sur trépied).

### Prochaines actions

1. **🔴 Régénérer les GT** du dataset `real_cam0` avec K cam_0 mesurés. Recalculer `projected_location` via FK + `cv2.projectPoints(..., K, dist)`.
2. **🔴 Ré-évaluer DREAM** sur GT-corrigé avec checkpoint e50. Comparer link4-6 detection.
3. **🟡 Si gap subsiste** : retrain mixte v2 sur dataset corrigé (×5 oversample + 8K synth).
4. **🟢 Plus tard** : calibration Astra avec setup stable.

---

## État précédent (28 avril 2026 — après-midi)

### 🧭 Reprise pour la prochaine session — lire en premier

Test cheap d'ajout de cam3 dans le mix terminé. Le retrain v2 (`vgg_mixed_v2_cam03`, 25 epochs sur 18K = 6K cam0 ×3 + 6K cam3 ×3 + 6K synth) a délivré son signal :

- ✅ **cam3 a appris** (link1/2 passent de 1.6 % à 100 % détection avec 2.75 px médiane)
- ⚠️ **cam0 a régressé** (47.3 % → 40.2 %, distal effondrés)
- 🟰 **Bilan net** : on échange perf cam0 contre perf cam3 sans gain global

**Conclusion** : les images cam3 contiennent l'info utile, mais les **extrinsèques approximatives** (`xyz=(0, 0.5, 0.3)`, `rpy=(0, 0.2, -π/2)`) sont effectivement load-bearing — elles introduisent du bruit GT qui dégrade les distal partout.

**Décision actée** : passer en chemin (A) propre = **calibrer cam3** (chessboard OpenCV pour intrinsèques + extrinsèques mesurées physiquement ou par PnP sur le checkpoint v1) **avant** le retrain v3.

En parallèle, l'option 2 d'origine (collecte de poses bras étendu sur cam0) reste valide mais devient secondaire — la valeur marginale de plus de cam0 est moindre qu'une 2ᵉ caméra exploitable.

Avant de calibrer, plan v3 détaillé dans CHANGELOG 1.13.0 § "Décision pour la prochaine session".

Commande rapide pour reproduire l'éval (résultats attendus dans le tableau ci-dessous) :
```bash
source ~/ros_jazzy/venv_dream/bin/activate
# (a) strict réel
python training/dream/evaluate_dream.py \
  --weights training/checkpoints_dream/vgg_mixed_real_synth/best_network.pth \
  --data /tmp/dream_data/real_cam0 --split all
# (b) strict synth val
python training/dream/evaluate_dream.py \
  --weights training/checkpoints_dream/vgg_mixed_real_synth/best_network.pth \
  --data /tmp/dream_data/synthetic --split val --max-samples 1000
# (c) relaxed réel
python training/dream/evaluate_dream_relaxed.py \
  --weights training/checkpoints_dream/vgg_mixed_real_synth/best_network.pth \
  --data /tmp/dream_data/real_cam0 --split all \
  --peak-thresh 0.001 --next-best-score 0.05
```

### Ce qui a été accompli aujourd'hui (28/04/2026 — après-midi)

#### 1. Test cheap : ajout cam3 dans le mix sans calibration

- Génération `/tmp/dream_data/real_cam3` (2000 frames NDDS, extrinsèques approximatives existantes).
- **Eval croisée préalable** du checkpoint v1 sur cam3 : 25.1 % détection, OVERALL **237 px** d'erreur — confirme que le modèle n'a aucune cross-view generalization.
- Build `mixed_v2_cam03` (18K = 6K cam0 ×3 + 6K cam3 ×3 + 6K synth, symlinks).
- Retrain DREAM natif 25 epochs (2h35 sur RTX 4000 Ada). Val loss 0.000356 (vs v1 e25 0.000334 — légèrement plus haute, cohérent avec annotations cam3 bruitées).
- 3 évals finales :

| Eval | v1 e50 | **v2 e25** | Δ |
|------|--------|------------|---|
| cam0 strict | 47.3 % / 2.78 px | **40.2 %** / 2.77 px | -7.1 pts ⚠️ |
| cam3 strict | 25.1 % / 237 px | **35.1 %** / 2.75 px (proximaux) | +10 pts, erreur ÷22 ✅ |
| synth val | 91.9 % / 2.72 px | **93.1 %** / 2.93 px | +1.2 pts ✅ |

#### 2. Verdict du test cheap

- ✅ Le modèle apprend cam3 (link1/2 à 100 % @ 2.75 px) — **les images cam3 contiennent l'info utile**.
- ⚠️ Mais cam0 régresse de 7 pts sur les distal (link3 -16.8, link4 -32.6, link5/link6 effondrés). Les extrinsèques cam3 approximatives propagent du bruit qui dégrade les distal partout.
- 🟰 **Pas de gain net** : trade-off perf cam0 ↔ perf cam3. La calibration propre devient nécessaire avant le retrain v3.

### Ce qui a été accompli ce matin (28/04/2026 — matin)

#### 1. Dépendances `venv_dream` complétées

- `pandas 3.0.2` ajouté (manquant pour `evaluate_dream.py`). Le reste (cv2, ruamel.yaml, tqdm, albumentations, torch+cu124, PyYAML, typeguard, PIL) déjà en place — vérifié au démarrage.

#### 2. DREAM — évaluation finale (3 passes) du checkpoint mixte e50

| Eval | Dataset | Split | Frames | Det rate | OVERALL méd. | base / link6 det% | link6 médiane |
|------|---------|-------|--------|----------|--------------|--------------------|----------------|
| **(a) strict** | `real_cam0` | all | 500/2000 | **47.3 %** | 2.78 px | 0 % / 3.0 % | 61.6 px |
| **(b) strict** | `synthetic` | val | 1000/4000 | **91.9 %** | 2.72 px | 99.9 % / 73.2 % | 18.59 px |
| **(c) relaxed** (peak=0.001) | `real_cam0` | all | 500/2000 | **48.0 %** | 2.78 px | 28 % (mais 328 px !) / 8.6 % | 170.7 px |

Logs : `/tmp/eval_a_real_strict.log`, `/tmp/eval_b_synth_val.log`, `/tmp/eval_c_real_relaxed.log`.

#### 3. Comparaison synth-only ↔ mixte

| Métrique | `vgg_weighted_50k_e50` (synth-only) | **`vgg_mixed_real_synth_e50`** | Δ |
|----------|--------------------------------------|--------------------------------|---|
| Détection synth val | 98.3 % | 91.9 % | -6.4 pts (régression contrôlée) |
| Détection réel all | 26.0 % | **47.3 %** | **+21.3 pts** |
| link6 sur réel (det / méd.) | 5.6 % @ 395 px | 3.0 % @ 61.6 px | détection ≈ identique, **erreur ÷6** |

#### 4. Verdict

- **Le mix-training a fonctionné** : +21 pts sur réel sans détruire le synth. Le modèle a appris des features réelles, pas écrasé celles de la simulation.
- **Le relaxed thresholding ne débloque rien** : +0.7 pt mais médianes catastrophiques (base 328 px, link6 170 px). Confirmation définitive — les peaks low-conf sont du bruit, pas des bonnes prédictions cachées par un filtre trop strict.
- **Bottleneck identifié** : *distal keypoints (link4–link6)*. Sur synth val déjà link6 n'est qu'à 73.2 %. Sur réel ça s'effondre à 3 %. Le modèle peine partout sur les distal mais c'est dramatique sur réel.
- Conclusion = ce qui était prescrit en 1.11.0 : enrichir le réel avec poses bras étendu.

### Ce qui a été accompli avant (récap)

#### 23/04/2026 — soir

> ⚠️ **Section historique conservée pour traçabilité.** Le diagnostic DREAM décrit ci-dessous est complété par les 3 évals du 28/04 (au-dessus).

### Ce qui a été accompli aujourd'hui (23/04/2026)

### Ce qui a été accompli

**La démonstration markerless est faite, sur l'arducam : 27,9 mm et 1,62°.**
Le robot sert de mire (FK des encodeurs en 3D, DREAM en 2D, PnP empilé sur
25 poses), aucun ArUco n'entre dans le calcul — ils ne servent que de juge.
Résidu 0,95 px, détection 7,0/7 de moyenne, 24 poses sur 25 à 7/7. Le résultat
ne dépend pas du choix des keypoints : en n'ajustant que sur link3→link6 on
retombe à 25,4 mm / 1,21°. Écrit dans
`training/calibration/arducam_extrinsic_markerless.yaml`.

**Pourquoi plusieurs poses.** Sur une seule configuration du bras les 7
keypoints sont quasi coplanaires et la rotation admet plusieurs branches qui
reprojettent aussi bien — 27 à 30° d'erreur mesurés en juillet. Le volume
balayé par une vingtaine de configurations lève l'ambiguïté.

**La SVPRO échoue (54,9 mm / 7,16°), et la cause est mesurée : elle a bougé
d'environ 30 px et 2,9° depuis l'affinage du 01/09.** Trois mesures
indépendantes du réseau, avec l'arducam en témoin :

| Mesure | SVPRO | Arducam (témoin) |
|---|---|---|
| Coins ArUco 01/09 → 02/09 | 24 à 37 px | 0,4 à 1,2 px |
| 467 appariements ORB, toutes couronnes | 30 à 43 px, centre optique compris | 1,0 à 1,2 px |
| Similitude ajustée | échelle 0,98 · rotation +2,90° | 1,0007 · −0,16° |
| Corrélation du patch socle | (+30, +9) px, corrélation 0,94 | — |

Un déplacement uniforme à **tous** les rayons, centre optique inclus, signe un
mouvement rigide de la caméra — une respiration de mise au point serait nulle
au centre. Ceci **valide** l'extrinsèque à 4 marqueurs du 02/09 : c'est elle
qui décrit la caméra d'aujourd'hui.

**Ce que le réseau fait alors.** DREAM place le socle SVPRO à (384,5 · 333,3),
le **même pixel** les deux jours à 0,01 px près, alors que le socle a réellement
bougé de (+30, +9) px. Il reproduit le cadrage sur lequel il a été affiné au
lieu de suivre l'image. L'écart DREAM ↔ marqueurs d'aujourd'hui, (+28,1 · +6,9)
px, vaut exactement ce déplacement.

### Décisions prises

- **Réponse à « DREAM calibre tout seul même si je déplace la caméra » : oui
  pour la pose, non hors domaine d'entraînement.** Il retrouve la caméra sans
  marqueur à 28 mm près, mais seulement pour un point de vue déjà vu. C'est le
  même mode d'échec hors-domaine que le biais de 52 px de l'arducam, et le même
  levier : réaffiner en incluant le nouveau cadrage.
- **La branche SVPRO du dashboard multicam n'est pas fiable** avec
  `vgg_montage0901_ft_e30` tant que la caméra reste où elle est. L'arducam l'est.
- `scripts/capture_markerless.py` n'introduit **aucune** nouvelle règle de
  sécurité : il importe telles quelles celles de `capture_trajectoires.py`, qui
  n'est pas modifié. Il ajoute en revanche un contrôle de **trajet** — `pose_sure`
  protège une pose immobile, pas le chemin qui y mène ; 3 segments sur 24
  passaient sous la garde avant ce contrôle.
- Visibilité exigée sur **les deux** caméras, pas seulement l'arducam.

### Prochaines actions

1. [ROUGE] Décider du sort de la SVPRO : la refixer et refaire l'extrinsèque à
   chaque déplacement, ou la réintégrer dans un prochain fine-tune pour que la
   markerless y marche aussi.
2. [JAUNE] Rejouer le dashboard multicam avec `model_name:=vgg_montage0901_ft_e30`
   et constater la dégradation SVPRO annoncée.
3. [VERT] Régénérer `docs/METHODOLOGIE_CAPTURE_FINETUNE.docx` (local, jamais commité).

### Commande rapide de reprise

```bash
source ~/ros_jazzy/venv_dream/bin/activate
python scripts/capture_markerless.py --simuler          # plan, sans bouger le bras
python scripts/dream_extrinseque_markerless.py \
    --capture training/dream/captures/markerless_0902 --cameras arducam
```

## État actuel (2 septembre 2026 — matin, le biais DREAM est corrigé)

### Ce qui a été accompli

**Le biais DREAM de 52 px est résolu.** Fine-tune `vgg_montage0901_ft_e30`
(30 epochs, 6 h 43, meilleure epoch 29), évalué sur 800 trames tenues à l'écart :
**53,82 px → 1,81 px** de médiane, détection **54,8 % → 100 %** sur les 7
keypoints, 0,3 % → 99,9 % sous 10 px. **Sans régression** : `real_3cam` reste à
2,32 px de médiane, au centième près.

**La cause est établie et écarte l'autre hypothèse.** Ce n'était pas un montage
de caméra différent : c'était de l'**extrapolation hors domaine**.
`synthetic_data_collector_v3.py:505` impose `TABLE_CLEARANCE = 0.13` m, le pick
travaille entre 72,5 et 114,5 mm — 100 % des poses réelles étaient rejetées à la
génération. D'où le mur sur J2 à −103,5° dans `synthetic_50k`, que le filtre
rejoué hors ligne reproduit exactement (±103,6°).

**La SVPRO est réparée sur deux plans.** Focus : rien dans le dépôt ne le fixait
(`pick_dashboard.py` ne mentionne jamais le mot, `camera_registry.py` déclare
`manual_focus=-1` sans que personne ne le lise), et le défaut du capteur est
l'autofocus continu — d'où `svpro_verrou_focus.sh`, à rejouer après chaque
rebranchement, **et après** l'ouverture du flux. Extrinsèque : refaite sur les
16 coins des 4 marqueurs (le 25 était devenu décodable), validation en laissant
un marqueur dehors 2,1-3,3 px contre 3,3-11,4 px à 3 marqueurs.

### Décisions prises

- **DREAM sert au markerless**, les 4 ArUco ne sont que le juge indépendant.
  La hauteur du bras n'est donc pas une exigence en soi — ce qui compte est que
  DREAM détecte bien. Le fine-tune l'assure désormais dans la zone du pick.
- **La régénération synthétique à garde basse n'est plus nécessaire.** Le
  collecteur (`synthetic_data_collector_v3_garde_basse.py`) est écrit et
  compilé, gardé au cas où.
- Le test tenu à l'écart se découpe en **bloc contigu de 400 poses**, pas 150 :
  la trajectoire repasse sur ses pas et à 150 un cinquième du test avait sa
  jumelle dans le train.

### Prochaines actions

1. **[ROUGE] J5 et J6 ne répondent plus** aux commandes, `power_on` compris
   (J6 : 0,0° de déplacement pour +20° commandés). J5 est à 91° et J6 à −170°,
   très hors de leur plage de travail (J5 ∈ [−41, +23], J6 ∈ [−10, +92]), donc
   la pince pointe à l'horizontale au lieu de 7-12° de la verticale. Le pont
   n'expose que `power_on` / `power_off` — reprise servo par servo impossible.
   Vérification physique puis cycle d'alimentation.
2. **[JAUNE] Démo markerless** : `capture_poses_hautes.py` est prêt (130 poses
   autour de 3 poses validées, pince vers le bas, bras 143-162 mm), bloqué sur
   le poignet. Puis `self_calibrate_arducam.py --compare-extrinsic` contre
   `svpro_extrinsic_4marqueurs.yaml`, référence du jour, même session.
3. **[VERT] Rejouer `fk_vs_dream_series.py --balayage`** avec le nouveau
   checkpoint pour confirmer en direct, sur le robot, les 1,81 px hors ligne.

### Commande rapide de reprise

```bash
bash scripts/svpro_verrou_focus.sh          # apres tout rebranchement
source ~/ros_jazzy/venv_dream/bin/activate
cd training/dream && python3 evaluate_dream.py \
  -w checkpoints_dream/vgg_montage0901_ft_e30/best_network.pth \
  -d dream_data/mix_montage0901_test --split all -n 800
```

---

## État actuel (1er septembre 2026 — soir, verdict sur DREAM au pick)

### Le résultat

**Le biais DREAM n'est corrigeable par aucune transformation 2D globale.**
75 correspondances / 13 poses : translation 52 mm, similitude 42 mm, affine
complète **36 mm**. Le décalage n'est pas constant (`dx` suit J1 : +8 px à
J1=0° → +53 px à J1=60°). Dispersion par pose 20-24 px ⇒ même systématique
entièrement retiré, le bruit propre de DREAM vaut **~40 mm**.

Échelle ajustée **0,845** : DREAM voit le robot 15 % plus petit. Cohérent avec
un affinage sur un autre montage (`real_3cam`).

**La fusion 2 caméras ne sauve pas** : SVPRO 3/7 détectés, 117-207 px d'erreur
contre 52-98 px pour l'arducam. Le seuil de fusion étant à 15 px, elle recevrait
un poids nul et la fusion retomberait sur « MONO via arducam ». C'est de la
robustesse, pas de la correction de biais.

### Décision à prendre

**En l'état DREAM n'est pas utilisable pour le pick sur ce banc** (~40 mm).
Deux voies :
1. Réaffiner le réseau sur CE montage d'arducam (la seule qui rende le
   markerless viable).
2. Acter que l'extrinsèque marqueurs reste la référence du pick, et cantonner
   DREAM à la validation d'angles du dashboard.

### Prochaines actions

1. [ROUGE] Trancher entre 1 et 2 ci-dessus. Si 1 : capture d'un jeu réel sur le
   montage actuel, puis mix-fine-tune comme `vgg_ultimate_v4_mix_ft_e30`.
2. [JAUNE] Poses de travail : garder le bras dans x ∈ [80, 560]. J1 ≈ 42° donne
   7/7, J1 ≈ 88° donne 1/7. `--balayage` écarte les poses aveugles avant de
   bouger.
3. [VERT] Corriger `convert_to_ndds.py:102` (`arducam → cam_0`, or c'est `cam_3`).

### Commande rapide de reprise

```bash
source ~/ros_jazzy/venv_dream/bin/activate
ln -sfn /home/genji/DREAM /tmp/DREAM
python3 scripts/fk_vs_dream_diagnostic.py       # pose courante, bras immobile
python3 scripts/fk_vs_dream_series.py --balayage # LE BRAS BOUGE
```

---

## État actuel (1er septembre 2026 — le biais DREAM est chiffré)

### Ce qui a été accompli

Le bras a été bougé sur les poses de travail, FK et extrinsèques déjà validées
la veille. **Le biais DREAM est mesuré : décalage systématique de ~52 px**,
soit ~11 cm sur la planche. Une translation `(+31,6, −41,2)` fait tomber le RMS
de 56,5 à 22,0 px ; échelle et rotation n'apportent que 4,7 px de plus.

**Cause la plus probable** : affinage sur `real_3cam`, où l'arducam était sur un
autre montage (`convert_to_ndds.py:87-92`) → a priori de point de vue appris.
Explique aussi la caméra placée ~1 m à côté par la self-cal : le PnP absorbe le
décalage uniforme en une translation.

**Fenêtre réseau** : `shrink-and-crop` 640×480 → 400×400 ne garde que
**x ∈ [80, 560]**. Bras à gauche (J1 ≈ 88°) → bride hors champ → 1/7.

### Hypothèses testées et ÉCARTÉES

| hypothèse | mesure | verdict |
|---|---|---|
| erreur de FK | vert collé au bras, 2 caméras, 2 poses | écartée (31/08) |
| exposition arducam | balayage 20→300 : 0 à 4/7, aucun optimum | écartée |
| recadrage réseau | 7/7 keypoints dans la fenêtre, décalage 51,2 px quand même | écartée |
| décalage en repère lien | l'écart ne tourne pas avec J1 (12°→58°) | écartée |

Alternative **non exclue** : décalage constant en XY monde — indiscernable d'un
décalage image sous caméra zénithale. La SVPRO trancherait mais ne détecte que
0-3/7.

### Prochaines actions

1. [ROUGE] Décider : réentraîner/affiner sur le montage actuel, ou acter que
   l'extrinsèque marqueurs reste la référence pour le pick. **En l'état, la
   self-calibration markerless n'est pas utilisable en production** — 11 cm.
2. [JAUNE] Poses de travail : garder le bras dans x ∈ [80, 560]. J1 ≈ 42° donne
   7/7, J1 ≈ 88° donne 1/7.
3. [VERT] Corriger `convert_to_ndds.py:102` (`arducam → cam_0`, or c'est `cam_3`).

### Commande rapide de reprise
| Session | Tâche | Statut |
|---------|-------|--------|
| 26/03/2026 | Bridge TCP Tour ↔ Pi, GUI, RViz | ✅ |
| 31/03/2026 | Simulation Gazebo Harmonic 4 caméras | ✅ |
| 31/03/2026 | Collecte 5000 poses synthétiques × 4 vues (20K images) | ✅ |
| 31/03/2026 | Domain randomization (éclairage, matériaux) | ✅ |
| 31/03/2026 | Training multi-view ResNet50 → 12.97° MAE | ✅ |
| 01/04/2026 | Camera server Pi (cam0+cam3, TCP:5006) | ✅ |
| 02/04/2026 | Capture 2000 poses réelles (0 collisions) | ✅ |
| 02/04/2026 | FK safety capture (protection table+câbles) | ✅ |
| 02/04/2026 | Training régression directe sur données réelles | ❌ Bloqué à 32.76° baseline |
| 02/04/2026 | Diagnostic : corrélation pose/pixel = 0.004 | ✅ Cause identifiée |
| 03/04/2026 | Intégration DREAM (NVlabs) + FK 7 keypoints | ✅ |
| 03/04/2026 | Conversion 20K frames NDDS | ✅ |
| 03/04/2026 | Training VGG-base (25 époques) | ✅ val=0.000438 |
| 03/04/2026 | Training VGG-aug (25 époques) | ✅ val=0.000667 |
| 03/04/2026 | Évaluation synthétique : 97% détection, 3.1px | ✅ |
| 03/04/2026 | Test sim-to-real : ~26% détection | ⚠️ Domain gap |
| 15/04/2026 | Intégration gripper adaptatif (pro_adaptive_gripper) | ✅ |
| 15/04/2026 | Correction mesh link6 → link6_2022.dae | ✅ |
| 15/04/2026 | Limites articulaires corrigées (URDF officiel) | ✅ |
| 15/04/2026 | Anti-collision FK dans collecteur (rejet ~35% poses) | ✅ |
| 15/04/2026 | Training VGG 50K synth (98.3% det synth, 13.2% réel) | ✅ |
| 15/04/2026 | Fine-tune custom v1 (σ=4, 0% det) | ❌ Bug sigma |
| 16/04/2026 | Fine-tune custom v2 (σ=2, 0% det) | ❌ Belief maps effondrées |
| 16/04/2026 | Script merge_and_convert.py | ✅ |
| 16/04/2026 | Script train_pipeline.sh + monitor_collection.sh | ✅ |
| 16/04/2026 | Monde Gazebo v2 (randomized_v2.sdf — 6 lights, 12 objets) | ✅ |
| 16/04/2026 | Collecte 7500 poses × 4 vues (30K images) synth v2 | 🔄 À vérifier |
| 16/04/2026 | Training mixte natif (18K frames) — epoch 1: val=0.000474 | ✅ Terminé |
| 23/04/2026 | **Pick-and-place multi-objets par couleur** (4 objets → 4 bacs) | ✅ End-to-end vérifié |
| 23/04/2026 | `color_object_detector` (HSV + back-projection top camera) | ✅ 4/4 couleurs détectées |
| 23/04/2026 | `sorting_orchestrator` (boucle sur détections, gz `set_pose` carry) | ✅ Cycle complet ~95 s |
| 23/04/2026 | URDF caméras reshapées (corps + objectif + LED, plus de cubes 3 cm colorés) | ✅ |
| 28/04/2026 | Install `pandas` dans `venv_dream` | ✅ |
| 28/04/2026 | DREAM eval (a) strict réel — 47.3 % det confirmé | ✅ Baseline 1.11.0 reproduit |
| 28/04/2026 | DREAM eval (b) strict synth val — 91.9 % det | ✅ Régression contrôlée vs synth-only |
| 28/04/2026 | DREAM eval (c) relaxed réel (peak=0.001) — 48.0 % | ❌ Médianes explosées, hypothèse réfutée |
| 28/04/2026 | Verdict diagnostic complet : distal keypoints = bottleneck | ✅ Cf. CHANGELOG 1.12.0 |
| 28/04/2026 (PM) | Convert cam3 → NDDS (extrinsèques approximatives) | ✅ 2000 frames |
| 28/04/2026 (PM) | Eval croisée v1 sur cam3 : 25.1 % / 237 px d'erreur | ✅ Confirme zéro cross-view generalization |
| 28/04/2026 (PM) | Build `mixed_v2_cam03` (18K) + retrain 25 epochs | ✅ 2h35, val=0.000356 |
| 28/04/2026 (PM) | Eval v2 : cam0 -7.1 pts, cam3 +10 pts, synth +1.2 pts | 🟰 Trade-off, calibration cam3 nécessaire |

```bash
source ~/ros_jazzy/venv_dream/bin/activate
ln -sfn /home/genji/DREAM /tmp/DREAM
python3 scripts/fk_vs_dream_diagnostic.py     # pose courante, bras immobile
python3 scripts/fk_vs_dream_series.py --n 4   # LE BRAS BOUGE
```

---

## État actuel (31 août 2026 — nuit, FK validée contre DREAM)

### Ce qui a été accompli

**La question « FK fausse ou DREAM biaisé ? » est tranchée : c'est DREAM.**
`scripts/fk_vs_dream_diagnostic.py` projette le squelette FK à travers les
extrinsèques **marqueurs** (indépendantes de DREAM) sur les deux caméras et le
compare aux détections. Le vert épouse le bras dans les deux vues → FK et
extrinsèques validées. Figure : `docs/fk_vs_dream.png`.

| caméra | extrinsèque | détectés | écart médian FK↔DREAM | `base` (point fixe) |
|---|---|---|---|---|
| arducam | `arducam_extrinsic_pick` (20/08) | 3/7 | 73 px | 57 px |
| svpro | `svpro_extrinsic_servo` (24/08) | 2/7 | 132 px | 62 px |

Le `base` est le juge de paix : sa projection ne dépend d'aucun angle.

### Décisions prises

- **Aucun marqueur ajouté sur le robot.** Un tag sur la bride aurait départagé
  FK et DREAM, mais contredisait l'objectif markerless — et s'est avéré inutile :
  les extrinsèques marqueurs déjà calculées suffisent comme référence extérieure.
- **`arducam_extrinsic_dream_v4.yaml` est écarté** (mauvais K `cam_0`, montage
  différent). Son désaccord de 1 m n'est plus une question ouverte.
- Le diagnostic ne bouge **jamais** le bras.

### Prochaines actions

1. [ROUGE] Refaire le tableau sur des **poses favorables** (bras au-dessus de la
   planche, outil incliné vers le bas comme aux points de travail). **Le bras
   bougera** : dégager la zone, `bash scripts/real_robot_preflight.sh` d'abord.
   C'est là que le vrai biais DREAM devient mesurable.
2. [JAUNE] Corriger `convert_to_ndds.py:102` (`arducam → cam_0`) ou documenter
   qu'il vise l'ancien montage, pour que les scripts d'entraînement ne
   retombent pas dans le piège.
3. [VERT] Décider quoi faire de `link1`/`link2` confondus dans le schéma à 7
   keypoints.

### Commande rapide de reprise

```bash
source ~/ros_jazzy/venv_dream/bin/activate
ln -sfn /home/genji/DREAM /tmp/DREAM          # /tmp est vidé au redémarrage
python3 scripts/fk_vs_dream_diagnostic.py     # bras immobile, capture live
# rejouer hors ligne, robot éteint :
python3 scripts/fk_vs_dream_diagnostic.py --brut \
    --angles 82.7,-122.6,88.76,-61.08,10.89,6.5
```

---

## État actuel (31 août 2026 — soir, self-calibration markerless)

### Ce qui a été accompli

**`scripts/pick_and_place_live_dashboard.py`** — le tableau de bord de pick avec
une extrinsèque **refaite au lancement, sans marqueur** (robot comme mire :
FK des encodeurs ↔ keypoints DREAM). Il importe `pick_dashboard` et remplace
`Vision` à l'exécution ; **`pick_dashboard.py` n'est jamais modifié**.

**Bibliothèque DREAM restaurée** dans `/home/genji/DREAM` avec `/tmp/DREAM` en
lien symbolique. Elle avait disparu — `/tmp` est vidé au redémarrage, et 10
scripts codent ce chemin en dur. Après un reboot : `ln -sfn /home/genji/DREAM /tmp/DREAM`.

### Trois causes de mauvaise détection, isolées et mesurées

| cause | effet | correction |
|---|---|---|
| tampon V4L2 non vidé | 7/7 → 2/7 (trame floue prise pendant le mouvement) | jeter 6 trames |
| bras hors de la planche | 7/7 → 0-1/7 (fond tapis + trépied) | poses au-dessus du bois |
| pince à l'horizontale (`J5=90`) | détection erratique | poses dérivées du travail, pince à 7-12° de la verticale |

Après correction : **4/4 keypoints sur 6 poses/8, 29 correspondances** (contre 10).

L'orientation d'outil se mesure sur **−X de la bride**, pas +Z : `pick` est à
7,2° de la verticale, `pick_approach` à 11,7°, `place` à 15,2°. Mes poses à
`J5=90` étaient à 90° — l'outil couché, orientation jamais prise en travail.

### Ce qui bloque

Résidu 10,97 px, **`link3` à 23,6 px sur 6 points**. Avec de bonnes détections
partout, aucune position de caméra n'explique les quatre keypoints : désaccord
**systématique**, donc problème de MODÈLE et non de capture. Trois pistes à
départager par la mesure : FK qui ne colle pas au robot réel, biais DREAM propre
à `link3`, intrinsèque `cam_3`.

### Décisions et faits durs

- **`link1` et `link2` sont le même point 3D** — 400 poses, écart max 0,000 mm.
  Les utiliser tous les deux compte deux fois la même mesure.
- **Une self-cal markerless ne peut pas se valider elle-même.** `dream_v4` place
  la caméra à 1,572 m ; markers et hand-eye disent 1,095 et 1,118 m et
  s'accordent entre eux à 2,3 cm. Non tranché.
- La SVPRO a été **écartée** : bonne géométrie de côté, mais DREAM n'y détecte
  que 0-2/7 — vue hors distribution d'entraînement.

### Prochaines actions

1. [ROUGE] Départager l'origine des 23,6 px de `link3` : reprojection FK contre
   détection, sur quelques poses.
2. [JAUNE] Une vérification ArUco ponctuelle, comme référence indépendante — le
   markerless ne peut pas dire qui a raison entre `dream_v4` et les marqueurs.
3. [VERT] Plus de poses (15-20) une fois la cause du résidu comprise.

### Commande rapide de reprise

```bash
ln -sfn /home/genji/DREAM /tmp/DREAM          # apres un reboot
source ~/ros_jazzy/venv_dream/bin/activate
cd ~/Osama_ws/src/mycobot_R6A
python scripts/pick_and_place_live_dashboard.py --calib-only --move   # LE BRAS BOUGE
```

---

## État actuel (31 août 2026 — simulation, saisie physique)

### Ce qui a été accompli aujourd'hui

**Les quatre objets triés par saisie physique dans Gazebo, 4/4.** Plus aucune
téléportation : le bras passe par le JTC `mycobot_controller`, la pince par
`gripper_position_controller`, et chaque prise est vérifiée sur la pose Gazebo
de l'objet (il monte avec les doigts). Nouveau nœud
`mycobot_gateway/mycobot_gateway/sim_sorting_grasp.py`.

| objet | serrage | bac | écart au centre |
|---|---|---|---|
| red_cube (40 mm) | 36 mm / 0,823 rad | red_bin | −1 / +0 mm |
| blue_cube (50 mm) | 46 mm / 0,740 rad | blue_bin | −11 / +10 mm |
| green_cylinder (⌀44) | 38 mm / 0,807 rad | green_bin | +1 / +2 mm |
| yellow_box (30 mm pincés) | 26 mm / 0,905 rad | yellow_bin | −13 / +4 mm |

Ouverture utile d'un bac : 95 mm. Les quatre objets finissent **à plat au fond**
(0,0° d'inclinaison, z au millimètre du fond). Cycle complet en **115 s**.

### Trois défauts corrigés dans la foulée

**Les barres extérieures de la pince étaient soudées à la bride.**
`gripper_left2` / `gripper_right2` en `fixed` : immobiles pendant que le doigt
tournait, elles partaient à l'horizontale — la pince paraissait cassée sur les
côtés. Ce sont les barres d'un quadrilatère articulé, parallèles à **0,0° près**
à la bielle motrice : parallélogramme, donc même angle que le servo. Passées en
`revolute` et pilotées, le bout reste à 1,0–1,3 mm du doigt sur toute la course.
Le contrôleur attend maintenant **6** valeurs (téléop mis à jour).

**L'objet était lâché au-dessus du bac.** Il tombait de 15 à 25 mm, rebondissait
sur la paroi et restait couché sur le rebord (cube bleu à 44,6°). Or la collision
doigts/bac demande **deux** conditions à la fois — sous le rebord (30 mm) ET plus
écarté que la paroi (±47,5 mm) — et refermés les doigts ne font que ±34 à ±44 mm.
Ils peuvent donc descendre au fond. Lâcher en deux temps : largeur exacte de
l'objet (force nulle, il repose déjà), remontée, puis ouverture complète. Marge
la plus faible : 1,5 mm sur le cube bleu.

**Le cycle attendait une durée fixe après chaque mouvement** (4 s + 2,5 s × 8
mouvements par objet). `move_to` dimensionne la durée sur le trajet et rend la
main dès que l'écart passe sous 0,35° ; l'IK est passée de 150 à 60 itérations
et s'arrête au premier résultat franc.

### Décisions prises

**Le point outil est le centre des PATINS, pas le bout des doigts.** Viser
l'extrémité décale la consigne de 15 mm sur l'axe Z de la pince, la largeur
d'un patin exactement. Le cube de 40 mm rattrapait l'erreur par sa largeur, le
cylindre de 44 mm non — les quatre joints atteignaient alors la consigne au
millième, preuve qu'ils ne touchaient rien.
`TOOL_OFFSET = (-0.001, +0.0078, 0.166)` m dans link6.

**φ figé sur toute une colonne de poses.** Résoudre l'IK indépendamment à
chaque hauteur laissait le poignet tourner entre la saisie et la levée : les
objets se dévissaient des doigts. `solve_column` impose une seule orientation à
survol + saisie + levée. C'est ce qui a fait passer le cube rouge de raté à
saisi, sans rien changer d'autre.

**Le bac vert n'est atteignable que par-dessus l'épaule** (J1 ≈ −35°, J3 > 0,
J5 < 0). L'outil sort à ~22° d'azimut de J1, donc l'azimut 164,7° du bac vert
demanderait J1 ≈ 187°, au-delà de la butée. Vaut aussi pour le vrai bras.

**Plafond de hauteur : la pointe ne monte pas au-dessus de ~0,14 m** outil à la
verticale, et pas au-dessus de 0,110 m à r = 0,28. Les 166 mm d'outil mangent
la course. `TRANSIT_Z = APPROACH_Z = 0.110`.

**Lâcher à 42 mm.** L'encombrement extérieur des doigts refermés (78–93 mm)
dépasse l'ouverture utile du bac (95 mm) : ils ne peuvent pas y descendre.
Mais l'objet pend sous les patins, donc à 42 mm il est déjà sous le rebord de
30 mm pendant que les doigts restent au-dessus.

**`setup.cfg` manquait au paquet** — sans lui les points d'entrée s'installent
dans `bin/` et `ros2 run` ne les trouve pas. Tout nœud ajouté depuis la
migration vers Osama_ws était introuvable malgré une compilation réussie.

### Prochaines actions

1. [JAUNE] Rejouer le cycle plusieurs fois de suite pour mesurer la
   répétabilité (un seul passage 4/4 à ce jour).
2. [JAUNE] Reporter `TOOL_OFFSET` centre-des-patins sur le vrai bras — la même
   erreur de 15 mm y est probablement présente.
3. [VERT] Brancher `color_object_detector` en entrée à la place des poses
   Gazebo, pour que le tri soit guidé par la vision.

### Commande rapide de reprise

```bash
conda deactivate
source /opt/ros/jazzy/setup.bash && source ~/Osama_ws/install/setup.bash
ros2 launch mycobot_gateway sim_grasp.launch.py
ros2 run mycobot_gateway sim_sorting_grasp          # -p only:="red_cube"
```

---

## État actuel (28 août 2026 — après-midi)

### Ce qui a été accompli aujourd'hui

**Cycle de tri complet validé bout à bout, deux fois.** Rouleau → petit carton
en 56 s, sans un seul échec ; figurine → grand carton en 73 s, avec un
rattrapage automatique en cours de route. Les trois correctifs du matin ont
tenu en conditions réelles.

**La figurine ne se prend qu'à certains roulis.** Balayage réel, couple par
défaut (jamais 250 sur une pièce imprimée) :

| roulis | angle de calage | issue |
|---|---|---|
| 0 | 22 (pince vide = 20) | rien saisi, figurine poussée de 18,3 mm |
| **+30** | **46-47** | **tenue** |

Le même +30 avait déjà été le seul à saisir le rouleau bleu à 389 mm. Deux
objets de formes très différentes, même réponse : le roulis 0 est mauvais, et
la géométrie seule ne le dit pas.

**Le cycle s'est rattrapé seul** : première saisie perdue à la remontée, pince
rouverte, dégagement, nouvelle position mesurée, seconde saisie à l'angle 47,
dépôt à 6,6 mm du point visé dans le grand carton — lequel, invisible depuis
l'observation, a été retrouvé objet en main (`vu depuis J1 = -28 deg`).

**Défaut trouvé et corrigé** : la pince rend *statut 2* — « objet saisi » — sur
une prise vide. Voir CHANGELOG.

**Mesures d'image sur la figurine** (aucune n'a débouché sur un correctif, mais
elles cadrent le problème) : silhouette 135 × 91 mm membres écartés ; largeur
locale minimale au point de prise **61,3 mm**, dans la direction 60° ;
sensibilité à `HAUTEUR_OBJET` de 0,36 mm par mm d'erreur de hauteur ; et surtout
**~2 mm par pixel** à 260 mm de portée — la figurine ne fait que 68 × 52 px,
l'érosion ne sépare pas ses jambes du torse à cette échelle.

### Décisions prises

- Ne rien coller sur la figurine (ni cible imprimée ni ArUco) tant que le
  balayage de roulis suffit à la saisir.
- Le couple de la pince reste au **défaut** pour la figurine : c'est une pièce
  imprimée à membres fins.

### Prochaines actions

1. [ROUGE] **Plafonner |J5|.** L'opérateur a signalé un risque de contact entre
   J4 et la pince. Au point de la figurine, roulis +90 demande **J5 = −121°** et
   +120 **−160°** ; les capsules annoncent pourtant 26-30 mm de marge, la paire
   `avant_bras/pince` étant désactivée. Mesuré : un plafond **|J5| ≤ 90°** ne
   refuse **aucune** des 120 poses de travail (max observé 83°). Le garde-fou
   n'est **pas** implémenté — le balayage incluant les inclinaisons a été
   interrompu, il faut le finir avant de figer le seuil.
2. [ROUGE] Cycle complet à **4 objets et 2 cartons** — les deux cycles validés
   n'avaient qu'un objet chacun.
3. [JAUNE] Mesurer la pince Pro ouverte (largeur et longueur) pour activer
   `avant_bras/pince` et retirer `PORTEE_MIN`.
4. [VERT] Recoller les marqueurs 10 et 11 : le grand carton reste invisible
   depuis l'observation miroir.

### Commande rapide de reprise

```bash
conda deactivate
cd ~/Osama_ws/src/mycobot_R6A
/usr/bin/python3 scripts/pick_dashboard.py
```

## État actuel (28 août 2026 — soir, simulation)

### Ce qui a été accompli

**La simulation de tri ne saisissait rien — et ne bougeait même pas.** Vérifié :
`No controllers are currently loaded!`, `/joint_states` à zéro, aucun abonné sur
les topics `cmd_pos`. La machine à états allait quand même jusqu'à « Sorting
complete » : elle est en boucle ouverte et **téléportait** les cubes via
`gz set_pose`. Le commit d'origine du 23/04 le disait déjà (*« emulates
grasp/release via the set_pose service »*) et l'historique git confirme qu'il
n'a **jamais** existé de version qui saisissait physiquement.

**Cause trouvée** : le plugin `gz-sim-joint-position-controller-system` a
disparu de l'URDF de cette copie du dépôt. Il est présent dans `~/ros_jazzy`,
d'où le souvenir d'une démo qui marchait — le bras y bougeait vraiment, et les
objets téléportés en même temps rendaient l'illusion complète. **Plugin
restauré.**

**Mesures faites sur la pince simulée** (elles resserviront) :

| | Écartement des doigts |
|---|---:|
| ouverte `[0,0,0,0]` | 136,0 mm |
| `[±0.7]` (ancienne butée) | 66,9 mm — trop large pour un cube de 40 mm |
| `[±1.10]` (nouvelle) | 17,9 mm |

Déport bride → milieu des doigts : **105,5 mm**, relevé sur `/world/.../pose/info`.
`diff_ik.fk_pose` et Gazebo donnent la **même bride au mm près** — l'IK du vrai
bras est donc directement réutilisable en simulation.

### Décisions prises

- La démo de tri reste **une démo de planification**, téléportation assumée et
  annoncée. Le travail vers une saisie physique est mis de côté dans le
  scratchpad, pas committé.
- Les gains du `mycobot_controller` restent à 100 : les monter empire le suivi.

### Prochaines actions

1. [ROUGE] **`gripper_controller` ne bouge jamais** en simulation, quelle que
   soit la consigne, alors que ses trois voisines suivent. La pince ne se
   referme que d'un côté. C'est le seul verrou avant une vraie préhension.
2. [JAUNE] Reprendre le travail sauvegardé (`ros2_control` + `diff_ik` +
   suppression de la téléportation) une fois ce joint réparé.
3. [VERT] Vérifier que la démo restaurée tourne de bout en bout, bras en
   mouvement — relancée mais non observée jusqu'au bout.

### Commande rapide de reprise

```bash
conda deactivate
source /opt/ros/jazzy/setup.bash && source ~/Osama_ws/install/setup.bash
ros2 launch mycobot_gateway pick_and_place_sorting.launch.py
```

## État actuel (28 août 2026 — matin)

### Ce qui a été accompli aujourd'hui

Séance courte, entièrement **mesurée en TCP sur le bras**.

**Le rouleau blanc n'a pas été perdu : il a été jeté.** Il était bel et bien
saisi (statut 2, angle 26) ; c'est `porte_objet` qui a répondu « lâché » sur une
lecture parasite, arrêté la remontée, puis ouvert la pince **en l'air**. Douze
lectures tracées pendant une remontée en trois paliers montrent d'où ça vient :
deux statuts « 6 » — la pince ne rend que 0 à 3 — et un angle « 65535 », le −1
du registre lu en 16 bits non signés. Une seule de ces réponses suffisait.
`porte_objet` relit maintenant jusqu'à trois fois, ignore un témoin illisible,
et conclut « tenu » quand les deux le restent. Le garde-fou a d'ailleurs joué
en direct pendant le dépôt du jour : « pince illisible trois fois — on considère
l'objet TENU », et l'objet était tenu.

**Le rouleau bleu à 389 mm se prend, mais pas avec n'importe quel roulis.** À
cette allonge l'outil vertical et l'inclinaison −15 **ne résolvent pas du
tout** ; seules −30 et −45 passent. À −30 les roulis 0, 30, 60 et 90 sont tous
géométriquement valides — et le roulis 0 referme la pince à vide en **poussant**
le rouleau de 6,4 mm, tandis que le roulis **+30** le saisit (statut 2, angle 26,
écart XY 0,59 mm) et le tient jusqu'à Z=170. La géométrie ne sépare pas les deux.
Le couple qui referme à vide est désormais mémorisé (`ctx.prises_ratees`) et
passe en dernier au prochain essai — écarté, jamais supprimé.

**Cycle complet rejoué en TCP** : rouleau repris à 283 mm (outil vertical,
écart XY 2,01 mm, statut 2, angle 25) puis déposé dans le **petit carton**, bord
proche à 382 mm, outil couché −30. Vérifié caméra : plus aucun rouleau sur la
planche.

**Seuil vertical/couché corrigé** : `INCLINAISONS_PAR_PORTEE` passe de 325 à
**320 mm**, mesuré au balayage de `colonne_continue` (le vertical descend
jusqu'à 320, refuse dès 324).

### Décisions prises

- Entre les deux erreurs possibles de `porte_objet`, on choisit **« tenu »** :
  croire tenir ce qu'on ne tient pas coûte un cycle, croire avoir lâché ce qu'on
  tient jette l'objet hors de la planche.
- Un couple (inclinaison, roulis) raté est **écarté, pas supprimé** — sinon un
  objet dont tous les couples ont échoué une fois devient insaisissable.

### Prochaines actions

1. [ROUGE] Rejouer un **cycle de tri complet** (4 objets, 2 cartons) avec les
   trois correctifs du jour — aucun n'a encore été vu bout à bout par la FSM.
2. [JAUNE] Mesurer la largeur/longueur réelles de la pince Pro ouverte, pour
   activer la paire de capsules `avant_bras/pince` et retirer `PORTEE_MIN`.
3. [VERT] Recoller les marqueurs 10 et 11 pour qu'ils restent lisibles des deux
   côtés de la planche.

### Commande rapide de reprise

```bash
conda deactivate
cd ~/Osama_ws/src/mycobot_R6A
/usr/bin/python3 scripts/pick_dashboard.py
```

## État actuel (27 août 2026 — soir)

### Ce qui a été accompli aujourd'hui

Séance entièrement **mesurée sur le bras et les caméras**, pas raisonnée à vide.

**La descente ne fait plus de va-et-vient.** Elle descendait, mesurait en bas,
remontait à 110 mm et recommençait — jusqu'à trois fois — et le biais repartait
de zéro à chaque objet, donc les quatre objets payaient chacun la passe perdue.
Désormais : **une seule descente**, recalée en vol. La descente étant verticale,
l'écart XY lu en route EST la dérive latérale, sans retard (le retard ne porte
que sur Z). Puis on saisit : c'est la pince qui tranche, plus un seuil.

**Le largage compense l'affaissement.** Mesuré : la pointe arrive 11,9 mm sous
la consigne à 340 mm de portée et 25,3 mm à 470 — la garde de 25 mm au-dessus du
rebord était mangée dès 410 mm et **nulle à 470**. Vérifié à un azimut autre que
celui de la régression : 108,0 / 107,1 / 109,0 mm atteints pour 108 voulus.

**L'anticollision par capsules est branchée**, rayons tirés des maillages du 320
(colonne 58, bras 48, avant-bras 43, poignet 44, bride 29 mm). 120 poses de
travail balayées : **0 refusée**, marge minimale +2,2 mm ; bras replié à 130 mm :
−5,7 mm, refusé. Coût 0,22 ms, 17 points par trajet.

**Trois défauts trouvés par le journal, pas par déduction :**

1. *La balle cochée sans avoir été soulevée.* Deux lignes consécutives : « objet
   lâché pendant la remontée » puis « la pince tient l'objet, on va le déposer ».
   Le bras est parti larguer du vide. Cause physique : l'objet qui glisse laisse
   les doigts à l'angle où ils s'étaient fermés et le statut bat. Corrigé en
   **rouvrant la pince** à la perte, et en ne cochant que ce que `ctx.en_main`
   confirme avoir été porté.
2. *Une tache de 543 cm² nommée « petit carton » sur la balle.* Bornes d'aire
   ajoutées (0,4 à 2,0 fois l'attendu), testées **après** le recentrage.
3. *L'étiquette « petit » posée sur le bras à 210 mm.* La reconstruction par
   marqueur ne peut plus placer une boîte loin de là où on la suivait.

**Le rouleau : diagnostic complet.** La prise réussit (statut 2, angle 24) puis
l'objet **glisse à la remontée**, et chaque essai raté le pousse — 65 mm de
dérive en sept tentatives. Six décalages latéraux (16 et 22 mm, quatre
directions) échouent ; le couple monté à 250 aussi. Ce n'est donc ni la visée ni
la force : les doigts ne prenaient qu'un quart de rouleau, parce que le scotch
visait le **centroïde de son anneau, c'est-à-dire le trou**. Il se prend
désormais par le **milieu de sa bande** (`PRISE_PAR_EPAISSEUR`).

**La reconnaissance des objets est vérifiée**, 40 images consécutives : rouleau
bleu 40/40, rouleau blanc 40/40, balle 40/40, petit robot 39/40 — zéro
hésitation. Correctement rejetés : le câble noir (44 × 101 mm, « pas sombre,
trop élancé »), les cartons, et quatre taches sous le seuil d'aire.

### Décisions prises

- `PORTEE_MIN` **reste à 170 mm**. Les capsules croisent zéro à ~143 mm, ce qui
  invitait à l'abaisser — mais l'incident du 26/08 s'est produit à **151 mm**, où
  le modèle donne une marge POSITIVE de +4 mm. La paire qui l'aurait vu venir
  (`avant_bras/pince`) est justement celle qu'il faut exclure faute de connaître
  le volume réel de la pince. Le raisonnement est figé dans un test.
- `Z_PRISE_MIN` passe de −18 à **−8**, la consigne nominale : les reprises ne
  creusent plus, la prise nominale ne bouge pas.
- Le couple monte pour le **rouleau seul** (250). Le petit robot reste au défaut.

### Prochaines actions

1. [ROUGE] Tri complet des 4 objets avec la prise par la bande du rouleau —
   c'est le seul changement non encore validé sur un cycle entier.
2. [JAUNE] Mesurer la largeur et la longueur réelles de la pince Pro, doigts
   ouverts : c'est ce qui débloquerait la paire `avant_bras/pince` et permettrait
   de supprimer `PORTEE_MIN` au profit du vrai modèle.
3. [JAUNE] Recoller les marqueurs 10 et 11 : leur lisibilité dépend du côté de la
   planche (mesuré : 40/40 puis 4/40 après échange des boîtes).
4. [VERT] Le rejet du câble noir tient à l'élancement — un câble mieux éclairé
   passerait pour un robot.

### Commande rapide de reprise

```bash
conda deactivate
cd ~/Osama_ws/src/mycobot_R6A
/usr/bin/python3 -m unittest discover -s tests -p 'test_*.py'
setsid nohup /usr/bin/python3 scripts/pick_dashboard.py > /tmp/dash.log 2>&1 &
tail -f /tmp/dash.log        # le journal sort maintenant du tableau de bord
```

## État actuel (27 août 2026 — après-midi)

### Ce qui a été accompli aujourd'hui

Séance de **mesure sur le vrai bras et les vraies caméras**, pas de conjecture.

- **La panne du 26/08 reproduite puis éteinte.** Le bras placé au-dessus du
  grand carton pour déposer le masque totalement : boîte vue **0 fois sur 40**
  pendant deux fenêtres de ~4 s, bien au-delà de `PEREMPTION_CARTON`. C'est là
  que le suivi la ré-adoptait ailleurs. Après correction : **0 déplacement**, le
  centre tenu à (388,4 ; 156,7) et retrouvé à 2,5 mm une fois le bras dégagé.
- **L'allonge n'était PAS la cause du largage raté.** Mesure d'arrivée à
  l'azimut +27 : écart XY de 2,7 à 7,4 mm à **toutes** les portées de 340 à
  470 mm. Le garde-fou d'arrivée à 45 mm ne se déclenchera donc pas à tort.
- **Ce qui manquait, c'est la hauteur.** La pointe arrive 11,9 mm sous la
  consigne à 340 mm et 25,3 mm à 470 : la garde de 25 mm au-dessus du rebord
  était mangée dès 410 mm et **nulle à 470** (82,7 mm atteints pour un rebord à
  82,9). Compensation linéaire ajoutée, vérifiée à un **autre azimut** que celui
  de la régression : 108,0 / 107,1 / 109,0 mm pour 108 voulus.
- **La vraie cause de « le petit se trompe ».** Son ouverture sombre a la
  signature d'un rouleau : trouvée 38 fois sur 40, **volée par le filtre des
  objets 33 fois**, nommée 5 fois sur 40. Une ouverture là où une boîte est déjà
  suivie n'est plus jetée → **5/40 puis 75/80**, et 80/80 marqueur revenu, avec
  0 déplacement fantôme.
- **Une boîte pleine se place par son marqueur.** Écart marqueur → ouverture
  appris boîte vide, exprimé dans le repère du marqueur donc valable même boîte
  tournée. Gelé 5 s, il reconstruit à **6,5 mm médian (13 max)** pour le petit,
  **10,3 (16,1)** pour le grand — contre 28 à 40 mm de marge intérieure au point
  de largage.
- **Suivi pendant que tu déplaces les boîtes** : re-ciblage mesuré en **0,1 à
  0,9 s**, jamais d'inversion entre les deux, y compris quand tu les as
  interverties côté pour côté.

### Décisions prises

- `PORTEE_CARTON_MAX` reste à 460 mm : la mesure d'arrivée montre que le bras y
  va vraiment. C'est la HAUTEUR qui manquait, pas la portée.
- Aucune position de carton n'est écrite sur disque, y compris la forme apprise
  (`Vision._forme_carton` vit en mémoire vive).

### Ce qui reste physique, pas logiciel

- **Les marqueurs 10 et 11 se voient mal selon le côté.** Mesuré : id 10 à
  **40/40** puis **4/40** après que les boîtes ont changé de côté, id 11 à
  **0/40** puis **27/40**. Celui qui part du côté défavorable devient illisible.
- Le contour du petit carton est un **C**, pas un rectangle — vu de biais au
  bord de la planche, son aire se mesure 90 à 117 cm² au lieu de 80. Le point de
  largage reste bon (28 mm de marge intérieure, croix vérifiée dans l'ouverture
  en image), mais le critère de TAILLE ne peut plus nommer cette boîte : seuls
  le marqueur et la continuité le peuvent.

### Prochaines actions

1. [ROUGE] Tri complet des 4 objets avec les cartons à leur place actuelle
   (grand à 414 mm, petit à 436 mm), puis en les déplaçant entre deux cycles.
2. [JAUNE] Recoller/agrandir les marqueurs 10 et 11 pour qu'ils restent lisibles
   des deux côtés de la planche.
3. [VERT] Rouleau à ~312-320 mm : reprises occasionnelles, non diagnostiquées.

### Commande rapide de reprise

```bash
conda deactivate
cd ~/Osama_ws/src/mycobot_R6A
/usr/bin/python3 -m unittest discover -s tests -p 'test_*.py'
setsid nohup /usr/bin/python3 scripts/pick_dashboard.py >/dev/null 2>&1 &
```

## État actuel (26 août 2026 — soir)

### Ce qui a été accompli aujourd'hui

- **La pince ne s'ouvre plus si le bras n'est pas arrivé.** C'est le défaut qui
  a mis le petit robot à côté du petit carton : la machine a commandé le largage
  en (401, 204), à 450 mm, le bras s'est immobilisé en (373, −52) — **256 mm
  avant** — et la pince s'est ouverte quand même. Rien ne vérifiait l'arrivée,
  seulement que l'ordre avait été accepté : `va_vers` rend la main quand le bras
  ne bouge **plus**, ce qui n'est pas la même chose qu'être à la cible (un ordre
  borné par les butées immobilise le bras en chemin). Écart toléré
  `ECART_LARGAGE_MAX = 45 mm` — au-delà du biais de modèle (18 mm mesuré à
  370 mm de portée), très en deçà d'une ouverture de carton (88 à 112 mm de
  côté). Au-delà, l'objet **reste en main** et le point de largage jamais atteint
  est mémorisé pour ne plus être proposé.
- **Un carton loin se vise par son bord proche, plus par son milieu.** Tous les
  candidats gardent le même recul des parois, donc le bord proche dépose dedans
  lui aussi. Au-delà de `PORTEE_LARGAGE_CONFORT = 400 mm`, les candidats sont
  ordonnés du plus proche du robot au plus lointain : sur le carton du 26/08 le
  premier point passe de 450 à 431 mm.
- **Une boîte marquée ne se déplace plus sur une occlusion.** Le journal
  annonçait « carton grand déplacé — point de largage à recalculer » quatre fois
  d'affilée. Cause : le bras se place **au-dessus** du carton pour déposer, la
  boîte sort de vue plus que `PEREMPTION_CARTON`, et la détection revient
  remplie de l'ombre et du bras, décalée de 50 à 170 mm. Cette position
  d'occlusion était ré-adoptée sans discuter — elle comptait un déplacement,
  périmait le point de largage **en plein transfert**, et la machine repartait
  chercher le carton. Désormais : la péremption ne relocalise plus une boîte
  identifiée par son marqueur, et un saut marqué demande **deux images
  concordantes** (~0,2 s à 10 im/s, immédiat à l'œil) au lieu d'une seule.
- **« Marqué » veut dire *cette position vient du marqueur*,** et non « le
  marqueur est visible quelque part ». Une position relayée par la SVPRO
  (corrigée d'un décalage appris de 14 à 60 mm) n'a plus cette autorité.

### Décisions prises

- **L'arrivée se mesure, elle ne se suppose pas.** Un objet gardé en main se
  redépose ; un objet lâché à côté se ramasse à la main.
- `PORTEE_CARTON_MAX` reste à 460 mm : l'IK y résout réellement (table du
  24/08), c'est l'**arrivée** qui ne suivait pas. Le contrôle d'arrivée découvre
  la vraie limite point par point plutôt que de la deviner.
- La position des cartons n'est toujours écrite nulle part (seul le roulis
  appris l'est) — voir l'entrée du 26/08 matin.

### Prochaines actions

1. [ROUGE] Séance robot : déplacer les deux cartons **et leurs marqueurs**,
   enchaîner plusieurs tris des 4 objets, vérifier qu'aucun « carton X déplacé »
   fantôme n'apparaît et qu'aucun objet ne tombe hors d'une boîte.
2. [JAUNE] Si un largage est annulé, relever la portée du carton : c'est la
   mesure qui dira où s'arrête vraiment l'allonge en dépose (460 mm est une
   limite d'IK, pas une limite mesurée).
3. [VERT] Rouleau à ~312-320 mm : reprises occasionnelles, non diagnostiquées
   (centrage XY ou biais de modèle croissant avec la portée).

### Commande rapide de reprise

```bash
conda deactivate
cd ~/Osama_ws/src/mycobot_R6A
/usr/bin/python3 -m unittest discover -s tests -p 'test_*.py'
setsid nohup /usr/bin/python3 scripts/pick_dashboard.py >/dev/null 2>&1 &
```

## État actuel (25 août 2026 — matin)

### Ce qui a été accompli aujourd'hui

- **Les deux cartons sont détectés 25/25, avec une étiquette stable.** Avant :
  2/20 pour l'un, 14/20 pour l'autre, et le nom `grand`/`petit` basculait d'une
  image à l'autre. Tremblement du centre ramené à 0,5 et 1,1 mm.
- **La cause était un seuil de 10 mm.** Le carton de gauche — 4400 px, anneau
  brun 0,79, contraste 40 — était jeté parce que son grand côté mesurait 220 mm
  contre 210 autorisés. Or ces 220 mm sont mesurés au plan **supposé** du
  rebord ; au vrai rebord il n'en fait que 214. Gabarit porté à 260 mm.
- **Le rebord des cartons est à 82,9 mm, pas 60** (triangulation des deux vues,
  écart des rayons 11,8 mm). C'était le plan sur lequel toute la géométrie des
  cartons se projetait : 50 mm d'écart sur le centre entre Z=0 et Z=100.
- **Le vrai coupable : le contour avalait l'ombre de la paroi extérieure.** Le
  petit carton, **115 × 70 mm au mètre ruban**, était mesuré 105 × 203 mm. Un
  seuil d'Otsu à l'intérieur du seul creux le ramène à **67 × 115,5 mm** — la
  mesure réelle. Du coup les deux cartons passent de 16 % d'écart (pour 18 % de
  bruit) à **115 ± 7 cm² contre 74 ± 1 cm²**, soit six fois le bruit : le
  gabarit les sépare tout seul. La piste « dimensions » était bonne, c'est la
  mesure qui était fausse.
- **Le carton fantôme au milieu de la table, c'était le bras.** Détecté comme un
  creux de 70 × 164 mm à 57 mm de la base, il prenait le nom de « petit
  carton » et ne bougeait pas quand on déplaçait le vrai. `RAYON_BASE_MIN =
  200 mm` : rien d'aussi près de la base n'est un carton. Le masque cinématique
  ne suffisait pas — il exige les angles, donc le pont vers la Pi.
- **Piste fermée : la hauteur par les deux caméras.** La SVPRO voit le carton
  lointain par la tranche, triangulation à **Z = −27 mm**, sous la table.
- **Trois filets de sécurité restent en place** pour le nom, si un jour deux
  cartons se ressemblent vraiment. D'abord `scripts/aruco_service.py`, détection ArUco
  déportée dans le venv (`cv2.aruco` fait segfaulter l'OpenCV du système),
  **4,5 ms par image**. `id 10` = grand, `id 11` = petit. Le marqueur donne le
  nom *et* la hauteur du rebord.
- Ensuite le **clic** : cliquer un carton dans le flux caméra le déclare GRAND. La désignation
  est gardée sur disque et suit les cartons qui bougent. Le détecteur ne
  l'écrit jamais seul — laissé libre il y a inscrit l'ombre du bras comme
  « petit carton » à (54, −18), au pied du robot.
- **Identité par continuité** (150 mm) : un carton déjà nommé garde son nom
  quand on le déplace à la main. C'est la réponse à « peu importe je bouge le
  carton ».
- **Un carton posé n'importe où reste atteignable.** Balayage IK de tout le
  plateau (X 200→480, Y −240→+240, pas de 40 mm) : aucun trou en deçà de
  460 mm de portée.
- 87 tests (9 neufs), seul l'échec IPPE pré-existant subsiste.

- **Les trois classes triées sur le robot réel, l'après-midi** : scotch blanc
  et scotch bleu dans le **petit** carton, petit robot dans le **grand**,
  chacun avec `objet saisi` confirmé par le statut pince. Cycles 64, 96 et 68 s.
- **Trois plafonds de gabarit trop serrés bloquaient la détection.** Les objets
  étaient mesurés au plan du rebord des cartons (83 mm) au lieu du plan où ils
  reposent (12 mm), soit 7 % trop gros ; le scotch blanc (72,8 mm) passait
  par-dessus le plafond de 70 mm ; le petit robot pattes étalées (79×146 mm)
  par-dessus celui de 140. Portés à 90 et 200 mm.
- **Le petit robot se saisit par son point le plus épais**, pas par le
  centroïde de son enveloppe — mesuré **23,5 mm hors du ventre**, sur un ventre
  de 41 mm. C'est ce qui faisait refermer la pince sur un maillon. Après
  correction : `objet saisi (angle 39)`, tenu jusqu'au largage.
- **Le couple de la pince ne doit PAS être monté** pour ce robot : pièce
  imprimée à maillons fins. Essayé à 250, annulé ; la raison est dans le code.
- **Un objet déjà dans un carton n'est plus une cible** — la balle déposée était
  redétectée 35,4 mm à l'intérieur de l'ouverture et le cycle repartait la
  chercher.

### Décisions prises

1. **Un gabarit ne doit pas être plus serré que l'incertitude sur le plan où on
   le mesure.** C'est ce qui a coûté un carton entier pour 10 mm.
2. **Le nom d'un carton se décide dans cet ordre** : marqueur, puis continuité,
   puis robe et gabarit. Les deux derniers sont réduits au rôle d'amorce —
   mesuré, ils ne tranchent pas entre deux cartons de même ouverture.
3. **La fusion des deux caméras sur les cartons est abandonnée.** La SVPRO reste
   utile sur les objets — elle s'accorde à 18 mm de l'arducam sur les deux
   scotchs — mais sur les cartons elle voit des parois, pas des ouvertures : 14
   mm d'accord sur le grand, 60 mm sur le petit. Son décalage appris est
   désormais **par carton**, un seul pour les deux étant faux pour les deux.
4. **Quand la pince lâche, chercher la visée avant la force.** Le réflexe de
   monter le couple a été essayé et annulé : la pièce est fragile, et le vrai
   défaut était de viser 23,5 mm à côté du ventre.

### Prochaines actions

1. [ROUGE] **Un objet déposé déforme le creux de son carton** — le scotch blanc
   a fait passer le petit carton de 74×127 à 83×172 mm, et l'aire ne sépare
   plus les deux boîtes. Contourné par la désignation gardée sur disque, mais
   la mesure reste fausse dès qu'il y a quelque chose dans la boîte.
2. [ROUGE] **Le suivi du petit carton a sauté à (500 · −27)**, hors planche,
   pendant le cycle du robot. Sans conséquence ce jour-là, mais c'est une
   fausse détection à traiter.
3. [JAUNE] Temps de cycle sous 60 s (DESCENTE 25 s, DETECTION 14 s,
   DEGAGEMENT jusqu'à 20 s).
4. [VERT] Saisie d'un scotch en régime incliné (> 355 mm) — jamais réussie.

### Commande rapide de reprise

```bash
conda deactivate
cd ~/Osama_ws/src/mycobot_R6A
/usr/bin/python3 scripts/pick_dashboard.py
```

---

## État actuel (24 août 2026 — soir)

### Ce qui a été accompli aujourd'hui

- **Le CYCLE de tri est validé sur le robot réel** — trois classes prises,
  transportées et larguées dans un carton, saisie confirmée par le statut
  pince. Cycles mesurés : 58 s (robot), 61 s (balle), 99 s (scotch).
  ⚠ **La DESTINATION ne l'est pas** : le scotch bleu, dirigé vers `petit`, a
  fini dans le grand carton. Voir « Le point qui bloque » ci-dessous.
- **Reconnaissance sans dépendance à l'éclairage.** Le scotch est un **anneau**
  (son bleu se lit H15 S90 V48 à l'exposition 75, indistinguable du bois) ; le
  robot est **noir désaturé** (S=44 contre 170 pour le bois même à l'ombre) et
  long d'au moins 60 mm.
- **Le carton fantôme est mort.** Trois largages au milieu de la table venaient
  de l'ombre du bras — elle le suit image après image, donc elle se confirme
  aussi bien qu'un vrai déplacement. Filtre à 200 mm du bras **entier**, et la
  mémoire sur disque, qui contenait le fantôme, est repartie propre et scindée
  par carton.
- **Hauteur de prise par catégorie et par régime.** Couché, l'outil visait Z=25,
  la mi-hauteur de la *balle* — sur un rouleau de 22 mm la pince se refermait
  au-dessus de lui. C'est ce qui faisait échouer toutes les saisies de scotch
  malgré 0,5 mm de précision latérale.
- **Enveloppe de dépose 360 → 460 mm**, l'outil se couche aussi pour larguer.
- 18 tests neufs (78 au total, seul l'échec IPPE pré-existant subsiste).

### Décisions prises

1. **L'arducam nomme, la SVPRO positionne.** Mesuré : depuis sa vue oblique la
   SVPRO prend une paroi de carton pour le robot et ne voit aucun anneau. Elle
   ne classe donc plus rien ; ses taches héritent du nom que l'arducam a donné
   au même endroit. Les deux vues affichent enfin la même chose.
2. **Grand carton = brun, petit = noir.** Le sens a été inversé une fois puis
   remis d'aplomb par trois mesures concordantes (consigne d'origine, ouvertures
   de 138×202 contre 62×113 mm, et l'essai réel). Verrouillé par deux tests.
3. **Aucune fermeture morphologique sur la détection d'objets** — elle bouchait
   le trou du rouleau, qui est toute sa signature.

### Le point qui bloque

**Distinguer le grand du petit carton n'est pas résolu.** Deux critères ont été
essayés et ont échoué :

* **l'aire de l'ouverture** — 10 915 contre 9 981 mm² à une position, 138×202
  contre 62×113 mm à une autre. Elle dépend trop de l'angle de vue et du
  débordement hors du plateau ; le classement bascule d'une image à l'autre ;
* **la robe** — brun (`S174 V87`, 2 % de pixels sous V=60) contre noir
  (`S148 V52`, 59 %). Le sens a dû être inversé deux fois, et le 24/08 au soir
  le scotch bleu dirigé vers `petit` a atterri dans le grand carton.

Le transport et le largage sont justes ; c'est **l'identité de la boîte** qui ne
l'est pas.

### Prochaines actions

1. [ROUGE] **Identifier les deux cartons de façon fiable, planche vide.** Les
   déplacer au hasard tous les deux, sans aucun objet autour, et trouver le
   critère qui tient : dimensions extérieures plutôt que l'ouverture, hauteur
   des parois par les deux caméras, ou un marqueur ArUco collé sur chacun — ce
   dernier étant mesuré faisable à 3,8 ms dans le Python du tableau de bord.
2. [ROUGE] **Le bras se positionne au-dessus du carton désigné** et le confirme
   visuellement, avant de rebrancher le tri complet.
3. [JAUNE] Ramener le temps de cycle sous 60 s : `DESCENTE` coûte 25 s en deux
   passes, `DETECTION` 14 s, `DEGAGEMENT` jusqu'à 20 s.
4. [VERT] Valider la saisie d'un scotch en régime **couché** (au-delà de
   355 mm) — jamais réussie ; à 331 mm en vertical elle passe du premier coup.

### Commande rapide de reprise

```bash
conda deactivate
cd ~/Osama_ws/src/mycobot_R6A
/usr/bin/python3 scripts/pick_dashboard.py
```

## État actuel (24 août 2026 — journée)

### Ce qui a été accompli aujourd'hui

- **Le cycle ne repart plus au ramassage avec la balle en main.** Garde unique
  dans `MachineEtats.pas()`, deux états neufs (`RECHERCHE_CARTON`,
  `ECHEC_PORTANT`). Seule une perte de prise relance la saisie.
- **Détection du carton refaite** : la couleur ne le sépare pas de la planche
  (mesuré carton H14 S171 V60, planche H15 S187 V84 — l'ancien seuil prenait la
  planche entière). Remplacée par la recherche d'un creux sombre entouré de
  brun, plus un suivi avec hystérésis qui stabilise le rectangle.
- **Temps de cycle : le vrai coupable trouvé.** Chaque mouvement attendait
  22,7 s parce que l'arrivée était jugée sur l'atteinte de la consigne, jamais
  satisfaite à cause de l'affaissement. Détection à l'immobilité :
  **22,7 s → 1,35 s par mouvement, à vitesse inchangée**.
- **SVPRO recalibrée et branchée en appui** de l'arducam (hauteur de la balle
  par triangulation, relais quand le bras masque la vue de dessus).
- **Portée corrigée** : la limite mesurée est 350 mm, pas 335 — des balles
  atteignables étaient refusées.
- 25 tests neufs (`tests/test_pick_fsm_depose.py`, `tests/test_suivi_carton.py`).

### Décisions prises

1. **L'arducam reste la source du X/Y** ; la SVPRO ne fournit que la hauteur et
   le relais en cas d'occultation. Refus si les rayons s'écartent de plus de 25 mm.
2. **Pas de veto de dernière seconde avant le largage** — à cet instant le bras
   masque le carton, la détection n'y est pas fiable. Le carton déplacé se
   rattrape à la recherche, bras dégagé.
3. **Viser le milieu du carton, et à défaut le point de l'ouverture le plus
   proche du milieu** que le bras atteint.
4. **La vitesse du bras reste à 25** : la mesure prouve que le temps ne venait
   pas de là (22,67 s par mouvement à vitesse 25 comme à vitesse 50).

### Prochaines actions

1. [ROUGE] Mesurer un cycle complet réel avec le chronomètre en place et
   attaquer les trois étapes les plus coûteuses qu'il désignera.
2. [JAUNE] Descendre sous ~9 mouvements par cycle : fusionner approche et
   recalage, supprimer la remontée par paliers quand le chemin direct est validé.
3. [JAUNE] Confirmer les dimensions réelles de l'ouverture du carton pour en
   faire un filtre dur (mesuré 101 × 135 mm, à recouper).
4. [VERT] Utiliser la SVPRO pour vérifier que la balle tombe bien dans le carton.

### Commande rapide de reprise

```bash
conda deactivate
/usr/bin/python3 scripts/pick_dashboard.py     # aucun autre client TCP sur la Pi
```

---

## État actuel (20 août 2026 — après-midi)

**Cycle pick-and-place complet réussi sur le robot réel**, de la localisation par
vision au dépôt en bac vérifié par image.

### Ce qui a été accompli

- Boucle d'asservissement visuel livrée (`mycobot_gateway/visual_servo/`, 47 tests).
- Calibration extrinsèque caméra→base sur 16 coins avec validation leave-one-out ;
  arducam RMS 1,01 px, stable à 1,7 mm près après deux jours.
- Cycle complet exécuté : balle localisée (base 360,6 / 23,1), approche, descente
  par paliers, saisie confirmée (statut 2), transport, dépôt en bac.
- Précision de placement finale : **3,9 / 0,6 / 0,1 mm** en X/Y/Z.
- Répétabilité mesurée sur 6 aller-retours : **0,67 mm** en approche unidirectionnelle
  par le haut (spec constructeur : 1 mm, donc tenue), mais **5,88 mm de biais
  directionnel** entre approche par le haut et par le côté.

### Décisions prises

1. **`send_coords` abandonné.** A/B chiffré : 247,8 mm d'erreur contre 18,2 mm
   pour `send_angles` + IK, sur cible identique. Échoue en silence (le bridge
   répond `OK`). Cause : blocage de cardan à RY ≈ −80°.
2. **Travailler sur la branche IK coude haut** (J3 < 0), pas celle de l'historique.
3. **Tourner l'orientation cible selon l'azimut** (`Rz(Δazimut) @ R_réf`) —
   facteur 100 sur le résidu IK.
4. **Compenser l'affaissement gravitaire** (~13 mm à vide, ~15 mm chargé).
5. Bridge Pi : **`gripper_bridge.py` obligatoire**, pas `bridge_pi_simple.py`.

### Prochaines actions

1. [ROUGE] Recalibrer la SVPRO — son extrinsèque est fausse de 32 à 149 mm
   (caméra déplacée). Elle ne voit que 2 des 4 marqueurs : la réorienter d'abord.
2. [ROUGE] `scripts/tool_offset.json` est **faux** (~90° d'erreur de direction) et
   le nœud d'asservissement le charge. Le refaire ou le neutraliser.
3. [JAUNE] Porter dans le nœud la rotation d'orientation selon l'azimut et la
   compensation d'affaissement — aujourd'hui appliquées dans les scripts d'essai.
4. [FAIT] Transfert haut validé — 150 mm au lieu de 120, garde au sol pendant la
   translation portée de ~120 à **185 mm**, statut pince vérifié à deux points du
   transit. Contrainte : le plafond au-dessus d'une cible à 368 mm de portée est
   de **160 mm** (à 200 mm le résidu IK monte à 12,8 mm) — choisir la hauteur de
   transfert comme la plus haute atteignable **aux deux extrémités**.
5. [VERT] Passer le serrage par `set_pro_gripper_torque` plutôt que par l'angle.

### Commande rapide de reprise

```bash
conda deactivate && source /opt/ros/jazzy/setup.bash
source ~/Osama_ws/install/setup.bash
ping -c1 10.10.0.221            # bridge = gripper_bridge.py sur la Pi
ros2 launch mycobot_gateway visual_servo.launch.py     # démarre DÉSARMÉ
```

⚠ Vérifier `ps aux | grep bridge_tour` avant : le pont de la Pi est mono-client
et bloquant, un `bridge_tour` résiduel (que le preflight laisse tourner) le fige.

---

**Date d'arrêt :** 31 juillet 2026

**Workspace :** `/home/genji/Osama_ws/src/mycobot_R6A`

**État robot connu :** pose de remise, pince ouverte. Ne pas supposer que cette
pose est encore actuelle à la prochaine session : relire les angles avant tout
mouvement.

## Objectif confirmé

L'objet peut être placé n'importe où dans la zone délimitée par les quatre
ArUco, sous réserve de la portée du bras et de la zone réellement enseignée.
Le système doit redétecter l'objet, recalculer sa position dans `base_link`,
adapter les angles articulaires appris, saisir, puis effectuer la remise.

## Architecture correcte

```text
Arducam -> centre objet (HSV aujourd'hui, YOLO custom possible)
         -> intrinsèque cam_0
         -> extrinsèque eye-to-hand caméra->base FIXE
         -> XYZ objet dans base_link

4 ArUco -> frontière géométrique de sécurité LIVE
         -> ils ne détectent pas l'objet
         -> ils ne remplacent pas l'extrinsèque

XYZ base -> interpolation de démonstrations -> send_angles uniquement
```

La planche ArUco peut glisser sur le même plan horizontal. La caméra doit rester
rigide par rapport à la base robot. Un changement de hauteur/inclinaison de la
planche ou un déplacement de la caméra exige une nouvelle calibration adaptée.

## Travail terminé

- `scripts/adaptive_pick_by_demo.py` créé et corrigé :
  - extrinsèque par défaut :
    `training/calibration/arducam_extrinsic_handeye.yaml` ;
  - détection balle multi-images sur `/camera/image_raw` ;
  - quatre IDs ArUco 19/23/25/26 obligatoires ;
  - frontière ArUco reconstruite en direct dans `base_link` ;
  - stabilité des tags exigée, dispersion maximale 3 px ;
  - cible refusée hors frontière ou trop près du bord ;
  - apprentissage transactionnel approche/pick ;
  - interpolation IDW en angles, sans `send_coords` ;
  - aucune extrapolation hors enveloppe des démonstrations ;
  - dry-run par défaut ; confirmation explicite pour le réel ;
  - re-détection avant descente et retrait de secours en cas d'échec.
- `scripts/live_aruco_geometry.py` et ses tests sont présents.
- Guide : `docs/ADAPTIVE_PICK_BY_DEMO.md`.
- Tests validés :
  - `19/19` dans `tests/test_adaptive_pick_by_demo.py` ;
  - `8/8` dans `tests/test_live_aruco_geometry.py` ;
  - compilation Python OK.

## Dernière validation LIVE, sans mouvement

La capture ROS/Arducam en lecture seule a réussi :

- balle stable : pixel `(162.6, 155.6)` ;
- position calculée : `(X,Y,Z) = (0.3633, 0.2131, 0.0335) m` ;
- ArUco vus : `[19, 23, 25, 26]` ;
- dispersion maximale : `0.58 px` ;
- frontière calculée dans la base :
  - `(0.0906, 0.2858)` ;
  - `(0.1031, -0.0674)` ;
  - `(0.4885, -0.0826)` ;
  - `(0.5206, 0.2748)`.

La transaction produite était seulement une sonde temporaire :
`/tmp/adaptive_pick_live_probe_v2.json.pending`.

## Ce qui n'est pas terminé

- Aucun dataset réel `scripts/adaptive_pick_demos.json` n'a encore été validé.
- Aucune commande de mouvement robot n'a été envoyée pendant cette correction.
- Il faut au minimum trois démonstrations synchronisées et non collinéaires ;
  cinq à neuf points donnent une couverture plus sûre de la table.
- Les anciennes poses de `scripts/pick_place_positions.json` ne doivent pas être
  importées silencieusement sans associer chaque pose à l'observation objet de
  la même démonstration.
- La remise automatique après le pick adaptatif n'est pas encore intégrée dans
  `adaptive_pick_by_demo.py`. Les poses `handover_approach` et `handover` sont
  déjà enregistrées.
- L'ouverture sur détection de main doit utiliser un vrai modèle YOLO possédant
  une classe `hand`, une ROI fixe sous la pince et plusieurs frames stables.
  `yolov8n.pt` COCO n'a pas de classe main : ne pas ouvrir sur la classe
  `person` par défaut.

## Reprise recommandée

1. Vérifier visuellement la scène, l'arrêt d'urgence et la pose réelle du bras.
2. Démarrer ou vérifier `dream_multicam.launch.py` et `bridge_tour`.
3. Ouvrir la première démonstration, sans mouvement automatique :

   ```bash
   cd /home/genji/Osama_ws/src/mycobot_R6A
   .venv/bin/python scripts/adaptive_pick_by_demo.py --begin-live --name point-1
   ```

4. Montrer manuellement l'approche puis la prise et capturer :

   ```bash
   .venv/bin/python scripts/adaptive_pick_by_demo.py \
     --capture-approach --read-current-angles
   .venv/bin/python scripts/adaptive_pick_by_demo.py \
     --capture-pick --read-current-angles
   ```

5. Répéter à au moins deux autres positions non collinéaires.
6. Vérifier le dataset puis faire uniquement un plan sec :

   ```bash
   .venv/bin/python scripts/adaptive_pick_by_demo.py --show
   .venv/bin/python scripts/adaptive_pick_by_demo.py --plan-live
   ```
> Mise à jour 28/04 (PM) : test cheap cam0+cam3 fait. Signal clair : **cam3 utile mais extrinsèques approximatives load-bearing**. Plan v3 = **calibrer cam3 avant retrain**. Les résultats détaillés sont dans CHANGELOG 1.13.0.

1. **[ROUGE] Calibrer cam3** :
   - Intrinsèques : chessboard OpenCV (~5 min, donne fx, fy, cx, cy spécifiques à cam3)
   - Extrinsèques : soit mesure physique au mètre + équerre, soit PnP sur 1 image de chessboard placée sur la base du robot, soit PnP sur les détections proximales du checkpoint v1 (link1/link2 à 100 % détection sur cam0 → applicable à cam3)
2. **[ROUGE] Calibrer cam0** par la même occasion (vérification de fx=610) — 5 min de plus.
3. **[ROUGE] Refactor `training/dream/convert_to_ndds.py`** :
   - `REAL_CAMERA_INTRINSICS` devient un dict `{cam0: K0, cam3: K3}`
   - Update `REAL_CAMERA_TRANSFORMS["cam3"]` avec les valeurs calibrées
   - Utiliser le bon K par cam dans `convert_real()`
4. **[ROUGE] Régénérer** `real_cam0_v3` + `real_cam3_v3` avec les bonnes annotations.
5. **[ROUGE] Build `mixed_v3`** : même structure (2K cam0 ×3 + 2K cam3 ×3 + 6K synth = 18K).
6. **[ROUGE] Retrain 50 epochs** (au lieu de 25 — la val loss n'avait pas plateauté à e25 sur v2). Output : `training/checkpoints_dream/vgg_mixed_v3/`.
7. **[ROUGE] Cible** : ≥ 50 % cam0 + ≥ 50 % cam3 simultanément, sans le trade-off observé en v2.
8. **[JAUNE] Si v3 dépasse 50 %** → augmenter dataset (capture poses bras-étendu sur les 2 caméras) puis retrain v4 → cible 70 %.
9. **[JAUNE] Vérifier collecte 30K synth v2** dans `/tmp/dream_data/synthetic_50k_v2/` — utiliser le worlds `randomized_v2.sdf`.
10. **[VERT] Tester l'inférence DREAM en sim Gazebo** (`pick_and_place.launch.py`) avec le checkpoint v1 actuel (toujours le meilleur sur cam0).
11. **[VERT] Bench test robot réel** une fois détection ≥ 70 %.

7. Ne lancer `--execute` qu'après inspection du plan et d'abord près d'une
   démonstration connue, à vitesse lente.

## Détails à ne pas oublier

- Pi/bridge observé : `192.168.223.59:5005`.
- Avec le dashboard actif, utiliser ROS `/to_robot` et `/from_robot`, pas une
  seconde connexion TCP directe.
- Utiliser `.venv/bin/python` pour le live : OpenCV système 4.6 a provoqué un
  crash ArUco ; le venv utilise OpenCV 5.
- `workspace_markers.yaml` contient encore une incohérence documentaire
  `marker_size_m: 0.080` contre commentaire `50 mm`. La frontière actuelle
  utilise les centres et n'utilise pas cette taille, mais elle devra être
  mesurée/corrigée avant un futur PnP par coins.
