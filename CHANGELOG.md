# Changelog

Toutes les modifications notables de ce projet sont documentées dans ce fichier.

Le format est basé sur [Keep a Changelog](https://keepachangelog.com/fr/1.0.0/),
et ce projet adhère au [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

---

## [Non publié]

### Ajouté — dashboard : vues « Servos du bras » et « Scène Gazebo » (02/12)

- **Vue « Servos du bras »** (`#/servos`), équivalent web de `scripts/servos_gui.py` : ON fixe les
  servos (`power_on`), OFF les relâche (`power_off`) après une confirmation, focus sur « Annuler ».
  L'état n'est affiché qu'après l'accusé de la Pi (« OK: moteurs allumés / relâchés »). La pose est
  lue à l'ouverture (`get_angles`) ; tant que la Pi se tait, nouvelle tentative toutes les 5 s, et
  ON / OFF restent désactivés.
- **Vue « Scène Gazebo »** (`#/scene`), équivalent web de `sim_scene_panel.py` : services Trigger
  `/real_table/randomize` et `/real_table/pick`, état lu sur `/real_table/control_state` (message,
  position du bac, journal des étapes). Commandes bloquées pendant un mouvement et après une prise
  jusqu'au randomize suivant ; « Hors ligne » après 10 s sans état, avec la commande de lancement.
- `RosClient.callService` (appel de service ROS par rosbridge) et `RobotService.setServos`. Le faux
  rosbridge répond à `power_off`, simule la scène et accepte `MOCK_ROS_PORT`.
- Styles partagés dans `styles.scss` : `.btn-danger`, variantes de `.tag`, journal `.log`.
  59 tests unitaires. Vérifié dans Chrome contre le faux rosbridge seulement.

### Ajouté — dashboard : envoi de la position de l'outil (02/12)

- **Vue « Pilotage du bras »** (ex-« Pilotage articulaire ») : deux onglets qui partagent la
  vitesse, le journal et « Position home ». « Angles des axes » est inchangé. « Position de
  l'outil » règle X, Y, Z (mm) et RX, RY, RZ (°) et les envoie par `send_coords`, en trajectoire
  linéaire (`mode` 1, défaut) ou angulaire (`mode` 0).
- Les champs cartésiens partent de la position lue (`get_coords`) : l'envoi est bloqué avant une
  première lecture. Après un envoi dans un onglet, l'autre est signalé comme désynchronisé.
- Un avertissement sous le bouton rappelle que `send_coords` répond `OK` même quand le bras manque
  sa cible (mesuré le 20/08/2026). Vérifié contre le faux rosbridge seulement.
- **« Tout à 0° » envoie directement** les six axes à 0° (`send_angles`, à la vitesse choisie)
  au lieu de seulement remettre les curseurs à zéro. 32 tests unitaires.

### Ajouté — dashboard web Angular de pilotage du robot (20/11)

- **`dashboard/`** : interface web centrale (Angular 21), reliée à ROS 2 par le WebSocket de
  rosbridge (port 9090). Elle publie le même JSON que les autres interfaces sur `/to_robot` et
  affiche les réponses de la Pi reçues sur `/from_robot`. Aucun nouveau topic.
- **Pilotage articulaire** : six axes avec butées vérifiées avant l'envoi, vitesse 20 par
  défaut, bouton « Lire la pose actuelle » (`get_angles`). Au démarrage, les curseurs sont à 0°
  et non à la pose réelle du bras : la lire avant tout envoi.
- **`RobotService`** expose `send_angles`, `send_coords`, `go_home`, `go_zero`, `power_on`,
  `get_angles` et `get_coords`. **Volontairement absents** : `power_off`, `emergency_stop` et la
  commande texte `stop`, qui appellent `release_all_servos()` (le bras tombe), ainsi que la pince
  (aucune n'est montée).
- **Ajout d'un écran** : une entrée dans `dashboard/src/app/views/views.ts` génère le menu, la
  route et la carte d'accueil. Procédure pas à pas dans `dashboard/procedure.html`.
- **Faux rosbridge** (`npm run mock:ros`) qui répond comme `bridge_pi_simple.py`, pour développer
  sans ROS ni robot. 26 tests unitaires (`npm test`).
- **Testé sur le robot réel le 20/11 : le pilotage en angle (`send_angles`) fonctionne.** Les
  autres commandes (`send_coords`, `go_home`, `go_zero`) n'ont pas été confirmées. Hors connexion, aucune commande n'est mise en file
  d'attente. Avec la téléopération ouverte, arrêter `mycobot_teleop.py` : son
  `trajectory_to_robot_bridge` publie jusqu'à 15 Hz sur `/to_robot` et écraserait les commandes.

### Documentation — spécification et rapport du tri à quatre objets mis à jour (30/10)

- **`FOUR_OBJECT_SORTING_SPECIFICATION.docx`** : annexe E (plan et critères depuis le dépôt de la
  PR #25 le 11/10 : reconstruction du 16/10, données, Runs A/B/C, mesures fixées d'avance,
  évaluation au format de l'article, mode verrouillé recalculable, E.9 « pas encore fait »).
- **Nouveaux** : `FOUR_OBJECT_SORTING_SPECIFICATION_FR.docx` (traduction intégrale) et les versions
  HTML des deux (`FOUR_OBJECT_SORTING_SPECIFICATION.html`, `…_FR.html`).
- **`FOUR_OBJECT_SORTING_REPORT{,_FR}.{docx,html}`** : addendum du 30/10, §44–58 (déroulé
  manuel avec les commandes exactes, résultats étape par étape) et une référence « ce qui n'est
  pas encore fait », point par point en accord avec E.9.

### Ajouté — remise à zéro exacte par pièce en mode verrouillé (29/10, test A en cours)

- **`scripts/gz_systems/state_reset.py`**, **`StepLock.snapshot` / `start_from`**,
  **`eval_smolvla_tri_sort.py --reset-from`**, **`eval_tri_seed.sh RESET_FROM=`**,
  **`repeat_eval_gui.sh <run> [pièce]`** (recalcul d'une pièce seule depuis l'instantané du lot) ;
  `tri_yolo.launch.py state_reset:=true` (moteur DART nommé, système chargé avant la physique).
- Démarrage verrouillé (pause, robot au temps 0, blocs de 100 pas sans file d'attente), renvois
  des requêtes perdues, commandes envoyées 3 fois (abonnements BEST_EFFORT des contrôleurs).

### Ajouté — évaluation Gazebo reproductible au bit près (29/10)

- **`scripts/step_lock.py`** et **`eval_smolvla_tri_sort.py --step-locked`** : Gazebo n'avance
  que par blocs exacts de pas, commandes envoyées en pause, observations sur les instants caméra,
  PyTorch déterministe, empreinte sha256 par pièce. Sans le drapeau, comportement inchangé.
- **`eval_tri_seed.sh`** : `STEP_LOCKED=1` (démarrage en pause, robot au temps 0), `VIEWER=1`
  (serveur sans fenêtre + fenêtre spectatrice), `RECORD=1` (journal d'états Gazebo).
- **`sim_grasp.launch.py` / `tri_yolo.launch.py`** : arguments `gui_client`, `gz_extra_args`,
  `run_on_start` (défauts inchangés).
- **`scripts/compare_runs.py`**, **`scripts/play_eval_gui.sh`** ; **`repeat_eval_gui.sh`** passe
  à la fenêtre spectatrice et à la comparaison par empreinte.

### Ajouté — `scripts/repeat_eval_gui.sh` (28/10)

- Rejoue une graine d'un lot d'évaluation comme le lot l'a fait (mêmes point de reprise, graine,
  pièces dans le même ordre, réglages), fenêtre Gazebo ouverte, puis `failure_modes.py` et la
  comparaison pièce par pièce avec l'original, fenêtre toujours ouverte. Ex. : la seule réussite
  hors distribution du Run B 20k, graine 17, pavé jaune (2e pièce).

### Modifié — `eval_tri_seed.sh` : fenêtre Gazebo laissée ouverte (28/10)

- Avec `HEADLESS=false`, la scène reste ouverte après l'évaluation, simulation en marche, jusqu'à
  la fermeture de la fenêtre Gazebo (ou Ctrl+C) ; `KEEP_GUI=0` la ferme tout de suite. Sans fenêtre,
  rien ne change.

### Ajouté — Run B 20k dans Gazebo au format de l'article (28/10)

- **`scripts/paper_table.py`** : tableau saisie / dépose / dépose après saisie (conditionnelle,
  comme l'article), en / hors distribution et ensemble, intervalles de Wilson, modes d'échec dont
  « never closed ».
- Run B 20k, 80 pièces : en distribution 57,5 / 55,0 / 95,7 %, hors distribution 5,0 / 2,5 / 1 sur 2,
  ensemble 31,2 / 28,8 / 92,0 % ; 34 des 40 échecs hors distribution sont des « memorised spot »,
  aucun « never closed ». Détail dans `SESSION_RESUME.md`.

### Ajouté — évaluation en distribution rejouant l'enregistrement, jeu centré sur la saisie (27/10)

- **`eval_tri_seed.sh`, `PREPLACE=1`** : pour une graine 1001-1400, remet les mêmes pièces
  pré-placées (`preplace_pieces.py`, déterministe), vérifie le placement contre le `preplaced.json`
  de l'enregistrement (`PREPLACE_REF`, défaut `/workspace/tri_sort_B`) et n'évalue que la cible,
  depuis le départ aléatoire de l'enregistrement.
- **`open_loop_check.py --before-close 30 25 20 15 10`** : segments qui partent ces nombres
  d'images avant la fermeture enregistrée de chaque épisode (200 segments sur 91-100, fermeture
  dans chacun). Résumé : `chunks_with_predicted_close`.
- **`probe_protocol.yaml`**, `run_c_final_report.amendment_27_10` : ce jeu devient la comparaison
  décisive du point de saisie (Run C 10000 contre Run B 20k et Run B 10k), règle de la phrase,
  note sur les calendriers de taux.

### Corrigé — pilote Kaggle : points gardés dès leur enregistrement (27/10)

- **`smolvla_kaggle_driver.py`, `prune_checkpoints`** : les poids d'un pas multiple de
  `KEEP_EVERY` sont copiés dans `kept/<pas>` dès que ce pas devient `last`, et non plus seulement
  à l'élagage. Avant, une session coupée avant l'enregistrement suivant (Run C session 1, 5 000)
  ou le dernier pas d'un entraînement (10 000) n'arrivaient jamais dans `kept/`. Copie par nom
  temporaire. Testé hors GPU sur des dossiers factices (ancien pilote : `kept/002500` seul ;
  nouveau : 2 500, 5 000, 7 500, 10 000).
- **`smolvla_tri_sort_runC_aux_10k.ipynb`** : cellule du pilote mise à jour, consignes de la
  session 2 et liste des fichiers à récupérer.

### Ajouté — Run C 5000 contre Run B 5k, rapport final fixé d'avance (27/10)

- **`probe_protocol.yaml`** : `follow_up_27_10.matched_samples_run_b_5k` (échantillons égaux :
  Run C plus proche sur bout, articulations et pince ; point de saisie non tranché) et
  `run_c_final_report` (contenu obligatoire et règle de la phrase « meilleures saisies »).

### Ajouté — Run C : contrôle de mi-parcours, verdict « continuer » (27/10)

- **`probe_protocol.yaml`**, `run_c_midway_checkpoint.result` : sonde du connecteur meilleure que
  smolvla_base sur les trois caméras (20,7 / 20,7 / 19,4 mm contre 32,0 / 38,8 / 38,6) ; échange
  d'images +68,3 mm [+25,2 ; +109,0] et part donneur +26 % [+3 ; +49]. Aucun critère d'arrêt.
- **`probe_features.py --batch`** : taille de lot réglable (défaut 8 inchangé).
- **`scripts/aux_head_probe.py`** : la tête auxiliaire figée sur les dispositions de sonde, entrée
  comme à l'entraînement (caméras haut, droite, gauche). Run C 5000 : 19,8 mm de médiane.
- **`scripts/open_loop_within20.py`** : part des segments dont la fermeture prédite tombe à moins
  de 20 mm de la fermeture enregistrée, écart apparié par rééchantillonnage d'épisodes.
- **`probe_protocol.yaml`**, `run_c_midway_checkpoint.follow_up_27_10` : Run C 5000 contre Run A
  15k / 20k et Run B 20k en boucle ouverte (aucune amélioration mesurable des saisies), validité
  de la sonde (passée sur 3 caméras), sommes SHA-256 du point de reprise.

### Corrigé

- **`probe_fit.py`** : le verdict parcourait la liste d'encodeurs du 18/10 au lieu de
  `--encoders` et plantait (KeyError) avec tout autre encodeur.

### Modifié — Run C : session 1 de 10,25 h, pas comptés après reprise, passation (25/10, soir)

- **`SESSION_HOURS = 10.25`** : la session 1 tient dans le quota restant (11 h 29) avec ~1 h de
  marge ; ~5 600 pas à 6,5 s. Session 2 après la remise à zéro du 31/10.
- **Pilote, correction** : après une reprise, la barre de progression de LeRobot repart de 1 et,
  à partir du pas 1 000, le pilote y lisait le numéro de pas (1, 2, 3… au lieu de 5 501…). Il
  ajoute désormais le pas de reprise ; sans cela, les conditions d'arrêt des pas 1-100 se
  seraient appliquées au début de la session 2. Testé sur trois lignes de journal.
- **`probe_protocol.yaml`** : `run_c_midway_checkpoint` (session 1 arrêtée avant 5 000 : le
  contrôle de mi-parcours porte sur le point de reprise le plus récent, pas sur `kept/002500`).
- **`SESSION_RESUME.md`** : passation de la session 2 (autre compte Kaggle possible).

### Ajouté — Run C : tête figée, conditions d'arrêt, carnet d'entraînement (25/10)

- **Préparation sur T4** (25/10, 09:49-10:15 Paris) : les cinq contrôles passent. **λ = 0,3**
  (exact 0,272), recouvrement 2/60, reprise correcte, tête rechargée depuis le point de reprise,
  chargement comme en évaluation.
- **Défaut trouvé** : au taux de 1e-3, le premier pas d'Adam déplace la sortie de la tête
  d'environ 100 unités normalisées (184 320 entrées, |x| moyen 3,5) ; perte auxiliaire de 0,13 à
  10 216, 15 mises à jour sur 17 sautées, échelle fp16 tombée à 2.
- **Pilote** : `aux_head_frozen` garde la tête à son démarrage à chaud (ni gradient, ni groupe
  d'optimiseur) et vérifie à chaque point de reprise qu'elle est identique à
  `aux_head_init.safetensors`. `guards` arrête l'entraînement si : perte auxiliaire > 1 avant le
  pas 50 ; plus de 5 mises à jour sautées sur les 100 premières ; échelle fp16 < 1024 après le
  pas 100 ; tête modifiée. Testé : cinq scénarios sur un faux entraîneur, tête figée sur une
  politique factice (aucun gradient sur la tête, gradients vers l'encodeur, écart de 1e-6 détecté).
- **`training/smolvla_kaggle/smolvla_tri_sort_runC_aux_10k.ipynb`** : Run C, lot 30 = 6 x 5,
  10 000 pas, λ 0,3, tête figée, poids gardés tous les 2 500 pas, contrôle final de la tête.
- **`config/probe_protocol.yaml`** : `run_c_settings` (démarrage à chaud, λ, tête figée, options
  écartées : taux ~1e-8 non testé ; traits normalisés, candidat Run D ; conditions d'arrêt).

### Ajouté — Run C : carnet de préparation Kaggle et jeu `mycobot-tri-sort-c-400` (25/10)

- **Démarrage à chaud de la tête auxiliaire** (CPU, conteneur) : 1 200 trames du lot B,
  381 épisodes ; erreur par épisode tenu à l'écart **65,7 mm** en médiane (p90 122,5 mm), contre
  **133,8 mm** pour la position moyenne de chaque pièce. Par pièce : cube_rouge 62,7,
  pave_jaune 83,5 (p90 158,9, au-dessus de son plancher), cylindre_vert 56,9, cube_bleu 63,7 mm.
  Pour pave_jaune et cylindre_vert, la régularisation retenue est la plus faible de la grille (0,01).
- **`training/smolvla_kaggle/smolvla_runC_prep_t4.ipynb`** : sur un T4, contrôle
  `meta/SHA256SUMS`, calibration de λ (10 lots de 6, graine 1001), recouvrement avec les trames du
  démarrage à chaud (seuil 0,05, fixé avant), contrôle de reprise avec la tête au λ calibré,
  chargement du point de reprise comme en évaluation Gazebo. PASS/FAIL par étape, tout dans
  `/kaggle/working/runc_prep_results.json`.
- **Jeu `mycobot_tri_sort_C_s1001_1401.zip`** (1 224 228 796 octets) : le zip du Run B
  octet pour octet, plus `aux_labels.npz`, `aux_head_init.safetensors`, `aux_warm_start.json`,
  `aux_warm_start_index.npz` (indices des 1 200 trames, 10 Ko) et `SHA256SUMS`. Nouveau jeu
  Kaggle, le jeu du Run B reste tel quel. `aux_features.npz` (442 Mo) n'est pas envoyé.
- **`RUNNING.md`** : démarrage par Docker Desktop (le `dockerd` lancé à la main n'existe plus sur
  ce PC depuis le 16/10) et limites du conteneur avant tout calcul SmolVLA sur CPU.

### Ajouté — Run B : jeu de 400 dispositions et carnet Kaggle (24/10)

- **`training/smolvla_kaggle/smolvla_tri_sort_runB_frozen_20k.ipynb`** : Run A à l'identique
  (mêmes arguments de `lerobot-train`, vérifié), sur le jeu `local/mycobot_tri_sort_B_s1001_1401`
  (400 épisodes, une disposition chacun, 71 059 trames). Le pilote embarqué est celui du dépôt,
  octet pour octet.
- **Pilote** : `expect_episodes` / `expect_frames` ; il s'arrête avant l'entraînement si le jeu
  joint sur Kaggle n'a pas exactement ce nombre d'épisodes et de trames (testé sur CPU).
- **Lot B** : graine 1234 écartée (sa première prise rate de la même façon à chaque
  enregistrement, la scène étant déterministe ; deux épisodes là où le contrôle n'en admet
  qu'un), remplacée par la graine 1401 ; dossier renommé, non supprimé.

### Ajouté — Run C : tête auxiliaire de position, démarrage à chaud, calibration de λ (19/10, soir)

- **`scripts/build_aux_labels.py`** : positions x, y des quatre pièces par trame (par `index` du
  jeu), écrites dans `meta/aux_labels.npz` ; non-cible : position de départ (masquée si elle a
  bougé de plus de 5 mm) ; cible : départ avant la première commande de fermeture, arrivée à
  partir d'1 s après le relâchement, masquée entre les deux. Testé sur le lot B 1001-1050 :
  0 écart avec les fichiers d'épisode, les 3970 trames où la pince tient la pièce sont masquées.
- **`scripts/aux_warm_start.py`** : ridge de la sonde (`probe_fit.ridge`) sur les sorties du
  connecteur de smolvla_base gelé, par pièce, erreur estimée par 5 plis par épisode à côté de
  `floor_mean` ; replié en tête linéaire (`meta/aux_head_init.safetensors`), qui reproduit la
  ridge à 6e-9.
- **Pilote Kaggle** (note de conception D1-D6) : tête linéaire sur le connecteur des trois
  caméras, hors du module de la politique (`pretrained_model/aux_head.safetensors` à chaque point
  de contrôle, rechargée à la reprise) ; perte = action + λ × MSE masquée, normalisée sur tout le
  lot pour que l'accumulation reste exacte ; groupes d'optimiseur vision (`lr_vision`), connecteur
  + expert (base), tête (`lr_head`). Modes `auxfeatures` (caractéristiques gelées des trames
  d'entraînement) et `auxcalibrate` (normes de gradient des deux pertes sur la vision ; graine
  + 1 et part des trames déjà ajustées rapportée, car avec la même graine l'échantillonneur rendait
  les trames du démarrage à chaud). `meta/` toujours recopié depuis la source au démarrage.

### Corrigé — contrôle d'accumulation du pilote Kaggle (19/10, fin d'après-midi)

- L'état de l'optimiseur sauvé par `accumcheck` va dans `/tmp` et est effacé même en cas
  d'échec (il restait 1,5 Go dans la sortie Kaggle après un épuisement mémoire) ; le tableau
  affiche l'écart de mise à jour du plancher à côté de celui de l'accumulation.
- `smolvla_runC_checks_t4.ipynb` : par défaut l'accumulation seule, lot 6 contre 2 × 3 (le lot 8
  épuise la mémoire au pas 2 ; la reprise a passé sur T4 le 19/10).

### Ajouté — facteur d'échelle fp16 sauvé à chaque reprise ; zombies du conteneur (19/10, soir)

- **Pilote Kaggle** : le lanceur écrit l'état du facteur d'échelle fp16 (`GradScaler`) dans
  `training_state/grad_scaler.json` à chaque point de contrôle (avant les fichiers de LeRobot,
  `scheduler_state.json` reste le marqueur de complétude) et le restaure avant la première mise à
  jour d'une reprise ; LeRobot ne le sauvait pas, il repartait à 65536. `resumecheck` rapporte
  l'état des deux points de contrôle finaux et les mises à jour sautées par session.
- **`scripts/reap_children.py`** : lance une commande en « child subreaper » ; les processus
  qu'elle rend orphelins sont récoltés au lieu de rester zombies sous le PID 1 de
  gazebo_to_lerobot (`sleep infinity`, qui ne récolte jamais : 1052 zombies, ~10 par graine).
  À utiliser pour `record_tri_batch.sh`.
- `config/probe_protocol.yaml`, `layer_probe` : résultat consigné (couche 6 la meilleure, sous la
  borne sur une caméra seulement ; couches 4 et 8 sur aucune ; encodeur entier).

### Ajouté — Run C : accumulation de gradient, reprise vérifiée, sonde par couche (19/10, après-midi)

- **`training/smolvla_kaggle/smolvla_kaggle_driver.py` restauré** (perdu avec le crash WSL, les
  carnets y renvoient), repris du carnet memcheck, avec :
  - **accumulation de gradient** (`micro_batch` → `SMOLVLA_MICRO_BATCH`) : lerobot-train charge
    le lot entier, le lanceur fait avant/arrière par micro-lots puis un seul pas d'optimiseur ;
    chaque micro-lot pèse sa part des pas d'action non masqués (la perte SmolVLA est une moyenne
    sur ceux du lot entier), donc le gradient sommé est celui du lot entier ; pas, calendrier de
    LR, points de contrôle et journaux restent comptés en lots entiers ;
  - mode **`accumcheck`** : à chaque pas, depuis les mêmes poids, optimiseur, calendrier et
    facteur d'échelle fp16, même lot, même bruit et mêmes temps : lot entier (deux fois : plancher)
    contre lot accumulé ; règle fixée avant tout passage GPU (`CHECK_LIMITS`) ;
  - mode **`resumecheck`** : la même course d'un trait, puis coupée (SIGINT) et reprise depuis sa
    sortie rattachée en entrée, comme entre deux sessions Kaggle ;
  - **correction** : un point de contrôle n'est complet que si les cinq fichiers de
    `training_state` existent ; une session coupée pendant une sauvegarde laissait un point de
    contrôle partiel que la session suivante tentait de reprendre (plantage, vu sur CPU) ;
  - une session lancée sur une course déjà terminée le dit au lieu d'échouer ; une ligne signale
    toute mise à jour sautée par le facteur d'échelle fp16 ; le pas est lu dans le champ `step:`
    sous 1000 (la barre tqdm repart de 1 après une reprise).
- **`smolvla_runC_checks_t4.ipynb`** : les deux contrôles sur T4 (lot 8 contre 2 × 4, puis
  200 pas à 2 × 6 coupés après le pas 101 et repris). Pas encore lancé.
- `probe_features.py --layers` (sortie des couches de l'encodeur de vision, avant
  `post_layernorm`), `probe_fit.py --layers ... --layer-test` (verdict de l'addendum `layer_probe`).
- `config/probe_protocol.yaml` : addenda **`layer_probe`** (règle fixée avant les mesures) et
  **`run_c_midway_stop`** (arrêt de Run C entre ses deux sessions si l'encodeur localise moins
  bien que smolvla_base ou si la politique n'utilise plus les images).

### Ajouté — mesure mémoire T4 pour Run C, porte de Run C (19/10)

- **`training/smolvla_kaggle/smolvla_runC_memcheck_t4.ipynb`** : le carnet de Run A en mode
  `benchmark`, avec le gel de Run C (`FREEZE = "runC"` : vision + connecteur + expert entraînés,
  couches de langage gelées, 198,1 M paramètres entraînables), 30 pas, précision mixte ; le
  tableau ajoute `mem_gb` (pic alloué par PyTorch). Testé sur CPU dans le conteneur. Première
  version (lots 16 / 20 / 24) : mémoire épuisée dès le lot 16 sur Kaggle ; lots ramenés à
  4 / 6 / 8, avec `expandable_segments` comme la course 36k.
- **`config/probe_protocol.yaml`, addendum `run_c_gate`** : un point de contrôle de Run C ne va
  dans Gazebo que si son encodeur localise mieux que smolvla_base (sonde linéaire, connecteur,
  image entière, ≤ 25,6 / 31,0 / 30,9 mm sur 2 caméras sur 3) **et** si l'échange d'images
  déplace encore sa saisie (décalage du point de fermeture et hausse de la part « plus près du
  donneur », bornes basses des IC 95 % au-dessus de 0). Erreur de la tête auxiliaire rapportée en mm.
- `open_loop_compare.py` donne la part des fermetures plus près du donneur et sa variation
  appariée (bootstrap par épisode).

### Ajouté — un épisode par disposition, pièces pré-triées ; test d'échange d'images (18/10)

- **`PREPLACE=1 record_tri_seed.sh`** (et `record_tri_batch.sh`) : une seule pièce enregistrée
  par disposition, la cible `PIECES[graine % 4]` ; `preplace_pieces.py` pose d'abord 0 à 3 des
  autres pièces dans leur bac (`default_rng([graine, 1])`, jamais la cible), vérifie qu'elles y
  reposent et que rien d'autre n'a bougé, sinon la graine n'est pas enregistrée.
- `record_tri_sort.py` écrit dans chaque `ep_*.json` les positions Gazebo des quatre pièces et des
  quatre bacs au début et à la fin de l'épisode (`gazebo_poses_start` / `_end`) et le
  pré-placement ; métadonnées seulement, jamais une entrée de la politique.
- `verify_preplaced_batch.py` : contrôle d'un lot (épisode complet, cible, pièces pré-triées dans
  leur bac du début à la fin, rien de déplacé, consigne et nombre d'épisodes du jeu converti).
- `convert_tri_sort.sh` : graines à 4 chiffres, `STAGE` / `TRAIN_SEEDS` / `SKIP_RLDS`, et les
  dispositions de la sonde (5001-5800) exclues comme les graines réservées.
- `record_tri_seed.sh` s'arrête aussitôt sur une graine que l'échantillonneur de scène ne sait
  pas résoudre, au lieu d'attendre le chien de garde de 75 min.
- **`open_loop_check.py --swap-images`** : chaque épisode reçoit les images de l'épisode de la
  même pièce sur la graine suivante, avec son propre état et sa consigne ; chaque tronçon qui
  ferme la pince donne sa distance à la saisie enregistrée de l'épisode et à celle du donneur.

### Ajouté — test de recadrage de la sonde (18/10)

- **`probe_features.py --crop`** et **`probe_fit.py --crop --encoders`** : recadrage fixe de
  chaque caméra sur la table avant l'encodeur (le redimensionnement avec marges de la
  politique suit), plancher pixels recalculé sur les mêmes recadrages, verdict du test de
  recadrage (`probe_protocol.yaml`, `crop_test`, figé dans 67a3d4ac avant tout calcul).
- Résultat (smolvla_base, linéaire sur le connecteur, médiane / p90) : dessus 28,5 / 72 mm,
  gauche 30,5 / 74, droite 30,0 / 72, contre 32 / 79, 39 / 86, 39 / 83 en image entière.
  Plancher pixels recadré 46 / 40 / 40 mm. **Échec** du critère : 28,5 mm > 20 mm (bat
  bien le plancher de 38 %).

### Ajouté — modes d'échec par pièce ; corrigé — sonde MLP sur 8 entrées (18/10)

- **`scripts/failure_modes.py`** : un mode d'échec par pièce d'une évaluation Gazebo (trié ;
  saisi non posé ; jamais fermé ; fermé en l'air ; emplacement mémorisé ; mauvais endroit ;
  raté de près), plus « poussé » ; écrit `failure_modes.json`. Vérifié sur les évaluations
  36k@36k graine 21 et 13/10 graine 11 : mêmes lectures que `grasp_spots.py`.
- **`probe_fit.py`** : la PCA de la sonde MLP demandait 256 composantes sur le plafond à
  8 entrées ; elle est bornée à la largeur de l'entrée. Trouvé par un essai à blanc avant la
  vraie sonde, aucun résultat n'en dépendait.

### Ajouté — comparaison appariée des boucles ouvertes (18/10)

- **`scripts/open_loop_compare.py`** : compare des sorties de `open_loop_check.py` à un point
  de référence, tronçon par tronçon (épisode, départ) ; différence des médianes et intervalle
  à 95 % par bootstrap qui tire des épisodes entiers (les tronçons d'un épisode partagent sa
  disposition). Le point de fermeture n'est comparé que là où les deux points ferment.

### Corrigé — rendu de la sonde : images en retard d'une disposition (17/10)

- **`probe_render.py`** : au test sur 5 dispositions, chaque image montrait la
  disposition **précédente** (les quatre couleurs tombaient sur les positions
  k−1). Le moteur de rendu prend un déplacement en compte 0,1 à 1,1 s de temps
  simulé plus tard, et une image horodatée après le déplacement peut encore
  montrer l'ancienne scène. Une image ne compte plus qu'une fois que la caméra
  du dessus montre la couleur de chaque pièce à son centre projeté ; les
  caméras latérales sont prises à partir de cet horodatage. Une disposition non
  vue en 5 s est écartée et comptée (`stale.jsonl`).
- Les positions des bacs, statiques, sont lues sur `pose/info` :
  `dynamic_pose/info` ne les donne pas (`KeyError: 'bac_rouge'`).
  `set_pose_vector` déplace bien les bacs statiques (vérifié).
- `probe_protocol.yaml` décrit ce critère ; aucun résultat de sonde n'existait.
- Une graine que l'échantillonneur `tri_scene` ne sait pas résoudre (5515 :
  « could not sample a valid sorting scene ») arrêtait tout le rendu, à 514
  dispositions sur 800. Elle est maintenant écartée et notée dans
  `unsampleable.jsonl`. Rendu complet : **799 dispositions**, aucune écartée
  pour image périmée, dérive maximale 0,0 mm.

### Ajouté — sonde de l'encodeur SmolVLA, protocole figé avant tout essai (17/10)

- **`config/probe_protocol.yaml`** : 800 dispositions (graines 5001-5800),
  sondes linéaire et MLP, validation croisée par disposition, plancher
  (moyenne, pixels bruts) et plafond (position image vraie), résultats par
  caméra, seuils de décision « endommagé / amélioré » fixés avant les essais.
- **`probe_render.py`** (rendu des dispositions dans une seule session Gazebo),
  **`probe_features.py`** (jetons du connecteur et sortie de la tour vision, poids
  de l'encodeur échangés dans une même politique), **`probe_fit.py`** (sondes,
  bootstrap, verdict).
- Contrôle : l'encodeur du 13/10 est identique, valeur pour valeur, à celui de
  smolvla_base (198 tenseurs, et caractéristiques identiques de bout en bout).

### Modifié — graines réservées exclues de la conversion (17/10)

- **`convert_tri_sort.sh`** ne convertit plus les graines 11-20, 91-100 et
  101-120 (jamais entraînées) : il ne voit les graines que par des liens dans
  `/workspace/tri_sort_train_seeds` et affiche chaque graine écartée. Les
  graines 91-100 (enregistrées le 17/10) servent au contrôle en boucle ouverte
  de chaque checkpoint (`local/mycobot_tri_sort_heldout_s091_100`, 40 épisodes).

### Corrigé — total de fin de lot de `record_tri_batch.sh` (17/10)

- La dernière ligne disait « 240 OK episodes over seeds 52-100 » alors que le
  lot 52-100 compte 196 épisodes : le total parcourt tout `$TRI_HOME` (graines
  1-10 et 51 comprises). Le libellé dit désormais ce qu'il compte.

### Ajouté — évaluation Gazebo des checkpoints SmolVLA, réécrite (16/10)

- **`scripts/eval_smolvla_tri_sort.py`**, **`eval_tri_seed.sh`** : pour chaque
  pièce, le bras part de la pose d'observation (ou d'une pose tirée par
  `random_start.py`, `--start-pose random`), pince à −0,28 comme au premier
  instant des 40 épisodes ; puis Gazebo en pause → 3 images + état → segment de
  50 actions → reprise → lecture à 10 Hz de temps simulé. Pince commandée par
  les 6 valeurs `[g, −g, −g, g, g, −g]`. Score par la vérité terrain Gazebo,
  jamais vue par la politique, avec le test du trieur scripté (au-dessus de
  6 cm, puis à 47 mm du centre du bac sous 6 cm). Trace par pas (état, action,
  pointe) et positions des pièces toutes les 0,5 s.
- **`scripts/summarise_eval.py`** (taux et intervalle de Wilson à 95 %, graines
  d'entraînement contre nouvelles, par pièce) et **`scripts/grasp_spots.py`**
  (où la pince se ferme : distance à la pièce réelle et au point de saisie
  d'entraînement le plus proche).
- Vérifié avec le checkpoint du 13/10 (20k), graine 1, pose d'observation :
  **4/4 triées**, chaque pièce levée à 9,0-9,5 cm et posée dans son bac en 100
  à 150 pas, ~11 s de calcul par segment, 18 min pour la graine ; même résultat
  qu'avant la perte de la machine. Un seul cycle : le banc n'est pas
  déterministe.
- `docker/setup_workspace.sh` copie ces scripts et `config/`.

### Ajouté — départs aléatoires recalibrés sur les graines 21-50 (16/10)

- **`scripts/random_start.py`** : l'échantillonneur des enregistrements du 14/10
  a été perdu avec la machine, et ses poses ne suivent aucune règle simple (les
  six articulations varient, répartitions non uniformes). Le nouveau tire une
  des 120 poses de départ enregistrées
  (**`config/random_start_poses_s021_050.csv`**, extraites de
  `mycobot-tri-sort-160`, zip sha256 `0738a842…5c65`) plus un bruit gaussien de
  0,25 × l'écart-type de chaque articulation, dans la plage enregistrée de
  chaque articulation, pointe ≥ 13 cm, marge ≥ 20°. Sur 120 tirées contre 120
  enregistrées : aucune articulation significativement différente (KS p
  0,18-0,99), pointe la plus basse 13,2 cm des deux côtés ; un peu plus étroit
  aux extrêmes (J2, J4, J6) et un peu moins de départs bas (11-14/120 sous
  20 cm contre 19/120). Détail : `RUNNING.md`.
- **`scripts/random_start_sorter.py`**, `record_tri_seed.sh` (`RANDOM_START=1`) :
  le trieur scripté, chaque pièce partant d'une pose tirée par
  `default_rng(<graine>)` ; chaque tirage est journalisé dans
  `start_poses.jsonl` avec le déplacement maximal des pièces pendant le
  mouvement (poses Gazebo avant/après), et chaque `ep_*.json` porte sa pose de
  départ (`random_start`). Testé sur la graine 51 : 4/4 triées depuis des
  départs aléatoires, aucune pièce déplacée (0,0 mm sur les 4 mouvements) ; la
  mesure ne compte que les quatre pièces (`dynamic_pose/info` porte aussi les
  maillons du bras, qui bougent avec lui) ; mêmes tirages et mêmes verdicts
  sur deux passes.
- **Corrigé** : `record_tri_seed.sh` attendait un contrôleur « active » en
  acceptant aussi « inactive ».

### Ajouté — contrôle en boucle ouverte des checkpoints SmolVLA (16/10)

- **`scripts/smolvla_policy.py`** : un checkpoint en un appel (3 images RGB,
  état à 7 valeurs, consigne → 50 actions), processeurs sauvegardés rechargés
  sur CPU ; partagé par le contrôle hors simulateur et l'évaluation Gazebo.
- **`scripts/open_loop_check.py`** : images, état et consigne enregistrés →
  segment prédit, comparé aux actions enregistrées : écart de pointe pas à pas,
  écart à la trajectoire (sans le décalage temporel) et point de fermeture de
  la pince.
- Mesuré avec le checkpoint du 13/10 (20k) sur 32 segments des graines 1 et
  10 : fermeture de la pince à **0,7-9,8 mm** du point enregistré (15 prises,
  même pas ou un pas d'avance), trajectoire à 4,6 mm (médiane), articulations
  0,89°, pince 0,004. Les écarts pas à pas en plein mouvement (jusqu'à 77 mm en
  moyenne) tombent à 3,5-12 mm sur la trajectoire : avance ou retard, pas un
  autre chemin. Ordre et couleur des caméras, taille d'image, normalisation et
  unités reproduisent l'entraînement.

### Ajouté — notebook Kaggle du Run A (16/10)

- **`smolvla_tri_sort_runA_frozen_20k.ipynb`** : le code d'entraînement du 13/10
  (encodeur gelé, batch 32, 20 000 pas, même planning de LR, même graine), avec
  seulement : le jeu de 160 épisodes (`mycobot-tri-sort-160`) au lieu de 40 ;
  `SAVE_FREQ` 750 → 500 (750 ne divise pas 5 000) ; `KEEP_EVERY = 5000`
  (mécanisme `kept/` repris du notebook 36k, sans sa partie TRAIN_VISION) ;
  `SESSION_HOURS` 11 → 10,5.
- Deux défauts corrigés, trouvés par un test CPU à deux sessions dans
  `gazebo_to_lerobot` : une session coupée juste après un pas conservé perdait
  ses poids (le checkpoint ne restait que dans l'entrée, que l'élagage ne voit
  pas) ; un SIGINT pendant une écriture laissait un checkpoint incomplet plus
  récent que `last`, dont la reprise serait repartie. Vérifié : coupure à 12
  pendant l'écriture de 16, `000016` supprimé, reprise à 12, `kept/` complet
  (4, 8, 12, 16), `TRAINING COMPLETE`, code de sortie 0 aux deux sessions.
- Les métadonnées Kaggle du notebook du 13/10 (entrées : jeu de 40 épisodes et
  sortie du 13/10, qui aurait repris ce run terminé) sont retirées, avec les
  sorties.

### Ajouté — notebooks Kaggle des deux entraînements SmolVLA (16/10)

- **`Headless_Task-Grounded_Pick-and-Sort-and-Place_in_Gazebo/training/smolvla_kaggle/`** :
  les deux notebooks tels que téléchargés de Kaggle, sorties comprises,
  octet pour octet (sha256 vérifié). `smolvla_tri_sort_1310_frozen_20k.ipynb`
  (Kaggle `notebookc03f3e5a99`, version de la session 2 : reprise à 6 000,
  fin à 20 000 ; 40 épisodes, encodeur gelé, batch 32) et
  `smolvla_tri_sort_1415_unfrozen_36k.ipynb` (`smolvla-tri-sort-160`, version 1 :
  160 épisodes, encodeur de vision entraîné, batch 4, 36 000 pas). Le code
  d'entraînement d'origine était dans des commits jamais poussés, perdus avec
  la machine.

### Modifié — venv LeRobot aux versions d'entraînement SmolVLA (16/10)

- **`requirements_lerobot.txt`** : ajout des 33 paquets SmolVLA (accelerate
  1.15.0, transformers 5.5.4, tokenizers 0.22.2, num2words 0.5.14 et leurs
  dépendances) aux versions du `pip freeze` du venv Kaggle qui a entraîné les
  checkpoints du 13/10 (gelé, 20k) et du 14-15/10 (dégelé, 36k). Ces deux
  freezes ne diffèrent que sur `cuda-bindings`, `filelock` et `gitpython`.
  Aucun conflit avec les versions du 10/10 ; torch/torchvision/torchcodec
  restent les builds CPU des mêmes versions, paquets CUDA exclus. Ces paquets
  étaient installés à la main hors du venv et ont été perdus avec la machine.
- Vérifié : le checkpoint 13/10-20k se charge dans l'image reconstruite,
  450 046 176 paramètres, soit le `num_total_params` du journal Kaggle.

### Ajoute — Lanceur a boutons pour le tri (15-19/10)

- **`scripts/lanceur_tri.py`** (`/usr/bin/python3 scripts/lanceur_tri.py`) :
  une fenetre PyQt5, un bouton par programme — validation dashboard DREAM,
  tri synthetique DREAM + YOLO (Gazebo, graine reglable), tri reel YOLO +
  DREAM (case « sans marqueurs » = extrinseques DREAM), tri reel YOLO. Un clic
  lance, un second arrete ; lancer un programme ferme celui qui tourne
  (cameras, bridge mono-client, GPU partages). Test TCP de la Pi, temperature,
  journaux dans `results/lanceur/`, bouton « CSV du dernier tri reel ».
- **`scripts/essai_reel_csv.py`** : un tri reel -> les memes CSV qu'un essai
  Gazebo (essai, trajectoire, yolo, dream, temperature, run.yaml).
- **`scripts/tri_ros_monitor.py`** : telemetrie ROS 2 optionnelle du panneau
  DREAM (`/tri_reel/{codeurs,dream,yolo,etat}`), aucune commande robot.
- **`scripts/lancer_tri_yolo_2cam.py`** : tri reel YOLO arducam, SVPRO en
  appui quand le bras cache la vue de dessus.
- **Tri fluide** : seule la borne haute de portee filtre les pieces ; le
  cylindre a 164 mm de la base n'etait plus tente (15/10).

### Ajoute — DREAM sur le banc reel : fine-tuning, dashboard de tri, extrinseque sans marqueur (13-14/10)

Protocole : `docs/PROTOCOLE_REEL.md` (etapes 4 a 9 et section « Extrinseque DREAM »).

- **Fine-tuning reel** `vgg_tri_reel_ft_e10` : 600 poses reelles arducam + SVPRO
  etiquetees par les codeurs (`training/capture_real_tri.py`,
  `training/dream/convert_real_tri_ndds.py`, labels SVPRO par
  `scripts/calibre_svpro_labels.py`). Test reel hors echantillon :
  84,8 % / 18,73 px -> **96,0 % / 1,69 px**.
- **Dashboard de tri avec DREAM** : `lancer_pick_dashboard_final.py --dream`
  branche `scripts/dream_tri_panneau.py` (DREAM par `scripts/dream_service.py`
  sous `venv_dream`). Tableau par saisie (DREAM <-> codeurs en 3D), courbes
  distance a la cible, trajectoire de la pince dessinee en direct sur chaque
  camera, CSV `tri_dream.csv` / `trajectoires.csv` et `session.json` par essai.
  Vues hors du domaine J5 (45-93 deg) ecartees mais enregistrees.
- **Lanceur** : detections YOLO hors portee (170-430 mm) ignorees — une
  poubelle au sol vue « cylindre_vert » lancait un essai a chaque tri.
- **Analyses** : `analyse_tri_dream.py` (keypoints statique / dynamique),
  `analyse_pose_dream.py` (T_DREAM contre ArUco, format du protocole Gazebo),
  `analyse_fusion_dream.py` (triangulation des deux vues), `enregistre_tri_dream.py`,
  `dream_test_decalage.py`.
- **Extrinseque par DREAM seul** : `scripts/extrinseque_dream_session.py`
  (un PnP empile sur les images d'un tri, aucun marqueur ; arducam a
  4,7 mm / 1,14 deg de l'ArUco). `scripts/lancer_tri_extrinseque_dream.py` :
  le meme dashboard avec les extrinseques DREAM des deux cameras — tri **4/4**
  (YOLO <-> codeurs 7,5-11,6 mm). Cameras non deplacees depuis le calcul.
### Ajouté — reproduction depuis un clone sur machine Linux nue ; PR #17 intégrée (10/10)

- **`Headless_Task-Grounded_Pick-and-Sort-and-Place_in_Gazebo/docker/`** :
  `Dockerfile` (`tri_sort:jazzy-harmonic` : `moveit-py`, `venv`, `vcstool`,
  `/workspace/venv_lerobot` aux versions exactes de
  `requirements_lerobot.txt`), `rosetta.repos` (rosetta figé sur ses commits),
  `setup_workspace.sh` (images + espace de travail depuis le dépôt),
  `run_container.sh` (Linux ou WSL2, `--shm-size=2g`, `TRI_DISPLAY`, colcon).
  Git et Docker suffisent. Testé depuis zéro : enregistrement, conversion et
  rejeu du cube rouge de la graine 1, sans processus restant.
- Corrigé par ce test : `colcon` compilait des projets CMake du venv
  (`--base-paths src`, `COLCON_IGNORE`) ; `trap 'kill 0'` tuait aussi le
  shell appelant (code 143, commandes enchaînées coupées) ; remplacé par
  `scripts/tri_cleanup.sh`, qui s'arrêtait sous `set -e` en laissant une
  simulation tourner (le rejeu suivant mesurait le cube hors du bac).
- Rejeux par `<graine> <pièce>` (`meta/tri_sort_sources.json` écrit par
  `convert_tri_sort.sh` ; RLDS par `file_path`) ; scripts hôte sans chemin
  propre à l'auteur.
- **PR #17 intégrée** (jeux LeRobot v3.0 des 60 épisodes, §28, annexe C,
  SmolVLA) : l'addendum du 10/10 devient §29–43, la spécification garde
  l'annexe D (D.10 : reproduction).

### Modifié — graine 10 relancée : 40/40, jeux de 40 épisodes (10/10)

- Graine 10 réenregistrée (`record_tri_batch.sh 10 10`, 19:09–19:27) : 4/4,
  le cube bleu poussé de 5 mm seulement cette fois. Premier lancement mis de
  côté (`seed_010.first_run`), jamais converti. **Lot : 40/40**, 10 épisodes
  par instruction.
- Jeux reconvertis : LeRobot `local/mycobot_tri_sort` 40 épisodes,
  7 049 images, 116 Mo ; RLDS `mycobot_tri_sort` 1.0.0 40 épisodes,
  7 056 pas, 190 Mo. Les jeux de 39 épisodes restent sous `…_39ep`.
- `record_tri_batch.sh` : le total ne compte plus que les dossiers
  `seed_NNN` (il annonçait « 43 OK » en incluant le lancement mis de côté).
- Documentation mise à jour avec ces chiffres (rapport EN/FR, spécification).

### Ajouté — lot de 40 épisodes du tri d'Osama, jeux LeRobot et RLDS, documentation (10/10)

- **Lot des graines 1 à 10 d'Osama** (`record_tri_batch.sh`, reprise, chien
  de garde 75 min) : **39/40 prises-dépôts dans leur bac au premier essai**,
  écart au centre du bac médiane 6,7 mm, max 17,3 mm (Osama : 40/40, médiane
  7, max 17), 15:15–18:21, ~19 min par graine, 19,2 Go de bags. L'échec
  (graine 10, cube bleu) : poussé de 15 mm par les prises précédentes, à
  287 mm de l'axe, hors de portée ; planification refusée avant tout
  mouvement, épisode exclu de la conversion.
- **Jeux de données** : LeRobot `local/mycobot_tri_sort` 39 épisodes,
  6 874 images, 113 Mo, rechargé par `LeRobotDataset` ; RLDS
  `mycobot_tri_sort` 1.0.0 39 épisodes, 6 881 pas, 186 Mo, rechargé par
  `tfds`, sans NaN (`convert_tri_sort.sh`, `build_rlds_tri_sort_host.sh`,
  `summarise_tri_batch.py`).
- Corrigé : `record_tri_batch.sh` jugeait une graine finie sur le code de
  retour (143 à chaque fois, `trap kill 0`) — désormais sur sa ligne
  « done: » ; `extract_tri_sort.py` garde les horodatages communs aux trois
  caméras (une image de bord écartée dans 11 épisodes sur 39).
- **Documentation** : rapport `FOUR_OBJECT_SORTING_REPORT` (EN/FR, HTML et
  docx) addendum §28–41 ; spécification, annexe D ; `RUNNING.md`, section
  « Recording Osama's four-object sort ».

### Ajouté — rejeu des jeux LeRobot et RLDS dans Gazebo (10/10)

- **`scripts/replay_episode.py`** (HTGSPP) : rejoue un épisode à partir des
  seules actions du jeu de données, sans `sim_sorting_grasp`, sur l'horloge
  simulée ; mesure ensuite les articulations contre l'état du jeu et la
  position finale de la pièce (même test « dans le bac » qu'Osama).
  RLDS : chaque commande articulaire est reconstruite par IK MoveIt (KDL)
  depuis la pose et le déplacement OpenVLA, dans un processus séparé.
- Lecture par les lecteurs officiels : `export_lerobot_episode.py`
  (`LeRobotDataset`), `ROS2_to_RLDS_Conversion_OpenVLA/extraction/export_rlds_episode.py` (`tfds`).
- Commandes GUI : `run_sort_gui.sh 1 cube_rouge` (l'original),
  `replay_gui.sh lerobot`, `replay_rlds_gui_host.sh` (depuis l'hôte).
- Mesuré sans interface, graine 1 cube rouge : **LeRobot** dans le bac
  rouge à +7/+1 mm (original +7/0), articulations à 0,00° médian / 0,49° max
  de l'état du jeu ; **RLDS** dans le bac à +7/0 mm, IK à 0,004° max des
  commandes, articulations 0,00° / 0,59°.

### Ajouté — conversion RLDS (OpenVLA) du tri d'Osama, vérifiée (10/10)

- **`ROS2_to_RLDS_Conversion_OpenVLA/extraction/extract_tri_sort.py`** : bags
  rosetta → `.npy` par épisode (conteneur `gazebo_to_lerobot`, FK MoveIt).
  Trois caméras 224×224 **sans recadrage** (le recadrage central coupe le
  bord du plateau, où sont les bacs) ; `state` = pose link6 + ouverture pince
  [0, 1] (1 = ouverte) ; `action` = de la pose mesurée à la pose **commandée**
  + ouverture commandée ; articulations brutes gardées (`joint_state`,
  `joint_action`). Seuls les épisodes au verdict OK sont extraits.
- **Constructeur TFDS `overrides/rlds_dataset_builder/mycobot_tri_sort/`** ;
  image `rlds_builder:py39-tf213` construite (2,19 Go) depuis
  `docker/Dockerfile`.
- **Rechargé par `tfds`** (`extraction/check_rlds_tri_sort.py`), graine 1
  cube rouge : 173 pas, 3 images 224×224, instruction présente, aucun NaN,
  4,7 Mo. Le jeu LeRobot du même épisode a 172 images : `rosetta_port`
  saute le premier tick.
- Pas encore fait : enregistrement dans la configuration OXE d'OpenVLA
  (`configs.py`, `transforms.py`, `mixtures.py`).

### Ajouté — action commandée et conversion LeRobot vérifiée (10/10)

- **Action = commande des contrôleurs**, plus l'état mesuré :
  `scripts/commanded_action_relay.py` republie en `JointState`
  (`/tri_sort/commanded_action`) la consigne interpolée du bras
  (`/mycobot_controller/controller_state`, `reference`) et la dernière
  commande de pince. Mesuré sur le cube rouge : l'action précède l'état d'une
  image (0,1 s), écart résiduel 0,02-0,22° par articulation à ce décalage ;
  la pince montre le serrage (commande −0,823, bloquée à −0,804 sur le cube).
- **Conversion LeRobot par `rosetta_port`** (écrivain LeRobot officiel) dans
  `/workspace/venv_lerobot` du conteneur : lerobot 0.6.1, torch 2.11 CPU,
  plus protobuf, grpcio et scipy récents (ceux d'Ubuntu sont trop anciens
  pour numpy 2). ROS n'est pas touché.
- **Rechargé par `LeRobotDataset`** (`scripts/check_lerobot_dataset.py`,
  `check_action_lead.py`) : 172 images à 10 fps, 3 caméras 480×640,
  état/action 7 valeurs nommées, instruction présente, 3 Mo par épisode.

### Ajouté — enregistrement rosetta du tri d'Osama, un épisode par prise-dépôt (10/10)

- **`contracts/mycobot_tri_sort.yaml`** (HTGSPP) : caméras `top`, `right`,
  `left` de `tri_yolo` en 640×480 natif, 10 Hz (cadence de l'URDF), état et
  action = 6 articulations + pince. `front` écartée : coupe le bac de dépôt
  au bord de l'image dans 21/40 prises (graines 1-10, `view_size_check.py`) ;
  `top` et `right` sont les plus proches de l'Arducam (9,5°) et de la SVPRO
  (35°) réelles (`compare_camera_poses.py`).
- **Images en QoS `reliable`** : en `best_effort`, 23 à 69 % des images de
  0,9 Mo se perdaient au transport (scène à l'arrêt, sans enregistreur :
  34-65 sur 80 ; `reliable` : 80/80). Gazebo rend toutes les images.
- **`scripts/record_tri_sort.py`** : pilote l'enregistreur sur
  `/pickplace/status` sans modifier `sim_sorting_grasp` — « ▶ pièce » ouvre
  un épisode avec son instruction, le verdict le ferme ; un JSON par épisode.
  **`scripts/record_tri_seed.sh <graine> [pièces]`** : une graine de bout en bout.
- Graine 1, cube rouge : 1 épisode, 17,3 s simulées, 173/172/172 images
  (attendu ~172, aucun trou), 1 729 états articulaires, 457 Mo ; dans le bac
  à +7/0 mm. Conversion LeRobot / RLDS pas encore faite.

### Ajouté — tri des quatre objets sous Docker, positions vérité terrain (09/10)

- **`sim_sorting_grasp -p pose_source:=ground_truth`** : la scène `tri_yolo`
  d'Osama, triée sur `/validation/gt/objects` au lieu de `/yolo/objects_3d`.
  Même cycle que `perception` (pose d'observation, 3 échantillons stables,
  prise physique, largage) ; seule la source des positions change.
  Démonstrateur oracle pour générer des épisodes (spec A5), jamais une mesure
  de la perception. Raison : le conteneur `gazebo_to_lerobot` n'a ni torch ni
  ultralytics.
- **`scripts/run_sort_gui.sh [graine]`** : la même chose avec l'interface
  Gazebo, depuis l'hôte WSL2 :
  `docker exec -it gazebo_to_lerobot /workspace/src/scripts/run_sort_gui.sh 1`.
- Essai sans interface dans le conteneur, graine 1 : **4/4 triés au premier
  essai** (écarts au centre du bac +7/+1, +11/−6, +6/+3, −1/0 mm), ~20 min
  murales pour 85 s simulées — facteur temps réel ~0,04-0,1 avec les quatre
  caméras rendues en logiciel.
- `tests/test_gt_isolation.py` échouait déjà avant ce changement, sur
  `tri_dream_dashboard.py` (absent de la liste autorisée) ; non corrigé ici.

### Ajoute — Dashboard YOLO / DREAM / Gazebo et modeles publies (07/10)

- **`tri_dream_dashboard`** : verite terrain Gazebo (`/validation/gt/objects`)
  tracee avec YOLO et DREAM, une courbe par objet du debut du cycle jusqu'au
  depot dans le bac. Selecteur « Visualiser » (objet en cours, tous les
  objets, un objet). Tableau de prise reduit a DREAM<->Gazebo et
  YOLO<->Gazebo. `tri_resultats.csv` ecrit dans `log_dir` : date, run, objet,
  bac, positions et ecarts XY, detection YOLO.
- **`sim_sorting_grasp`** : parametre `wall_timeout_scale`, pour que les gels
  thermiques d'une campagne ne declenchent pas les delais en temps reel.
- **`tri_scene_randomizer`** : boucle mono-thread (l'executeur multi-thread
  tournait a vide a ~100 % CPU, ~10 % maintenant), etat publie sur
  `/tri_scene/status` et affiche par `tri_scene_panel`.
- **Modeles publies** (exception dans `.gitignore`, le reste de
  `checkpoints_dream/` reste ignore, 25 Go) : DREAM
  `vgg_ultimate_v4_mix_ft_e30/best_network.pth` (reel) et
  `vgg_tri_mix_ft_e10/best_network.pth` (scene de tri), 89 Mo chacun, et YOLO
  `pieces_v6c_gazebo_yolo26s/weights/best.pt`, 20 Mo.

### Ajoute — Randomiser sans relancer Gazebo, coins YOLO exacts, etape 10 validee (07/10)

Protocole : `docs/PROTOCOLE_YOLO_GAZEBO.md`, fin de l'etape 10 et sections du 07/10.

- **`tri_scene_randomizer`** : service `/tri_scene/randomize` (Trigger). Bras
  en pose d'observation, puis 4 pieces et 4 bacs replaces sur un nouveau
  tirage `[seed, k]`, consigne dans `run.yaml`. **`tri_scene_panel`** : le
  bouton, lance avec la fenetre Gazebo (`randomize_panel:=false` pour le
  retirer). Tri apres tirage : 4/4 au premier essai.
- **`yolo_exact_boxes:=1`** (defaut de `tri_yolo.launch.py`) :
  `yolo26_service.py` garde les coins des boites sans les tronquer quand
  `YOLO26_BOITES_PRECISES=1`. La troncature causait le -0,5 px mesure le
  01/10. Erreur 3D mediane 1,4-2,1 -> 0,13-0,57 mm (graines 1-2 ; borne basse
  en monde parfait, pas une precision attendue au reel). Sans la
  variable, rien ne change : le banc reel garde son comportement.
- **Etape 10 validee en simulation** : non-regression de la pince avec
  `vgg_tri_mix_ft_e10`, 98,7 -> 99,2 % et 3,0 -> 3,0 px (v4_mix : 65,2 ->
  49,5 %). Reserves : rotation T_DREAM 5,3 deg au p90 (camera droite), J6 non
  observable, une vue seule ambigue, aucun test reel hors echantillon.
- **Charge du PC par composant** : `docs/DONNEES_ET_CONSOMMATION.md`.

### Corrigé — un refus du bridge n'est plus ignoré (23/09)

- `move()` et `grip()` de
  [`scripts/pick_and_place_vision.py`](scripts/pick_and_place_vision.py)
  imprimaient la réponse du bridge puis **continuaient quoi qu'elle dise**.
  Sur `ERROR:`, les étapes suivantes partaient sur une pose que le robot
  n'avait jamais atteinte et le cycle se déroulait à vide. Elles lèvent
  désormais une `RuntimeError`.
- C'est d'autant plus utile que `send_coords` échoue normalement **en
  silence**, en rendant `OK` (247,8 mm d'erreur mesurés le 20/08) : un
  `ERROR:` explicite est la seule fois où il dit la vérité, et c'est
  exactement ce qui était jeté.
- Les deux tests qui décrivaient ce garde-fou
  (`test_pick_control_safety.py`, commités le 27/08) étaient **rouges depuis
  l'origine** — le comportement qu'ils spécifient n'avait jamais été écrit.
  Ils passent.

### Corrigé — une source unique pour les butées articulaires, et deux URDF qui mentaient (23/09)

- Le dépôt portait **onze déclarations de butées pour trois jeux de valeurs**,
  jusqu'à **25,3° d'écart sur J2**. [`scripts/diff_ik.py`](scripts/diff_ik.py)
  les nomme désormais toutes les trois avec leur provenance —
  `URDF_JOINT_LIMITS_DEG`, `URDF_GAZEBO_JOINT_LIMITS_DEG`,
  `PRACTICAL_JOINT_LIMITS_DEG` — et dit laquelle fait foi pour ce qui commande
  le robot : le domaine pratique, seul des trois adossé à une contrainte
  mesurée plutôt qu'héritée d'un fichier (le firmware refuse J2 hors de ±137°).
- **Aucune valeur n'a changé.** `sim_sorting_grasp.py` et
  `calibrate_hand_eye_node.py` recopiaient à l'identique le domaine pratique :
  ils l'importent maintenant. `precision_benchmark_node.py` conserve
  l'enveloppe de l'URDF Gazebo, sa provenance étant désormais écrite —
  l'élargir changerait la distribution des poses d'une campagne de précision,
  ce qui est à trancher et non à subir.
- [`tests/test_joint_limits_coherence.py`](tests/test_joint_limits_coherence.py)
  épingle les trois jeux, vérifie que **chacun des quatre URDF** porte celui
  qu'il est censé porter, que les copies Python restantes suivent un jeu nommé,
  et que les deux sites dédoublonnés n'ont pas retranscrit les valeurs. Une
  douzième table recopiée à la main fait désormais échouer la suite.
- **L'en-tête de `mycobot_pro_320_pi_gazebo.urdf` et de `..._benchmark.urdf`
  était faux.** Il annonçait « Joint names, limits and kinematics are identical
  to `mycobot_pro_320_pi.urdf` » : les limites diffèrent sur les six joints du
  bras, et la cinématique diffère aussi — `joint5_to_joint4` vaut
  `0.1205 0 0.082` ici contre `0.12 0 0.09` là, soit **8 mm en Z**.
- Sur la cinématique, **c'est l'URDF d'origine l'intrus** : `0.1205 / 0.082`
  est ce qu'implémente `training/dream/mycobot_fk.py`, donc ce avec quoi
  calculent `diff_ik`, `pick_fsm` et toute la pile DREAM. Un avertissement a
  été ajouté dans `mycobot_pro_320_pi.urdf`, que `rviz_sync.launch.py`,
  `slider_control.launch.py` et `marker_follow_full.launch.py` chargent encore.

### Corrigé — la suite de tests ne collectait plus, et deux calibrations d'outil se contredisent (23/09)

- `scripts/tool_offset.json` **n'a jamais été commité** (vérifié sur tout
  l'historique) alors que `pick_fsm.py:86` le lisait au niveau module.
  `pick_fsm`, `pick_dashboard` et **cinq fichiers de test sur sept** étaient
  donc inimportables depuis un clone : `pytest tests/` rendait 5 erreurs de
  collecte et **0 test exécuté**, là où la doc annonce 95 tests.
- Le déport passe désormais par `charge_deport()`. Fichier absent →
  sentinelle `_DeportInconnu` : l'import réussit, mais tout usage géométrique
  lève un message actionnable. **Ni valeur par défaut, ni repli silencieux** —
  `garde_au_sol`, `PLANCHER` et `capsules` se calculent tous depuis ce
  vecteur, donc un déport faux de 17 mm ferait descendre les doigts 17 mm plus
  bas que ce que le garde-fou croit protéger. Surcharge possible par
  `MYCOBOT_TOOL_OFFSET_MM` pour un essai hors robot.
- **Aucune valeur n'est écrite au dépôt, parce que deux calibrations
  incompatibles y cohabitent.** Le test `test_la_reference_de_l_outil_est_bien_
  le_bout_des_doigts` (27/08) exige `pointe(q_contact).Z = 0 ± 1 mm` : le
  déport de 110,4 mm — à 7,73° de l'axe **−X de la bride**, et non +Z — donne
  **+0,04 mm** et passe ; le recalage du 09/09, qui le raccourcit de 17,33 mm,
  donne **+17,1 mm** et échouerait. Le recalage a invalidé ce test sans que
  personne le voie, la suite ne collectant plus depuis que le JSON manque.
  Trancher demande une mesure physique : doigts fermés au contact de la
  planche, `get_angles`, vérifier que `pointe(q)[2]` rend bien 0 — sans
  rejouer le point qui a produit le déport (piège circulaire, cf.
  `PICK_AND_PLACE_BOUCLE_FERMEE.md` § 5.3).
- `tests/conftest.py` fige explicitement la géométrie **contre laquelle les
  tests ont été écrits**, avec l'avertissement de ne pas l'employer sur le
  robot.
- Trois tests portaient sur des modules jamais commités
  (`live_aruco_geometry`, `adaptive_pick_by_demo`, `joint_ik_control` : le
  commit `281b4950` a ajouté les tests sans le code testé). Passés en
  `pytest.importorskip` avec la raison écrite plutôt que supprimés — ils
  encodent une spécification.
- Résultat : **161 passés, 25 échoués, 3 ignorés** contre 0 exécuté. Les 25
  échecs sont préexistants et hors de ce lot — dérive d'API entre les tests et
  `pick_fsm` (`releve_les_doigts` renommé `cale_les_doigts`, signatures à 2
  contre 3 valeurs).
### Ajoute — DREAM en parallele du tri, dashboard DREAM <-> YOLO, fine-tuning scene de tri (05-06/10)

Protocole complet : `docs/PROTOCOLE_YOLO_GAZEBO.md`, etapes 9 a 11.

- **Campagne 10 graines (etape 9)** : 40/40 tries par la perception seule,
  aucun deuxieme essai ; ecart au centre du bac median 7 mm, max 17 mm.
- **Journalisation CSV (etape 11)** : `log_dir:=` ecrit `run.yaml` (md5 des
  poids, masse, commit), `yolo_vs_gt.csv` et `tri.csv`.
- **DREAM en parallele (etape 10)** : `dream:=true`, `dream_fk_compare`,
  `dream_cameras:=front,right` pour choisir les vues. Sans -> avec pince :
  detection 65,2 -> 49,5 %. Monde du 50K 99,2 % contre scene de tri 65,2 %
  aux memes poses : la cause est la scene.
- **`tri_dream_dashboard`** (`dashboard:=true`) : DREAM contre YOLO, la
  fenetre Gazebo integree dans la grille 2x2 (`embed_gazebo`) ;
  `tri_trajectoires_gazebo` trace dans Gazebo la pointe de la pince, une
  couleur par objet, et la trajectoire DREAM en magenta.
- **`synthetic_data_collector_tri`** : rendus DREAM dans la scene de tri, AVEC
  la pince (60 % de poses du trieur). 12 080 images d'entrainement (graines
  1001-1016) et 1 200 de test (2001-2003). Modele de depart sur le test :
  52,6 % detectes, 16,7 px median.
- **`training/dream/train_dream_ultimate_v5_geo.py`** : augmentation
  geometrique reparee, decoupage 80/10/10 a graine fixe, `DREAM_DIR` par
  defaut `~/DREAM` (`/tmp/DREAM` est efface au redemarrage).
- **`docs/DONNEES_ET_CONSOMMATION.md`** : repartition des donnees du
  fine-tuning, consommation mesuree par configuration, et cause des pics a
  90-100 °C : un seul coeur P au turbo. Entrainement sur les coeurs E 16-27 :
  74 °C au lieu de 85-100, vitesse inchangee.
- **`vgg_tri_mix_ft_e10` dans le tri (06/10)** : campagne 10 graines 40/40,
  DREAM <-> YOLO par saisie median 8,2 mm (p90 12,5 ; 05/10 : 10-315 mm),
  T_DREAM 1,8 / 2,6 deg de rotation, keypoints 99,4 / 100 % a 2,8 / 3,1 px.
- **`dream_vs_yolo.csv`** : avec `log_dir`, `tri_dream_dashboard` ecrit une
  ligne par saisie (position YOLO, pointe DREAM, ecarts DREAM et codeurs a
  YOLO, vues, fenetre d'immobilite, verdict).
- **`training/dream/observabilite_multivue.py`** : J1-J6 retrouves depuis les
  keypoints, 1 ou 2 vues, contre la FK exacte et FK + 3 px ; `--fusion` reunit
  des runs par graine. 2 vues : J1-J5 0,4-1,8 deg median ; J6 non observable
  avec 7 keypoints.
- **`scripts/bilan_campagne_dream_tri.py`** : bilan d'une campagne de tri
  avec DREAM (tri, DREAM <-> YOLO, T_DREAM, keypoints).


### Ajoute — tri des 4 pieces dans Gazebo pilote par yolo26 sur 4 cameras (29/09-02/10)

Protocole complet : `docs/PROTOCOLE_YOLO_GAZEBO.md`.

- **Scene `tri_yolo.launch.py`** — 4 pieces et 4 bacs tires au hasard sur la
  replique du banc, cameras aux poses du jeu DREAM 50K (`camera_layout:=dream50k`).
  `piece_reach:=0.28` place les objets a portee de saisie comme au banc reel.
- **Perception seule** — `yolo_gazebo_node` (yolo26 sur chaque camera),
  `yolo_localizer` : boite 3D de la classe recalee sur la boite 2D
  (`tri_scene.locate_from_box`), puis **fusion par la mediane des 4 cameras**
  sur `/yolo/objects_3d` (0,65 mm median, 2,07 mm au pire, 10 scenes).
  `gazebo_ground_truth` et `yolo_gt_overlay` servent a la validation seulement.
- **yolo26 v6c** (`pieces_v6c_gazebo_yolo26s`, 74 images reelles x10 +
  1 036 Gazebo) devient le modele par defaut de `scripts/yolo26_service.py` :
  283/283 pieces sur les 4 cameras, mAP50 reel 0,990 (v5 : 0,967).
- **`sim_sorting_grasp pose_source:=perception`** — objets ET bacs lus sur
  `/yolo/objects_3d`, appaires par la classe. Depot resolu avant la saisie,
  ouverture d'approche = largeur + 24 mm, cubes pinces a 0 ou 90°, largage
  incline 15/30/45° pour les bacs hors de portee verticale, 2 essais apres
  une prise a vide. Graine 1 : 4/4 tries.

### Corrige — l'objet glissait entre les doigts au lacher (02/10)

- **`sim_sorting_grasp`** : la pince ne s'ouvrait qu'a la largeur de l'objet
  puis remontait ; pour le cube bleu, doigts dans le bac, la paroi les
  empechait de s'ouvrir. Desormais, pour tous les objets : lacher 5 mm
  au-dessus du rebord, doigts ecartes de 20 mm, 2 s, puis remontee lente.
  Verifie : chaque objet est au fond du bac avant la remontee.
- **`sim_grasp.launch.py`** : `--switch-timeout 30` sur les spawners ; avec 4
  cameras rendues, l'activation depassait les 5 s par defaut (2 lancements
  sur 5) et le bras restait immobile.

### Ajoute — pince montee sur support, dans l'axe de J6 (30/09)

- **`scripts/cycle_pince_axe_j6.py`** — un cycle saisie -> bac en boucle
  ouverte pour la pince sur support : survol vertical (J5 ~ 90), descente en
  deux segments enchaines, fermeture confirmee par le statut, remontee et
  trajet vers le bac sans arret, largage pince inclinee de 15 a 30 deg.
  `--essai` calcule et verifie tout sans rien envoyer. Gardes : hauteur
  minimale du trajet, derive XY <= 6 mm, ecart codeurs <= 2,8 deg.
  Les quatre pieces peintes triees sur le banc reel.
- **`docs/PINCE_SUPPORT_AXE_J6.md`** — geometrie mesuree (centre de prise
  ~[-24, 0, +146] mm repere bride), recalibration arducam (controle 0,12 mm),
  resultats des essais et plan de reprise de `pick_fsm.py`, dont
  l'orientation imposee `Q_REFERENCE` ne vaut plus avec ce montage.

### Ajoute — le banc reel en simulation, vu par yolo26 (23/09)

- **`ros2 launch mycobot_gateway banc_realiste.launch.py`** — variante REALISTE
  de `real_table.launch.py` : les 4 pieces peintes et leurs 4 bacs sur le plateau
  mesure, les marqueurs aux positions relevees AU ROBOT, et les deux cameras du
  banc a **leur pose extrinseque calibree, avec leurs intrinseques**. Masses de la
  fiche 320 Pi 2022 (bras 3 kg, pince 0,340 kg) et butees mesurees
  (J1 168, J2 135, J3 150, J4 145, J5 165, J6 180 deg), deja portees par l'URDF.
- **`/usr/bin/python3 scripts/yolo26_gazebo.py`** — yolo26 sur les cameras de
  Gazebo, en millimetres robot, avec les deux vues annotees (`--sans-fenetre`
  pour le texte seul, `--une-passe` pour un controle rapide).
- **`scripts/generer_pieces_gazebo.py`** — les 8 modeles Gazebo (4 pieces, 4 bacs)
  GENERES DEPUIS `tri_couleur.py`. Les cotes ne sont pas recopiees : une piece
  redimensionnee dans le dossier de fabrication se propage par regeneration.
- **`scripts/generer_banc_realiste.py`** — le monde
  `mycobot_description/worlds/banc_realiste_yolo26.sdf`, genere depuis
  `real_table.sdf` + `planche_actuelle.yaml` + les deux extrinseques.
- **Extrinseques SIMULEES** `arducam_extrinsic_sim.yaml`, `svpro_extrinsic_sim.yaml`
  et leurs `sim_*.meta.json` : meme `T_cam_world` et memes fx/fy/cx/cy que le banc,
  mais **distorsion nulle**. Gazebo rend une projection pinhole pure ; appliquer a
  ces images le modele rationnel du vrai objectif (k1 = 5,4, k3 = -48,2) decalerait
  chaque point de plusieurs millimetres sans rien signaler.

**Mesure — la simulation retrouve la hierarchie du banc.** Les objets sont poses a
des millimetres connus, la detection est comparee a la verite :

| | arducam | SVPRO |
|---|---:|---:|
| Classes detectees | 7/8 | 7/8 |
| Ecart median | **3,5 mm** | 9,0 mm |
| Pire ecart | 7,1 mm | 18,4 mm |

La camera quasi verticale est precise, l'oblique deux a trois fois plus grossiere
— exactement leurs roles au banc, sans aucun reglage pour l'obtenir.

**Non resolu : `bac_jaune` n'est detecte par aucune des deux vues** alors qu'il
l'est en reel. Ni la teinte (ecart 0 apres correction) ni l'exposition (75,5 contre
76,6) ne l'expliquent. Le jaune partage la teinte du bois — 19 contre 21, dans la
bande de +/-8 — et le bac simule n'a pas le reflet de rebord du vrai.

### Corrige — trois pannes muettes de la chaine Gazebo (23/09)

- **`real_table.sdf` n'a pas de systeme de capteurs.** Sa `table_camera` declare
  `/camera/image_raw`, mais aucun greffon ne l'anime : la scene se charge, le
  capteur existe, et le sujet reste **muet sans le moindre message**. L'option
  `bridge_camera:=true` ne peut donc rien donner. Ajoute dans le monde realiste ;
  `real_table.sdf` garde le defaut.
- **Le rendu des capteurs segfaute sur NVIDIA.** libEGL prend Mesa
  (« egl: failed to create dri2 screen ») au lieu du fournisseur NVIDIA et le fil
  de rendu meurt : la scene tourne, les sujets image restent vides. Le lancement
  pose desormais `__EGL_VENDOR_LIBRARY_FILENAMES` et `__GLX_VENDOR_LIBRARY_NAME`.
- **Ogre2 casse sur une collision de materiaux** (« HLMS Datablock [Hash
  0x64f0b670] already exists ») — les quatre ArUco portent des visuels de memes
  noms. Le monde realiste rend les capteurs avec **Ogre v1**.
- **Le nom du monde doit valoir celui du fichier** : Gazebo sert ses services sous
  `/world/<nom>/...` et `ros_gz_sim create` les y cherche. Un monde nomme
  `real_table` dans un fichier `banc_realiste_yolo26.sdf` se charge sans erreur et
  le robot n'apparait jamais, sur une attente muette.

### Documente — la commande de reference du banc, et la methode (23/09)

- **`/usr/bin/python3 scripts/lancer_pick_dashboard_final.py`** etait la commande
  du banc au quotidien et n'apparaissait dans **aucune** documentation. Ajoutee au
  README et a `docs/PICK_AND_PLACE_REAL.md`, avec ses prerequis verifiables
  (aller-retour TCP 5005, aucune autre camera ouverte, aucun `bridge_tour`
  residuel) et le piege de `fsm.ACTIONS`, qui capture les fonctions a l'import.
- **Les sept etapes qui rendent le banc simule realiste** sont ecrites dans
  `mycobot_description/README_GAZEBO.md`, dans l'ordre et avec leurs mesures :
  generation depuis le dossier de fabrication, marqueurs remis a la reference
  robot, cameras a leur pose calibree, extrinseques simulees sans distorsion,
  teintes de la peinture et non du trace, valeur du materiau baissee pour ne pas
  ecreter, eclairage.

### Corrige — une descente refusee change de ROULIS, pas de millimetres (23/09)

`scripts/yolo26_dashboard.py` : `_saisie` enregistrait deja le couple
(inclinaison, roulis) qui avait ferme la pince a vide ; `_descente` ne le faisait
pas. Un refus de branche renvoyait vers RECALAGE, qui affine le XY et redescend
avec **le meme roulis**. Journal du 22/09 sur le cylindre vert : neuf descentes,
neuf fois « palier Z=113 exige 71 deg — changement de branche refuse », avec des
recalages de 2,92 puis 0,87 puis 0,26 puis 0,12 mm. Le XY n'etait pas le probleme.

Borne **obligatoire** : `DETECTION` appelle `repart_a_zero`, qui efface
`ctx.essais`. Sans borne, le `_descente` d'origine ne rend plus jamais son `ECHEC`
terminal, `ctx.echecs` n'augmente plus, et la boucle tourne sans fin. Passe
`ROULIS_REFUSES_MAX = 4` angles, la reponse d'origine repasse.


### Ajoute — yolo26 entraine sur les 8 pieces peintes, et vue deux cameras (18/09)

- **`.venv/bin/python scripts/yolo26_visualisation.py [--camera arducam|svpro]
  [--modele <best.pt>]`** — vue en direct des deux cameras avec les 8 pieces du
  dossier nommees par yolo26, compte sur 8 et temps d'inference par camera.
  Aucun mouvement du robot. L'exposition de l'arducam est **surveillee** (relue
  toutes les 4 s, reecrite seulement si le driver l'a relachee) et son etat
  affiche : `expo 75` en vert, `AUTO (157)` en rouge avec le nombre de remises.
- **`scripts/tri_couleur.py`** — chaine couleur et taille, successeur de
  `tri_taille.py` pour les pieces peintes. Nouvelles options `--extrinseque`
  (travailler sur une autre camera que l'arducam) et `--par-aire` (vue rasante).
- **8 classes aux noms du dossier de fabrication**, indices **figes** 0-7 :
  `bac_rouge` `bac_jaune` `bac_vert` `bac_bleu` `cube_rouge` `pave_jaune`
  `cylindre_vert` `cube_bleu`.
- **Pourquoi entrainer** : yolo26 COCO est aveugle a ces pieces — 3 detections
  sur toute la scene (clavier x2, ciseaux), **zero sur la planche**.
- **Teintes MESUREES sur la peinture**, pas tirees du SDF (qui donne bleu 116 et
  vert 62 au lieu de 98 et 39). La teinte nomme ; la saturation ne tranche que
  le jaune, seule couleur dont le bois partage la teinte (bois H 16, jaune 21).
- **`SATURATION_JAUNE` 230 -> 220**, mesure sur les deux cameras : bois arducam
  218 au q99,9, pave jaune SVPRO 226. A 230 le pave SVPRO etait rejete a trois
  unites pres — cause du `pave_jaune` absent de toutes les trames SVPRO.
- **`range_par_aire()`** — en vue rasante le controle dimensionnel est faux (un
  cube de 50 sort a 79 x 48 mm) ; l'aire en pixels separe le bac de son objet
  d'un facteur 2,2 a 4,9. Une couleur qui ne donne pas exactement deux taches
  sur la planche est abandonnee : on ne devine pas.
- **La boite etiquetee suit l'obliquite** : contour en vue plongeante, boite du
  detecteur en vue rasante (ou le contour vaut 60 a 151 % de celle-ci).
  **L'apercu trace desormais la boite reellement ecrite**, sans quoi la
  relecture ne garantit plus rien.
- Resultat (`pieces_v3_yolo26s`, 17 images) : arducam **8/8 hors echantillon**
  (conf. moy. 0,82, minimum 0,44), SVPRO **6/8 -> 8/8**.

### Mesure — regler les augmentations de yolo26 ne sert a rien sur 17 images (18/09)

- Quatre recettes comparees, puis **la meme recette relancee avec trois
  graines** : l'ecart du seul tirage vaut **0,186** en moyenne quand l'ecart
  attribue a la recette vaut **0,035**. Le bruit est cinq fois l'effet.
- Consequence : **aucune recette n'est validable** sur ce jeu, et celle qui
  semblait gagner avait eu de la chance avec sa graine. Le seul levier est un
  jeu d'images aux dispositions variees, sur les deux cameras.
- L'ajout d'obliquite (`degrees`, `shear`, `perspective`) est nuisible ici
  (moyenne 0,559 contre 0,816) : sur des images quasi identiques elle ajoute du
  bruit au lieu de remplacer de vraies vues.
- **La mAP des runs ne veut rien dire** : `train` et `val` pointent sur le meme
  dossier. Juger au comptage sur des trames hors echantillon.

### Ajoute — tri par taille des pieces noires, vision seule (15/09)

- **`.venv/bin/python scripts/tri_taille.py [--image photo.png] [--ordre cube_50 cube_40 pave]`**
  classe bacs et objets du dossier `pick_and_place_sorting.sdf` (bac 105 x 105 x 30,
  cube 50, cube 40, pave 50 x 30 x 40), tous imprimes en noir. Aucun mouvement du
  robot : classe, centre en mm, cotes, angle du grand cote, hauteur de prise et bac
  vise (bacs numerotes de gauche a droite dans l'image arducam).
- Chaine : boite YOLOE-26l (ou chercher) -> pixels plus sombres qu'un seuil mesure
  sur le bois (ce qui est noir) -> rectangle d'aire minimale de la tache la plus
  proche du centre -> passage en mm a la hauteur de chaque hypothese (dessus de la
  piece), pave teste sur ses trois faces -> debord des contours mesure sur les bacs
  (105 mm connus) et retire.
- Pourquoi ce seuil : pieces a 13-23 en niveau de gris, bois a 45-50, Otsu a 38-42
  prenait les ombres (bacs a 140 mm). Seuil = 5e centile + 0,35 x (mediane - 5e).
- Resultat sur le banc (luminance 60) : 6/6 pieces classees comme l'operateur les
  a posees. Pieces a espacer d'environ 2 cm (un pave colle a un bac se soudait a
  lui) ; cube 50 / cube 40 / pave ne different que de 10 mm.

### Modifie — la fenetre de calibration ouvre l'apercu des marqueurs des deux cameras (15/09)

- Au lancement de `lancer_pick_dashboard.py`, la question « Voulez-vous faire la
  calibration extrinseque ? » ouvre `apercu_marqueurs.py --camera les-deux` : les
  croix de l'extrinseque en service et l'ecart en mm disent s'il faut calibrer.
- L'apercu tient les cameras. Il s'ouvre apres le controle de depart et se ferme
  avant tout ce qui les lit : « Oui » (calibration), « Relever la planche »,
  « Apprendre la pose », puis « Ouvrir le dashboard » ou la croix de la fenetre.
  Il revient apres la calibration pour verifier les croix.
- Pause de 1,5 s apres chaque fermeture : une camera rouverte trop tot s'ouvre sans
  image (dashboard « en attente de flux », 15/09).
- Verifie hors camera : ouverture, refus pendant un controle, fermeture a la sortie,
  aucune reouverture apres. `pick_dashboard.py` non modifie.

### Ajoute — apercu des 4 marqueurs, arducam et SVPRO, avec controle de l'extrinseque (15/09)

- **`.venv/bin/python scripts/apercu_marqueurs.py [--camera arducam|svpro|les-deux]`**
  (defaut : les deux, cote a cote). Pour 19/23/25/26 : cadre colore selon la
  distance au bord de l'image, croix a l'endroit ou l'extrinseque EN SERVICE
  attend le marqueur, ecart en mm a la reference `planche_actuelle.yaml`
  (mesuree au robot), meme verdict que la fenetre de calibration (< 2 mm rien a
  faire, < 20 conseillee), luminance comparee aux calibrations acceptees (83-85).
- `--image photo.png --camera ...` : meme controle sur une photo, apercu annote
  ecrit a cote. Aucun mouvement du robot.
- Remplace l'usage de `svpro_regler_4_marqueurs.py` (SVPRO seule, sans controle
  de l'extrinseque). Sur les photos du 15/09 : SVPRO 1,6-4,6 mm ; arducam 8,5-9,5 mm
  environ 20 min apres sa calibration de 15:03, ecart presque uniforme, donc
  camera probablement effleuree avant le deplacement volontaire de 27 mm.

### Ajoute — classe `main` dans le jeu d'images YOLO, annotee par MediaPipe (15/09)

- Premiere etape de la remise de balle dans la main. `yolo_capture.py` ajoute la
  classe `main` (`hand` sur YOLOE-26l, seuil 0,15), en derniere position pour que
  les etiquettes deja enregistrees gardent leurs numeros.
- **`/usr/bin/python3 scripts/yolo_capture.py annote-mains`** reecrit les boites
  `main` de tout le dossier avec MediaPipe Hands (reperes + marge de 10 %), garde
  les autres classes, retire un `objet` pose sur la main et liste les images sans
  main a verifier. MediaPipe sert seulement a annoter : le detecteur reste YOLO.
- Mesure sur 5 prises : YOLOE `hand` 0/5 arducam et 1/5 SVPRO ; MediaPipe 3/5 et
  5/5 (confiance 0,96-1,0). Il rate la main vue de profil depuis le dessus.
- Fenetre de test hors depot : quand les deux cameras voient la main, la
  triangulation donne des rayons a 1-13 mm et des hauteurs credibles (82-314 mm),
  sur 28 positions.

### Corrige — extrinseque arducam calibree contre des marqueurs mesures AU ROBOT (15/09)

- **Cause des 5 a 10 cm d'ecart pince-balle** : `planche_actuelle.yaml` avait ete
  releve a travers une extrinseque deja fausse ; chaque recalibration recopiait
  l'erreur et le controle (camera contre elle-meme) affichait 0,3 mm. Mesure au
  robot : l'arducam voyait les marqueurs a 40-100 mm de leur place, la SVPRO a
  62-97 mm, en sens opposes.
- **`training/calibration/planche_actuelle.yaml`** : 19 et 23 mesures au robot
  (pince placee a la main, codeurs lus sans ordre moteur), 25 et 26 deduits de la
  forme vue par l'arducam posee sur ces deux points.
- **`training/calibration/arducam_extrinsic_pick.yaml`** (desormais versionnee) :
  recalibree sans `--force`, leave-one-out 1,4-2,7 mm, RMS 0,42 px, controle
  0,22 mm.
- **Balle saisie du premier coup** : descente a 0,5 mm en XY, statut 2 angle 53.
  Un essai.
- SVPRO non recalibree (marqueur 25 au bord de l'image). Methode et essais
  refuses : `docs/PICK_AND_PLACE_REAL.md`, « Calibration contre le robot ».

### Ajoute — YOLOE-26 dans pick_dashboard (15/09)

- **`/usr/bin/python3 scripts/lancer_pick_dashboard.py --yolo [--inventaire robot=4 scotch=2]`.**
  `pick_dashboard.py` n'est pas modifie : `scripts/yolo_dashboard.py` remplace
  `Vision.objets` de l'ARDUCAM, `scripts/yolo_service.py` fait tourner YOLOE-26
  dans le `.venv` (GPU) et recoit les images par un tube, comme `aruco_service.py`.
- **Classes.** Cylindre (26l par le nom `tape roll`/`bottle cap`) -> `scotch`,
  petit carton ; tout autre objet (26l sans consigne, image a 960 px) -> `robot`,
  grand carton, avec les hauteurs de prise et le couple du robot. Le nom du mode
  sans consigne ne suffit pas pour le cylindre (`adhesive tape` 3/5, puis
  `beeper`, `opal`). La SVPRO garde les heuristiques (ses taches heritent du
  nom arducam).
- **Balle : le jaune d'abord, YOLO quand il ne la voit pas** (26s `tennis ball`,
  cercle englobant de la silhouette, sur la planche, image de moins de 0,5 s).
  Sur les 6 photos : YOLO la trouve 6/6, a 0,6-3,2 mm du centre jaune. Proche
  mais pas identique : la carte de correction a appris sur le jaune et
  `_detecte_balle` refuse des echantillons ecartes de plus de 3 mm, d'ou le jaune
  en premier. Dans la pince, seul le jaune la voit. La balle YOLO n'entre jamais
  dans la liste des objets.
- **Jugement par les fonctions du dashboard** : planche (>= 50 %), marqueurs
  DETECTES (>= 50 % hors carre ; le 19 sortait `keycard` 0,91 et passait le
  masque de planche, projete par l'extrinseque decalee), dernier carre des
  marqueurs de planche retenu quand une main les cache, silhouette du bras
  depuis les angles (<= 40 %), jaune <= 60 % (balle 90 %, cylindre vert
  13-32 % : le seuil 0,25 d'origine le jetait), grand cote <= 200 mm, rien a
  moins de 130 mm d'un marqueur de carton (choisi, non mesure), doublons.
- **YOLO en tache de fond** : 59-76 ms par image, plus que les 60 ms du
  rafraichissement. `objets()` soumet l'image et juge le dernier resultat sur
  sa propre image : 4-7 ms par appel, une image de retard. Service arrete ->
  retour au detecteur couleur/forme, annonce une fois.
- **Degagement puis « rien vu » : jamais sur une image d'avant.** Le cycle
  degage deja le bras (balayage J1 a la pose d'observation) quand la vue de
  dessus ne voit pas l'objet, et l'oublie s'il reste invisible partout. Or
  `_detecte_objet` lit la liste de la derniere image traitee sans attendre :
  avec une image de retard, un objet que le bras venait de decouvrir aurait ete
  declare invisible, puis oublie. Depuis le fil du robot, `_detecte_objet`
  attend donc un resultat YOLO pris apres son appel (210-245 ms mesures, 1 s au
  plus), mais seulement pour CHOISIR une cible (degagement, aucune classe en
  cours) : `cible_a_bouge` interroge aussi pendant l'approche, ou une image de
  retard ne coute rien. Depuis le fil graphique, jamais.
- **`--inventaire`** : sans lui une categorie est « finie » des le premier depot
  (`robot` 1, `scotch` 2).
- Sur les 6 photos arducam du 15/09, vraie `Vision` et vrais marqueurs :
  cylindre 5/5, aucun faux objet (marqueur 19 ecarte, y compris cache par la
  main). Tests : `tests/test_yolo_dashboard.py` 26/26, `test_correction_vision`
  23/23. **Non teste sur le robot.**

### Ajoute — jeu d'images YOLO du pick, pre-annote (15/09)

- **`scripts/yolo_capture.py`.** `capture` prend l'arducam puis la SVPRO
  (une camera ouverte a la fois) a chaque Entree, sans mouvement du robot ni
  commande de pince, et ecrit images brutes, labels YOLO, apercus et
  `data.yaml` sous `training/yolo/captures/`. `preannote DOSSIER` fait la meme
  pre-annotation sur des images existantes. Classes : balle, scotch, robot,
  mors.
- **Pre-annotation a relire.** `balle` (seuil HSV du dashboard) est juste sur
  les 14 vues SVPRO du 14/09. `mors` (zones sombres autour de la balle) ne
  l'est pas : base du robot et cable pris pour des mors, mors loin de la balle
  ignores. `scotch` et `robot` sont a annoter a la main.
- **YOLO-World (`yolov8s-worldv2.pt`) ne remplace pas l'annotation** : balle a
  0,67 degagee sur l'arducam, perdue sous la pince et sur la SVPRO, mors jamais
  detectes.
- **YOLO26 COCO non plus** (`yolo26s/m`) : balle 0,76 sur la SVPRO, absente
  sur l'arducam. **YOLOE-26 par le nom** est le meilleur point de depart :
  `tennis ball` 0,45 et `robot arm` 0,78 sur l'arducam, `tennis ball` 0,19 sur
  la SVPRO, pince ratee. Une seule photo testee.
- **YOLOE-26 branche dans la fenetre de capture** (`.venv/bin/python`,
  detecteur par defaut ; `--detecteur hsv` sous `/usr/bin/python3` sans torch).
  Classes : balle, cylindre, cube, mors. Deux modeles combines, un seuil par
  objet : balle `tennis ball` sur 26s (seuil 0,10), cylindre `tape roll` /
  `bottle cap` sur 26l (seuil 0,40), cube par la couche `objet` ci-dessous
  (jamais trouve par son nom en direct). Sur les 12 photos du 15/09 : balle
  12/12, cylindre 5/5 arducam et 2/2 SVPRO quand son dessus est visible, aucun
  faux positif (la base du robot a 0,12 et la balle vue `bottle cap` a 0,33
  sont sous le seuil). 14 ms par vue sur la RTX 4000 Ada.
- Poids sous `weights/yoloe/` (yoloe-26s/26l-seg.pt, encodeur de texte
  mobileclip2_b.ts, 360 Mo), non versionnes.
- **Balle dans la pince : YOLOE a 0 de confiance** (26s comme 26l) sur 11 des
  14 vues SVPRO des saisies du 14/09. Le seuil jaune du dashboard la complete
  quand YOLOE ne la trouve pas (« balle couleur ») : 14/14.
- Mors pre-annotes : boites d'objets detectes retirees (le dessus noir du
  cylindre passait pour un mors) et deux zones exigees (une zone seule etait
  toujours cable, pied d'ecran ou base), et silhouette du bras exigee dans la
  zone (le cable au bord de la planche passait pour une paire, scene chargee du
  15/09). Resultat : mors sur 11 des 12 vues pince autour de la balle (pas
  `remontee`, pince deja remontee), sur aucune des 2 pince loin, aucun faux mors sur les 6
  photos du 15/09.
- **Classe `objet` : tout ce qui est pose sur la planche.** YOLOE-26l sans
  consigne (`yoloe-26l-seg-pf.pt`, 4 585 noms) ; noms approximatifs (balle =
  `opal`, cylindre = `adhesive tape`) mais boites justes, et il trouve le
  cylindre vu de cote que le nom ratait (3/3). Filtres : point de contact
  converti en mm par les marqueurs 19/23/25/26 (homographie a 4 marqueurs
  gardee une fois obtenue, derniere transformation gardee si une main les
  cache), dans la table (X -50..575, Y -212..246 mm), hors base (120 mm) et
  hors marqueurs (45 mm), boite <= 5 % de l'image, confiance >= 0,35 (pince et
  cable a 0,25-0,29), et hors silhouette du bras (`white robot arm` sur 26s,
  0,79-0,98). Sur les 14 vues de saisie du 14/09 : plus aucun faux objet
  (marqueur 23 cache et corps de pince souleve ecartes). Limite : un objet
  inconnu tenu dans la pince est ecarte avec le bras. 43 ms par vue.

### Modifie — la carte de correction survit a un deplacement de camera (14/09)

- **`scripts/correction_vision.py` passe a deux couches.** L'ecart
  vision -> reel est separe en une couche **camera** (4 parametres par
  extrinseque : translation, rotation, hauteur) et une couche **robot**
  (affine + Shepard sur le residu) commune a toutes les extrinseques. Chaque
  echantillon porte l'empreinte de l'extrinseque sous laquelle il a ete vu.
  Apres une recalibration la couche camera repart de zero, la couche robot est
  gardee ; l'extrinseque est relue a chaque trame, la bascule est automatique.
- **L'apprentissage sur prise confirmee est retire : il n'apprenait rien.** La
  descente est asservie sur la cible et la pince adaptative recentre la balle
  en se fermant : (cible, pointe) recopiait la correction deja appliquee.
- **Test de saisie apres la calibration.** `pick_dashboard.py` pose, apres la
  question de calibration, « Faire le test de saisie ? » (Oui par defaut apres
  une extrinseque neuve). Rien ne demarre seul : une fois la boucle lancee
  comme d'habitude, la premiere prise confirmee de **chaque objet** (balle,
  scotch, robot) est **relachee sur place**, le bras se degage, l'arducam le
  relit (8 vues, dispersion <= 3 mm), et l'ecart position reelle - vision de
  cette extrinseque entre dans la carte. Ensuite le pick and place tourne
  normalement avec la correction. Le cycle
  s'arrete en mode pas a pas ; en automatique la boucle reprend la balle,
  corrigee. Balle qui roule, extrinseque changee ou ecart hors borne : rien
  n'est appris.
- **La correction s'applique enfin a la cible reellement visee.** Elle ne
  touchait que l'arducam seule : des que la SVPRO voyait aussi la balle, la
  fusion repartait du pixel brut et le bras descendait sans correction. Elle
  est desormais posee sur `Fenetre._detecte_balle` (toutes sources ; sans terme
  de hauteur quand la fusion a mesure la hauteur), et sur les **autres objets**
  vus par l'arducam (scotch, robot), toujours sans modifier `pick_dashboard.py`.
- **Tournee des 4 coins** (`lancer_pick_dashboard.py --tournee`) : le meme
  geste en quatre points fixes de la zone de prise — pas les marqueurs, 25 et
  26 sont hors d'atteinte (643 et 609 mm) — dessines dans la vue arducam.
- `--valider` ajoute la **validation par transfert** : chaque extrinseque
  predite par les autres seules, soit la situation juste apres recalibration.
- Tests : `tests/test_correction_vision.py` 23/23. **Pas encore essaye sur le
  robot.**

### Corrigé — tri quatre objets : jeux de données au format LeRobot v3.0, chargés et testés avec SmolVLA (05/10)

- `scripts/port_bag.py` réécrit sur l'écrivain de LeRobot (`LeRobotDataset.create`
  / `add_frame` / `save_episode`). La première conversion ne se chargeait pas
  et comportait quatre défauts : action = état au même instant (le
  convertisseur avait décalé l'indice), horodatages en temps mural de
  réception, clé caméra différente selon la partie, ni statistiques ni index
  global. Désormais : **action[t] = état[t+1]** (aucun topic de commande n'a
  été enregistré ; dernière image de chaque épisode retirée),
  `timestamp = frame_index / 30`, appariement image–état sur l'horodatage
  d'en-tête (temps simulé), une seule clé `observation.images.top`.
- **Vérifié hors ligne avec lerobot 0.4.4** (épinglage provisoire, en un seul
  endroit : `scripts/requirements-lerobot.txt`) : 48 / 12 épisodes, 29 687 /
  7 411 images ; action[t] = état[t+1] sur chaque ligne ; l'image renvoyée par
  le chargeur est identique à l'image décodée du MP4 au même indice ;
  statistiques présentes.
- **Test d'entraînement SmolVLA sur CPU** (`lerobot/smolvla_base`, lot de 1,
  10 pas) : perte finie à chaque pas, ~4,1 s par pas, 3,5 Go de RAM au plus,
  100 M de paramètres entraînables sur 450 M (expert d'action seul).
- `distractors_moved` et la configuration caméra de chaque épisode dans
  `meta/episodes_extra.jsonl` (l'écrivain 0.4.4 ne stocke pas de champ
  par épisode personnalisé).
- Contrats : l'état désiré du contrôleur et la commande de pince ajoutés en
  canaux `adjunct` pour les prochains lots ; clé caméra unifiée.
- Documentation : rapport EN/FR (HTML + Word) avec une nouvelle §28 ;
  spécification, annexe C ; partage Rôle A / Rôle B retiré de tous les
  documents du projet (une seule personne, un seul portable WSL2) ; la
  procédure d'entrée dans le conteneur (`docker exec -it gazebo_to_lerobot bash`)
  ajoutée là où elle manquait.

### Ajouté — tri quatre objets : lot de 60 épisodes, jeux de données, deux launch files (04/10)

- **Lot de 60 épisodes, 60/60 PASS du premier coup**, sous une seule version
  de code (`f977d7af65dc`), sur un seul portable WSL2 : aucune reprise,
  aucun renvoi de trajectoire, images complètes partout. Converti en
  `mycobot_sorting_train` (48 épisodes, 29 687 images) et
  `mycobot_sorting_heldout` (12 épisodes, 7 411 images). **Corrigé le 05/10 :
  29 687 / 7 411** après reconversion (action en avance d'une image, horodatage
  en temps mural, clé caméra différente selon la partie, pas de statistiques) ;
  voir l'entrée du 05/10 ci-dessus. Détail :
  `Headless_Task-Grounded_Pick-and-Sort-and-Place_in_Gazebo/MEASUREMENTS.md` §10.
- **Deux launch files** dans `launch/` : `pick_and_sort_and_place_demo.launch.py`
  (GUI Gazebo, reste ouvert) et `pick_and_sort_and_place_no_gui_demo.launch.py`
  (headless, code de sortie 0 = PASS, 1 = échec, 2 = argument invalide),
  `episode:=N` choisit une ligne de la matrice. Orchestrateur
  `scripts/run_demo.py` ; `scripts/run_gui_demo.sh` lance la GUI en une
  commande sous WSL2.
- **Bacs : ouverture 80 mm**, parois 3 mm (86 mm hors tout), bac bleu déplacé
  de 10 mm en −y. Les bacs de 100 mm s'interpénétraient (rouge/vert 15 mm) :
  atterrissages inclinés et faux `WRONG_BIN`. Une ouverture de 70 mm a échoué
  à la sonde (cubes calés sur le rebord à 28°).
- **Dépose à lacet fixé** (`precompute_ik.py`) : en se fermant, les mors
  mettent le cube d'équerre avec la pince, donc le cube atterrit au lacet
  monde de la pince à la dépose (modulo 90°). Les boîtes sont lâchées
  d'équerre avec le bac (0/90/180/270° pour les cubes, 90/270° pour la boîte
  jaune non carrée). Avec un lacet libre, aucune géométrie de bac ne pouvait
  convenir.
- Placement des objets non cibles : exclusion autour des bacs calculée sur le
  vrai carré, et non plus sur un cercle centré (`make_matrix.py`).
- `weld.py` : la soudure est confirmée par le plugin et republiée si besoin
  (course au chargement, cause de l'épisode 13 tenu en réserve).
- `port_bag.py` reporte `distractors_moved` dans `meta/episodes.jsonl`.
  L'épisode 12, qui a poussé le cylindre vert de 22,9 mm avec le mors ouvert
  (cause vérifiée sur l'enregistrement), est conservé et étiqueté.
- `run_pick_and_place.py` enregistre désormais le lacet et l'inclinaison à
  l'atterrissage (pour le prochain lot).
- Contrôleur : tolérances de but 0,026 rad, `goal_time` 1,0
  (`Gazebo_to_LeRobot_Pipeline/overrides/.../controller.yaml`).

### Ajouté — démo pick-and-place GUI regardée sous WSL2, en une commande (03/10)

- La démo GUI du POC headless (`pick_and_place_demo.launch.py`, §15 du
  rapport) a été **exécutée et regardée de bout en bout dans Gazebo** pour la
  première fois, sur un portable WSL2, en partant d'une machine sans image ni
  conteneur. Résultat : `motions_ok=True placed_on_plate=True grasp_held=True`.
- Nouveau
  [`Headless_Task-Grounded_Pick-and-Place_in_Gazebo/scripts/run_gui_demo.sh`](Headless_Task-Grounded_Pick-and-Place_in_Gazebo/scripts/run_gui_demo.sh) :
  `docker exec -it gazebo_to_lerobot /workspace/htgpp/run_gui_demo.sh` lance
  toute la démo avec `DISPLAY=:0`, un rendu OpenGL logiciel et la caméra
  cadrée sur le bras, et nettoie `move_group`/Gazebo à la sortie.
- Rapport EN/FR (HTML + Word) : nouvel addendum **§16–30**, pas à pas, avec
  pour chaque problème son symptôme à l'écran, sa cause et sa correction.
  Cinq problèmes : démon Docker à lancer à la main (pas de systemd dans WSL),
  **`moveit_py` absent de l'image** (signalé à tort comme « no reachable IK
  solution »), **simulation figée** par le `DISPLAY=172.24.112.1:0` de l'hôte
  transmis au conteneur, **fenêtre Gazebo blanche** (D3D12 = OpenGL 4.1 sans
  compute shaders), caméra bloquée au loin par le mode Follow.
- Non modifiés, corrections proposées : `Dockerfile` (ajouter
  `ros-jazzy-moveit-py`), `run.sh` (`DISPLAY=:0` sous WSLg), `run_demo.py`
  (afficher la vraie erreur de l'IK).

### Modifié — l'évaluation RoboPEPP est menée par ABMI Lyon (23/09)

- Licence **open-source**, évaluation **conduite par ABMI Lyon** — qui tient
  aussi le banc définissant la baseline métrologique. UC3 et UC4 peuvent donc
  être menés par les mêmes mains, sur le même banc, dans une seule campagne :
  c'est la plus grosse source d'incomparabilité entre deux évaluations qui
  disparaît.
- Deux points restent à verrouiller, consignés dans la spécification : le
  **lien du dépôt** (sans lui, personne ne saura que l'évaluation existe) et la
  **licence exacte**. Ce dépôt est sous Apache-2.0 ; MIT, BSD ou Apache
  s'intègrent sans difficulté, mais **GPL ou AGPL imposeraient leurs conditions
  à ce qui embarque la brique**. À trancher avant d'écrire `pepp_localizer`,
  pas après.

### Ajouté — spécification d'évaluation des briques interchangeables (22/09)

- [`docs/SPEC_VALIDATION_BRIQUES.md`](docs/SPEC_VALIDATION_BRIQUES.md) définit
  **comment on tranche entre deux technologies concurrentes**, DREAM contre
  RoboPEPP pour la première. Point d'appui : `pick_and_place_aruco_node` ne
  connaît pas sa source de pose — `/aruco/object_pose` + `/aruco/workspace_valid`
  est **déjà un port enfichable**, avec deux fournisseurs interchangeables en
  service. Une brique candidate s'y branche sans qu'un seul élément en aval
  change, ce qui est la condition d'une comparaison honnête.
- Quatre cas d'usage dont **deux témoins** (simulation sur vérité terrain,
  banc réel sur ArUco), le budget d'erreur que le banc de Lyon peut réellement
  résoudre, et trois épreuves obligatoires — anti-circularité, point de vue
  tenu à l'écart, observabilité déclarée.
- Cinq décisions sont explicitement laissées à l'équipe, dont le seuil
  d'acceptation et le nombre d'essais, fixé avant de commencer.
- **RoboPEPP est en cours de test et de validation**, hors de ce dépôt — aucune
  branche, aucune PR, aucun fichier n'en porte trace ici. La spécification
  énonce donc les cinq mesures que cette évaluation doit produire pour être
  **opposable** à DREAM, à commencer par l'épreuve d'anti-circularité. Menée
  hors de ce cadre, elle risque de produire des chiffres incomparables et de
  devoir être refaite.

### Corrigé — `aruco_localizer` envoyait un modèle 3D deux fois trop petit (22/09)

- `workspace_markers.yaml` écrit `marker_size_mm: 50.0` ; le chargeur ne lisait
  que la clé `marker_size_m`, absente, et se repliait **silencieusement** sur le
  défaut du nœud, **0,025 m**. Les coins envoyés à `solvePnP` faisaient donc
  ±12,5 mm pour des marqueurs de 50 mm, alors que les centres étaient justes —
  un système géométriquement incohérent.
- Le chargeur accepte désormais les deux clés, `marker_size_mm` étant converti.
- **Toute mesure de localisation ArUco antérieure est suspecte** et doit être
  reprise. Trouvé en instrumentant la spécification ci-dessus, pas par un essai.

### Ajouté — trois briques VLA, mergées sans jamais passer par ce fichier (22/09)

Les PR #12 et #13 ont ajouté **trois répertoires de premier niveau** et leur
documentation propre, sans qu'aucune entrée n'apparaisse ici ni dans
`INDEX.md`. Rattrapé. Les portées diffèrent nettement et ne doivent pas être
confondues.

**`Gazebo_to_LeRobot_Pipeline/` et `ROS2_to_RLDS_Conversion_OpenVLA/` (PR #12)
sont des preuves de tuyauterie, pas des entraînements.** Épisodes ROS2 →
LeRobot v3.0, puis → RLDS/TFDS, le format d'Open X-Embodiment, via un fork du
convertisseur maintenu par le premier auteur d'OpenVLA. Le contrat est respecté
à la lettre — `state` 8-dim ↔ `POS_QUAT`, `action` 7-dim ↔ `EEF_POS` — et
l'enregistrement dans les configs, transforms et mixtures d'OpenVLA est
réellement testé : `test_openvla_transform.py` stubbe `prismatic` pour importer
les vrais fichiers sans torch. **Deux épisodes de mouvements scriptés, aucune
tâche réelle.** Quatre réserves relevées à l'audit, aucune bloquante pour une
preuve de tuyauterie : la vérification FK est une pose statique affichée et non
assertée ; la convention de repère du delta de rotation (`R_i⁻¹·R_j` = repère
**outil**) n'est écrite nulle part ; le signe du gripper vient d'un visionnage ;
le recadrage 320×240 → 224² jette ~25 % du champ horizontal.
Documentation : `docs/PIPELINE.html` et `.docx` dans chacun des deux.

**`Headless_Task-Grounded_Pick-and-Place_in_Gazebo/` (PR #13) va plus loin** :
**20 épisodes** enregistrés en Gazebo headless, portés en deux jeux au format
LeRobot — `mycobot_pick_place_train` (épisodes 1-15, caméra frontale, 2670
images) et `mycobot_pick_place_heldout` (16-20, `/synth_camera_right`, 927
images). **La coupure tient un point de vue à l'écart, pas seulement des
images** : c'est exactement la lacune que `CLAUDE.md` reproche au jeu de
validation DREAM, dont les 800 images venaient toutes d'une seule vue.
- **La saisie est une attache simulée, pas une préhension physique**, et le
  document le dit en titre de section. Le problème de saisie n'est pas résolu.
- Mesures honnêtes et chiffrées : facteur temps réel **0,082** (un trajet de
  6-8 s de simulation coûte 60-80 s de temps réel, un cycle complet 5 à 7 min),
  décalage des doigts **~0,10 m** sous `gripper_base`, et un blocage de ~2,9 h
  observé dans une trajectoire dont la cause n'est pas isolée — d'où la
  consigne de superviser les runs.
- Documentation : `MEASUREMENTS.md` (runs 1-18, confiance annoncée par item),
  `doc/headless_pick_and_place_specification.md` et les rapports HTML/Word.

### Ajouté — intégration continue, et le test qui manquait (22/09)

- **`.github/workflows/ci.yml`.** Deux travaux : contrôles statiques (chaque
  `.py` suivi compile, chaque `package.xml` est du XML valide, `CITATION.cff`
  porte ses champs obligatoires, tous les liens internes résolvent) et une
  construction `colcon` réelle dans un conteneur `ros:jazzy-ros-base`.
- **`tests/test_launch_files.py`** appelle `generate_launch_description()` sur
  les 23 fichiers de launch. C'est le test qui manquait : `sim_grasp.launch.py`
  est resté inchargeable douze jours sans que rien ne le signale. Vérifié en
  réintroduisant le bug d'origine — le test le rattrape.
- `.github/known-broken-links.txt` recense 9 cibles de liens jamais commitées.
  C'est une **dette explicite**, pas une exception : la CI échoue sur tout lien
  cassé qui n'y figure pas.
- Gabarits d'issue et de pull request, `SECURITY.md`, et
  `mycobot_description/README.md` — la convention ROS veut un `README.md` par
  paquet, celui-ci n'en avait pas.

### Supprimé — `bridge_pi_debug.py`, jamais exécutable (22/09)

- Le fichier avait **un seul commit dans son histoire, en mars 2026, et il y
  était déjà corrompu** : quatre shebangs concaténés sur la première ligne,
  en-tête et corps entrelacés, 157 lignes de plus de 120 caractères, et des
  renvois à ROS *galactic*. Il n'a jamais pu démarrer.
- Personne ne l'a vu parce que rien ne compilait les fichiers Python du dépôt.
  C'est le premier contrôle de la CI qui l'a fait tomber.
- `docs/TEST_COMPLET.md` et `docs/DEBUG_CONNECTION_GUIDE.md` disaient pourtant
  de le lancer sur la Pi. Les deux portent désormais un avertissement et
  renvoient vers `scripts/gripper_bridge.py`.

## [1.17.0] - 2026-09-22

Première version taguée du dépôt. Le CHANGELOG annonçait suivre le *Semantic
Versioning* depuis ses débuts et numérotait ses sections, mais **aucune version
n'avait jamais été taguée dans git** : les numéros ne renvoyaient à rien
d'accessible. `v1.17.0` marque l'état qui suit, et les sections ci-dessous
couvrent tout ce qui séparait cette version de la 1.16.0 du 13/07.

### Mesuré — la remontée verticale ne corrige pas le cylindre, qui échoue au hasard (22/09)

Hypothèse testée puis **rejetée**, code annulé, rien n'est conservé dans l'arbre.

`move_to` interpole en **articulaire** : entre deux poses verticalement
alignées la pointe décrit un arc. Mesuré sur la remontée du bac vert, 28 → 110 mm
en un seul segment : **7,3 mm de flèche latérale**, pour 2,5 mm de jeu seulement
autour du cylindre au dégagement — le doigt revient donc le pousser. Remplacer ce
segment unique par un escalier de paliers de 20 mm (`solve_column` sur les
hauteurs intermédiaires, φ figé) ramène la flèche à **0,33 mm**, vérifié hors
ligne, sans saut de branche, par bonds articulaires de 8 à 11°.

**Sept cycles plus tard, le cylindre échoue toujours 4 fois sur 7.** Et les six
cycles instrumentés commandent une géométrie **identique** — φ = 120° à la
saisie comme au bac, mêmes hauteurs — pour trois réussites et trois échecs. La
divergence n'est donc pas dans la planification.

- Les écarts d'échec vont de **24 mm à 1 132 mm**, l'objet finissant tantôt au
  sol (z = 0,022) tantôt perché sur un rebord (z = 0,052). Une éjection
  métrique est une signature de pénétration de contact, pas de roulement.
- **`blue_cube` a échoué lui aussi** une fois (+142/−89 mm), ce qui n'était
  jamais arrivé. Sa garde latérale au dépôt n'est que de 1,5 mm.
- La descente `q_over_bin → q_place` a bien la même flèche de 7,3 mm, mais elle
  **ne peut pas être en cause** : elle culmine à z = 69 mm, au-dessus du rebord
  à 30 mm, et l'encombrement des doigts serrés sur l'objet (40,0 mm) plus la
  flèche donne 47,3 mm pour une paroi à 47,5.

**Conséquence sur la lecture de tous les chiffres de ce banc** : les relevés
« 4/4 » et « 12/12 » du 31/08 comme le « 3/4 » du 22/09 sont des tirages d'un
processus bruité, pas des états déterministes. Toute comparaison entre deux
versions du code demande plusieurs cycles de chaque côté — trois n'ont pas suffi
ici, et auraient fait conclure à une réussite.


### Corrigé — `sim_grasp.launch.py` ne se lançait plus du tout (22/09)

- **Le banc de préhension physique était injoignable depuis le 10/09.** Le
  fichier levait `TypeError: Failed to normalize given item of type '<class
  'list'>'` au chargement, avant même d'ouvrir Gazebo : la paramétrisation du
  monde (`ed486171`) avait écrit
  `PathJoinSubstitution([desc_pkg, 'worlds', [world_name, '.sdf']])`, or cette
  substitution normalise **chacun** de ses éléments et rejette une liste
  imbriquée — que `'<world_name>.sdf'` impose pourtant. Remplacé par une
  concaténation à plat déballée au point d'usage.
- Le défaut arrivait avec la branche pick-and-place, donc **il n'a jamais atteint
  `origin/main`** : il est corrigé avant d'être publié. Les 22 autres fichiers
  de launch du paquet ont été chargés un à un pour vérifier qu'aucun ne porte
  la même construction.

### Mesuré — le dégagement des doigts ne sauve pas le cylindre (22/09)

Premier passage réel du cycle de tri depuis le correctif `aeb39dfc`, en
`headless`, sur `pick_and_place_sorting.sdf`. Deux cycles complets, résultats
identiques : **3 objets sur 4**.

| Objet | Cycle 1 | Cycle 2 | Écart au centre du bac |
|-------|---------|---------|------------------------|
| `red_cube` | ✔ | ✔ | −1/−2 · −0/−2 mm |
| `blue_cube` | ✔ | ✔ | −11/+10 · −13/+11 mm |
| `green_cylinder` | ✘ | ✘ | −81/−122 · −35/−102 mm |
| `yellow_box` | ✔ | ✔ | +0/+0 · +3/+15 mm |

- **La prédiction du correctif est confirmée, dans le mauvais sens** : les
  2,3 mm par doigt gagnés sur le cylindre ne suffisent pas. Il finit à 10 cm du
  bac, poussé vers −Y, une fois au sol (z = 0,025) une fois perché (z = 0,051).
- **Le même cylindre, trié SEUL, réussit** (écart −11/−23 mm). ⚠ L'explication
  d'abord avancée — le poignet à φ = 120° aux échecs contre 105° à la réussite,
  donc une dépendance à l'ordre de tri — **est réfutée plus bas** : sur six
  cycles commandant tous φ = 120°, le cylindre réussit trois fois et échoue
  trois fois. Trois échantillons avaient fait passer une coïncidence pour une
  cause.
- La marge et l'encombrement des doigts sont hors de cause : ils laissent déjà
  2,5 mm de jeu par côté autour du cylindre à l'ouverture.


### Corrigé — le cylindre roulait hors du bac au relâcher (sim de tri, 22/09)

- **`sim_sorting_grasp` écarte les doigts avant de remonter**, au lieu de
  remonter à la largeur exacte de l'objet. À cette largeur les doigts restent
  au contact : sur un cylindre, la remontée glisse sur la surface courbe, fait
  basculer l'objet et le pousse par-dessus la paroi. Nouvelle constante
  `CLEAR_MARGIN_MM = 2.0` et fonction `angle_for_footprint()`, qui inverse
  `_FOOTPRINT_TABLE` pour rendre l'angle le plus ouvert dont l'encombrement
  reste sous `BIN_INNER_HALF_MM − marge`.
- Le dégagement est borné par `min(release, …)` : les doigts ne se referment
  jamais plus que le relâchement, et ne s'ouvrent jamais au-delà de la marge.
  L'encombrement au dégagement reste donc sous les 47,5 mm que la garde
  existante vérifie déjà.
- **Le gain est géométrique, calculé sur `_FOOTPRINT_TABLE`, pas observé**, et
  il dépend fortement de l'objet — demi-encombrement au relâcher → après
  dégagement : `yellow_box` 35,8 → 45,5 mm, `red_cube` 41,0 → 45,5,
  `green_cylinder` 43,2 → 45,5, `blue_cube` **inchangé** (déjà plus ouvert que
  la marge n'autorise). Le cylindre, cas qui motive le correctif, ne gagne que
  **2,3 mm par doigt** : si le basculement persiste, le levier n'est pas la
  marge — la réduire à 1 mm n'en rendrait qu'un de plus — mais la hauteur de
  dépose ou l'ordre remontée/ouverture.

### Corrigé — cinq fichiers de launch pontaient des topics caméra inexistants (22/09)

- **Les 3 caméras secondaires du URDF sont renommées `camera_link_right` /
  `_left` / `_top`, et leurs topics `/synth_camera_right|left|top/image`.**
  Le dépôt vivait avec deux conventions : le URDF publiait `synth_camera_1/2/3`
  quand `pick_and_place.launch.py`, `pick_and_place_sorting.launch.py`,
  `synthetic_data_v2.launch.py`, `synthetic_data_v3.launch.py`,
  `color_object_detector.py` et `synthetic_data_collector_v2.py` s'abonnaient
  déjà à `right/left/top` — **sur rien**, aucun world `.sdf` ne définissant de
  caméra. Les noms de joints (`world_to_camera_right/left/top`) et
  `README_GAZEBO.md` étaient eux aussi du côté `right/left/top` : c'est le
  `_1/2/3` qui était l'exception, tranchée ici en sa défaveur.
  Le correctif du 10/09 avait aligné les liens sur `_1/2/3`, c'est-à-dire du
  mauvais côté — il réparait le parsing URDF sans voir la scission.
- **Recâblés en conséquence** : `synthetic_data.launch.py`,
  `synthetic_data_preview.launch.py` et `synthetic_data_collector.py` (chemin
  v1), seuls utilisateurs de l'ancienne convention.
- ⚠ **Le câblage physique de `synthetic_data_collector.py` est inchangé** :
  `cam_1` reste la caméra du côté +Y, `cam_2` celle du côté −Y, `cam_3` la
  zénithale. Seuls les noms de topics changent. Le commentaire qui appelait
  `cam_1` « left » contredisait le nom du joint (`world_to_camera_right`) et
  le collecteur v2 ; il est remplacé par la position géométrique (+Y / −Y /
  zénith). **Convention tranchée le 22/09 : droite et gauche sont celles de
  l'opérateur**, debout du côté de la caméra frontale (+X) et regardant le
  robot — +Y est donc à sa droite, soit les côtés opposés à ceux du robot,
  tourné vers +X. Les noms de joints existants étaient déjà les bons ; c'est
  le commentaire du collecteur v1 qui avait pris l'autre lecture. La
  convention est désormais écrite dans le URDF, à côté des joints, et dans
  `README_GAZEBO.md`.

### Corrigé — trois régressions d'intégration de la PR #9 (10/09)

Aucune mesure dans cette séance : trois lancements cassés par le merge, chacun
réparé à sa cause.

- **7 nœuds ne trouvaient plus `training/dream`.** Ils remontaient 4 niveaux
  depuis `os.path.abspath(__file__)`, ce qui pointe **hors du dépôt**, et sans
  `realpath` ne suivaient pas le symlink de `colcon --symlink-install` —
  `ModuleNotFoundError` (`mycobot_ik`, `mycobot_fk`) au lancement de
  `sorting_orchestrator`, `pick_and_place_aruco`, `precision_benchmark`,
  `calibrate_hand_eye`, `fk_ee_pose`, `pick_and_place`, `reach_target_aruco`.
  Alignés sur le motif déjà correct de `dream_inference_node.py` :
  `os.path.realpath(__file__)` + remontée de 2 niveaux.
- **Le robot ne se chargeait plus dans Gazebo.** Les joints
  `world_to_camera_right/left/top` de `mycobot_pro_320_pi_gazebo.urdf`
  référençaient des liens `camera_link_right/left/top` **inexistants** (les
  liens définis sont `camera_link_1/2/3`) : `robot_state_publisher` échouait au
  parsing (« child link [camera_link_left] not found »). Résidu de la
  résolution de conflit de la PR #9, où la version des joints a été gardée sans
  aligner les noms de liens.
- **Toute la stack sim tombait au lancement.** `bc5ddbe6` avait ré-écrasé
  l'include rosbridge de `mycobot_teleop.launch.py` avec
  `PythonLaunchDescriptionSource`, qui ne sait pas parser un `.xml`
  (« invalid syntax (rosbridge_websocket_launch.xml, line 1) »).
  `AnyLaunchDescriptionSource` restauré (correctif d'origine `2e57bb18`) pour
  rosbridge, `PythonLaunchDescriptionSource` gardé pour `gz_sim.launch.py`.
  ⚠ **rosbridge lui-même reste bloqué** par un désalignement ABI `fastcdr` au
  niveau de `/opt/ros/jazzy` (`symbol lookup error`) : à corriger côté système
  (apt), indépendant de ce correctif de launch.
### Modifié — le tri de reference est celui a saisie physique (10/09)

- **`sim_sorting_grasp` devient le pipeline de tri documente.** La pince se
  ferme reellement, le contact passe par `gz_ros2_control`, et **chaque prise
  est verifiee sur la pose Gazebo de l'objet** : il monte avec les doigts, ou
  la prise est declaree ratee.

  ```bash
  # Terminal 1 — le banc
  ros2 launch mycobot_gateway sim_grasp.launch.py
  # Terminal 2 — le tri des 4 objets
  ros2 run mycobot_gateway sim_sorting_grasp --ros-args -p use_sim_time:=true
  ```

- **`sorting_orchestrator` et `pick_and_place_node` sont retrogrades** au rang
  de pipelines anterieurs. Ils **n'attrapent rien** : ils appellent le service
  Gazebo `set_pose` pour coller l'objet a l'effecteur pendant le transport.
  C'est ce qui fait **sauter** l'objet au lieu d'etre saisi — un symptome
  regulierement pris pour une panne. Ils datent d'avant la pince modelisee et
  restent utiles pour la perception (HSV + retroprojection).
- La documentation disait l'inverse : le README presentait les deux pipelines a
  teleportation comme les seuls, sans mentionner `sim_sorting_grasp`. README,
  README_GAZEBO et CLAUDE.md donnent maintenant la commande de reference, les
  quatre cibles avec leur largeur de prehension, et le piege des noms.
- Signale aussi que `real_table.launch.py demo:=true` appelle bien
  `sim_sorting_grasp` mais **bride a `only: red_cube`** : pour les quatre
  objets il faut les deux terminaux.

### Corrige — les noeuds de tri ne trouvaient plus le module IK (10/09)

- `sorting_orchestrator.py` et `pick_and_place_node.py` cherchaient
  `mycobot_ik` a deux chemins en dur, dont
  `/home/genji/ros_jazzy/src/mycobot_R6A/training/dream`. Ce dossier **existe
  encore** mais ne contient plus le module, et le garde-fou testait `isdir()`
  au lieu du fichier : un chemin mort etait insere dans le `sys.path` et
  l'import echouait par `ModuleNotFoundError`, tuant le noeud au demarrage.
- Les deux remontent desormais leurs repertoires parents jusqu'a trouver
  `training/dream/mycobot_ik.py`, **en verifiant le fichier**. Plus de chemin
  en dur, et ca fonctionne depuis n'importe quel espace de travail.


### Ajouté — réplique Gazebo du banc réel, plateau bois et apparence réaliste (10/09)

- **`worlds/real_table.sdf`** — le monde ne reproduit plus une table générique
  mais **le poste physique** : plateau **622 × 449 × 8,5 mm**, dimensions
  mesurées le 09/09/2026, et les **quatre ArUco 19 / 23 / 25 / 26 de 50 mm**
  aux positions relevées. Caméra de dessus, cube rouge et bac.
  Lancement : `ros2 launch mycobot_gateway real_table.launch.py`.
- **`models/wood_table/`** — mesh `tabletop.dae` à UV explicites et texture
  albédo reconstruite depuis les photos du plan de travail (pin miel, veinage
  longitudinal, nœuds, joints de planches, usure). Finition PBR métalness 0,
  rugosité 0,65. La provenance et le prompt de génération sont conservés dans
  `models/wood_table/README.md` — la texture est une **reconstruction
  photographique**, les nœuds et rayures sont illustratifs et non mesurés.
  L'épaisseur de collision garde les 8,5 mm mesurés.
- **`models/aruco_19|23|25|26/`** — les quatre marqueurs de la planche, générés
  par `scripts/generate_gazebo_aruco.py`.
- **Apparence réaliste du robot**, optionnelle :
  `robot_appearance:=realistic` donne base grise et coques blanc satiné.
  **Visuel uniquement** — meshes, origines visuelles, articulations, collisions,
  inerties et paramètres de contrôleur sont partagés inchangés. Le rendu
  d'entraînement d'origine reste le défaut.
- **Éclairage de `randomized.sdf` corrigé** : sans bloc `<scene>`, Gazebo
  applique un ambiant très faible et tout ce que le soleil ne frappe pas
  directement virait au gris sombre — le plastique blanc du robot rendait en
  gris moyen. L'ambiant global est relevé pour se rapprocher des captures
  réelles (bureau, fluorescent + lumière du jour, forte composante rebondie).
- **`sim_grasp.launch.py`** accepte désormais `world_name` et
  `robot_appearance` ; le monde n'est plus codé en dur.
- **`sim_sorting_grasp.py`** attend les contrôleurs actifs et les `joint_states`
  au lieu d'un délai fixe, ce qui le rend robuste à un démarrage lent de Gazebo,
  et accepte les positions de bacs en paramètres (`bin_xy.<modèle>`).
- **`mycobot_description/CMakeLists.txt`** installe `models/` — sans cette
  ligne les `package://mycobot_description/models/...` de `real_table.sdf` ne
  se résolvent pas et la scène apparaît sans bois ni marqueurs.
- Documentation : `docs/GAZEBO_REAL_TABLE.md` (construction, coordonnées,
  hypothèses de placement), entrée dans `README_GAZEBO.md`, section dans le
  `README.md` et le tableau de `docs/ARCHITECTURE.md`.

### Corrigé — adresse de la Pi et lecture des angles (10/09)

- Adresse de la Pi unifiée à `10.10.0.224` dans `README.md`,
  `docs/ARCHITECTURE.md` et le paramètre par défaut de `bridge_tour.py`, qui
  annonçaient encore `.221` et `.225`. ⚠ **Cette adresse n'est pas fixe** :
  elle a été observée en `.218` le 07/09 et en `.219` le 10/09. Toujours
  identifier la Pi par un aller-retour TCP sur le port 5005, jamais par un
  `ping` — `.224` répond au ping sans forcément servir le bridge.
- `joint_sync.py` : `bridge_tour` peut regrouper plusieurs réponses dans un
  seul `recv()` TCP, faute de délimitation de trame côté bridge. Le parseur ne
  garde plus que la dernière ligne non vide, ce qui supprime les erreurs
  `eval()` sur du multi-lignes, et reconnaît `ANGLES:` sans distinction de
  casse — `bridge_pi_simple.py` répond en majuscules avec une espace.


### Ajouté — méthodologie des essais de précision et validation de l'extrinsèque (09/09, soir)

- `training/calibration/METHODOLOGIE_PRECISION.md` : ce que `FK(q_lu) − P_cible`
  mesure réellement, la norme ISO 9283, les sept types d'essai, quand une
  référence externe devient nécessaire, et la méthode proposée pour la suite.
- **Validation de l'extrinsèque par leave-one-out**, sans recalibrer :
  `extrinseque_leave_one_out_2026-09-09.csv` + feuille `H` du classeur.
  L'extrinsèque est juste à **5,46 mm** en un point qu'elle n'a pas servi à
  ajuster (12,25 mm au marqueur le plus lointain), soit **9× le
  `erreur_sol_rms_mm: 0.594`** annoncé par le fichier de calibration — lequel
  est un résidu d'ajustement à 2 degrés de liberté de redondance, pas une
  justesse. Cause probable : le relevé au mètre ruban des positions marqueurs,
  dont `workspace_markers.yaml` borne lui-même l'erreur à ±5 mm.
- Le classeur passe à **13 feuilles**, toutes réécrites au format
  « ce qui est mesuré · valeur · unité · ce que ça veut dire », plus une feuille
  `Comment lire ce classeur` qui définit répétabilité, RP ISO 9283, écart max,
  borne inférieure et base courte/longue. Les verdicts périmés sont corrigés :
  F-UNI affiche désormais *AU-DESSUS de la spécification*.

### Corrigé — la répétabilité était jugée sur la mauvaise statistique (09/09, soir)

- Test des **4 directions × 10 retours** mené sur le bras (40 approches, 0 échec),
  retrait uniforme de 40 mm autour du tag ArUco :
  `training/calibration/repetabilite_4directions_2026-09-09.csv`, plus une
  10ᵉ feuille dans le classeur de campagne.
- La répétabilité est désormais donnée en **RP au sens ISO 9283**
  (distances au barycentre + 3σ), la définition qui sert à annoncer un ±0,5 mm.
  L'« écart max » employé jusqu'ici la sous-estime.
- **Retrait ramené de 50 à 40 mm** : à 50 mm le départ « avant » plaçait le bras
  à J3 = −0,58° (quasi tendu) avec un résidu IK de 0,611 mm contre 0,004–0,016 mm
  ailleurs — on aurait mesuré une singularité au lieu d'un sens d'approche.
- **Conclusion révisée** : sur six séries unidirectionnelles, **trois dépassent
  les ±0,5 mm** (jusqu'à 0,838 mm). L'affirmation « le robot tient sa
  spécification » est retirée du rapport ; elle ne reposait que sur les deux
  meilleures séries, jugées sur la mauvaise statistique.
- **Plancher instrumental chiffré** : 1 LSB (0,01°) vaut 0,099 mm en bout d'outil.
  Les dispersions mesurées sont 2 à 8× au-dessus, donc non limitées par la lecture ;
  le bras se stabilise sur 1 à 4 **états discrets** séparés de 0,4 à 0,9 mm.
- **Biais inter-directions reconfirmé une troisième fois** : 5,918 mm, contre
  5,847 mm (F-MULTI) et 5,88 mm (20/08). Trois protocoles à 0,07 mm près.
- Corrigé aussi l'affirmation « dégradation presque entièrement verticale » :
  avec 10 essais par côté, l'étalement vaut X 3,06 · Y 3,15 · Z 3,96 mm.

### Corrigé — la spécification constructeur était comparée à la mauvaise grandeur (09/09)

- **Les ±0,5 mm d'Elephant Robotics sont une *repeated positioning precision***
  — une répétabilité, c'est-à-dire la dispersion en revenant plusieurs fois au
  même point. **Ce n'est pas une précision absolue de positionnement
  cartésien.** Un commentaire de `pick_fsm.py` comparait un résidu de
  convergence (0,310 mm) à ce chiffre et concluait « le bras rentre dans la
  spec au lieu d'être à 1,6 fois ». Remplacé par l'explication de la
  distinction : `‖FK(q_lu) − P_cible‖` agrège lecture articulaire, modèle FK,
  offsets, TCP, settling et changements de repère, et ne peut ni valider ni
  invalider une spécification de répétabilité.

### Ajouté — campagne de précision documentée (09/09)

- **`training/calibration/PRECISION_MYCOBOT_320PI.md`** + données brutes
  (`precision_campagne_2026-09-09.csv`,
  `repetabilite_directions_2026-09-09.csv`). Sept tests, chacun rapporté avec
  sa comparabilité à la spécification constructeur.
- **Répétabilité tenue** : 0,306 mm sur 10 retours par le haut, 0,424 mm sur 6
  — sous les ±0,5 mm. **Borne inférieure** : la position vient de `FK(angles
  relus)`, aveugle au jeu et à la souplesse en aval des codeurs (10 essais ne
  donnent que 2 valeurs distinctes).
- **Sens d'approche = ×21,4** : 0,424 mm en unidirectionnel contre 5,847 mm en
  mélangeant 4 directions, presque tout sur Z (σZ = 3,90 mm ; retours par le
  haut à ~48,5 mm, latéraux à ~41 mm pour la même consigne). Reconfirme les
  5,88 mm du 20/08.
- **Aucune erreur d'échelle de la vision.** Un ArUco de 50 mm donnait −3,25 %,
  lu à tort comme 7,4 mm d'erreur d'échelle. Un tag de **100 mm donne
  +0,005 %**, et les trois marqueurs de planche de 50 mm donnent −1,27 / −2,81
  / −5,23 % **selon leur obliquité** — une vraie erreur d'échelle serait
  identique à toutes les tailles. Le −3,25 % est un artefact de mesure sur
  petit marqueur oblique. Hypothèse du biais constant de coins également
  écartée : elle prédisait −1,55 % sur le 100 mm.
- **Erreur de cible absolue** : 14,84 mm en boucle **ouverte** à 332 mm de
  portée, ≈ 2 mm une fois compensée par `converge`. À ne jamais citer sans la
  mention « non compensé ».

### Corrigé — le repli générique des hauteurs de prise était silencieux (09/09)

- **`choisit_pose_prise` signale désormais une classe d'objet inconnue.** Quand
  `ctx.classe_objet` n'est pas dans `Z_PRISE_PAR_CLASSE`, la fonction retombait
  sans un mot sur `(Z_PRISE, Z_PRISE_INCLINE)` = (11,9 ; 41,9) au lieu des
  valeurs mesurées de l'objet. Constaté sur un rouleau de scotch : classe vidée
  par les sorties d'échec de `_detecte` et jamais réarmée par l'appelant, donc
  hauteurs (11,9 ; 41,9) au lieu de (18,9 ; 35,9), consigne de descente à 32 mm
  au lieu de 26, et **quatre fermetures à vide 23 mm au-dessus du rouleau** —
  qui l'ont poussé de 382 à 401 mm d'allonge. Le journal n'affichait que
  « prise a Z=42 », rien qui laisse deviner que la classe manquait. Les
  constantes ne sont **pas** modifiées : elles n'étaient pas fausses, elles
  n'étaient pas utilisées.

### Mesuré — hauteur de prise d'un rouleau presque vide (09/09)

- Comparaison sur trois prises du même type d'objet, garde des doigts en fin de
  descente : **8,3 mm → tenu** (angle 24), **31,1 mm → à vide** (angle 20, la
  signature d'une pince arrivée à sa consigne), **4,8 mm posé à la main → tenu**
  (angle 26). Le frottement sur la planche à 8 mm n'est pas un défaut, c'est la
  **condition** de la prise sur un rouleau : sa paroi utile fait 3 à 5 mm, et
  l'erreur latérale de descente (2 à 2,6 mm, pourtant dans la tolérance
  `TOL_XY_PRISE['scotch'] = 3.0`) suffit sinon à mettre les doigts dans le trou.
- `PLANCHER_POINTE = 13.9` est mesuré sur la **pointe** et ne protège pas les
  doigts quand l'outil est couché — ils descendent plus bas.

### Ajouté

- **Enveloppe de fonctionnement J5 mesurée sur le robot réel : viser 0° à −60°.**
  Balayage J5 et J6 sur le robot physique, bras au-dessus de la planche, vérité
  terrain encodeurs + FK projetée par l'extrinsèque marqueurs, checkpoint
  `vgg_v5_geo_ft_e30`, caméra SVPRO. Détection 100 % / ~6 px de 0° à −60°, puis
  85,7 % / 24,8 px à −80° et 42,9 % / 47,7 px à −100°. **J6 n'a aucun effet** :
  14/14 keypoints détectés sur les 8 poses de −52,6° à +46,7°, et le
  déplacement FK des 7 keypoints sur cette plage vaut exactement 0,0000 mm —
  confirmation numérique de l'inobservabilité structurelle de J6. Détail dans
  `training/dream/README.md` § J5/J6 measured on the real robot.
- **Comparaison `vgg_v5_geo_ft_e30` vs `vgg_ultimate_v4_mix_ft_e30` sur images
  réelles**, 9 poses, vérité terrain encodeurs + FK : SVPRO **92,6 % / 15,7 px**
  contre **6,9 % / 105,5 px** ; arducam 74,1 % / 21,9 px contre 16,9 % / 80,7 px.
  Rapprocher le bras de la planche divise l'erreur du v5 par huit (122,7 →
  15,7 px) : la pose haute repliée en arrière est hors distribution
  d'entraînement.

- **Auto-calibration markerless démontrée sur l'arducam : 27,9 mm et 1,62°.**
  `scripts/dream_extrinseque_markerless.py` empile les correspondances
  FK 3D ↔ détections DREAM 2D sur 25 poses et résout un PnP robuste amorcé par
  RANSAC — **aucun ArUco en entrée**, les 4 marqueurs ne servent que de juge.
  Résidu 0,95 px, détection 7,0/7 de moyenne. Stable au choix des keypoints :
  25,4 mm / 1,21° en n'ajustant que link3→link6. Sortie dans
  `training/calibration/arducam_extrinsic_markerless.yaml`.
  L'empilement de poses est nécessaire : sur une pose unique les 7 keypoints
  sont quasi coplanaires et la rotation reste ambiguë (27–30° mesurés en juillet).

- **`scripts/capture_markerless.py`** — capture courte (25 poses) dédiée à cette
  démonstration. Réutilise sans les modifier les gardes de
  `capture_trajectoires.py`, et ajoute deux choses : visibilité exigée sur **les
  deux** caméras (et non la seule arducam), et un contrôle de **trajet** —
  `pose_sure` protège une pose immobile, pas le chemin qui y mène ; 3 segments
  sur 24 passaient sous la garde au sol avant ce contrôle, une pose de transit
  est insérée quand aucun voisin n'est joignable directement.

- **`MARGE_BORD = 1` dans `scripts/svpro_extrinsic_4_marqueurs.py`.** ArUco
  écarte tout candidat plus proche du bord que `minDistanceToBorder` (défaut 3)
  **avant** de tenter le décodage, et le marqueur 25 arrive à 3 px du bord bas
  de l'image SVPRO. Mesure sur 10 trames : invisible à 3 et 2, détecté 10 fois
  sur 10 à 1 et 0. Ce n'était ni le cadrage ni la lumière — sa netteté
  (contraste 175) dépasse celle du marqueur 19, qui passait sans peine.
  L'extrinsèque SVPRO passe ainsi de 3 à 4 marqueurs (16 coins) : RMS 1,14 px,
  validation croisée en retirant un marqueur 2,21 / 3,48 / 2,83 / 2,47 px contre
  9 à 10 px auparavant.

### Corrigé — la démonstration markerless du 02/09 est INVALIDE (mesuré le 02/09)

Le chiffre « arducam 27,9 mm / 1,62° » annoncé plus haut **ne mesure pas ce
qu'il prétend**. Le keypoint `base` de `vgg_montage0901_ft_e30` est une
**constante par montage**, pas une détection :

| jeu d'images | sortie `base` | écart-type |
|---|---|---|
| arducam, 01/09 **et** 02/09 | (211,7 · 342,9) | 0,00 – 0,02 |
| svpro, 01/09 **et** 02/09 | (384,5 · 333,3) | 0,01 – 0,07 |
| real_3cam (autre montage) | (250,0 · 256,4) | 0,17 – 0,21 |

Test d'équivariance : décaler l'image de 30 px déplace `base`, `link1` et
`link2` de **0 %**, sur les deux caméras. Et la SVPRO, qui a réellement bougé de
~30 px entre les deux captures, est vue déplacée de **0,08 px**.

Conséquence : `base`, `link1` et `link2` pèsent 75 des 174 correspondances de
l'ajustement arducam. Ajuster une pose de caméra dessus **restitue la pose
implicite dans les données d'affinage** — c'est circulaire, et le résidu de
0,45 px est bas *parce que* c'est circulaire. La seule caméra réellement
déplacée, la SVPRO, échoue (54,9 mm / 7,16°).

**Formulation juste : avec ce checkpoint, DREAM ne s'auto-calibre pas sur une
caméra déplacée.** Il n'a l'air de marcher que là où la caméra n'a pas bougé,
c'est-à-dire là où on n'en a pas besoin. Aucun autre checkpoint du dépôt ne fait
mieux : `vgg_synthetic_e25` place le socle à 200 px du vrai sur l'arducam et ne
le détecte jamais sur la svpro ; `vgg_ultimate_v4_mix_ft_e30` porte le biais
connu (250,2 · 301,6) et ne détecte que 3 fois sur 10 sur la svpro, σ 16 px.

**Cause.** DREAM tire sa généralisation aux points de vue nouveaux de
l'entraînement synthétique à **poses de caméra randomisées**. Notre pipeline a
affiné sur du réel provenant de **deux caméras fixes** : le réseau a pris le
raccourci que les données récompensaient — reconnaître le montage et réciter la
position du socle, qui ne bouge jamais dans l'ensemble d'affinage.

**Pourquoi la validation ne l'a pas vu.** Les 800 trames tenues à l'écart
étaient séparées en espace **articulaire** (26° de médiane) mais toutes prises
du **même point de vue**. On a mesuré la généralisation aux poses du bras, pas
aux points de vue. Le 1,81 px reste exact ; il ne dit simplement pas ce qu'on
lui faisait dire.

**Ce qu'il faut faire** : de la diversité de points de vue dans les données
(synthétique à poses de caméra randomisées + `TABLE_CLEARANCE = 0,05` ; et du
réel capturé depuis 4-5 positions de caméra), et un critère d'acceptation qui
tient à l'écart un **point de vue** et non des poses. Test unitaire minimal :
décaler l'image de N px, la détection doit suivre de N px.

Non touché : le pick passe par l'extrinsèque marqueurs, pas par DREAM. Le
dashboard multicam, lui, ancre sa pose sur ce socle mémorisé.

### Mesuré — la SVPRO a bougé, et le réseau ne l'a pas suivie (02/09)

La markerless échoue sur la SVPRO (54,9 mm / 7,16°). Cause mesurée sans passer
par le réseau, arducam en témoin :

| Mesure | SVPRO | Arducam (témoin) |
|---|---|---|
| Coins ArUco 01/09 → 02/09 | 24 à 37 px | 0,4 à 1,2 px |
| 467 appariements ORB, toutes couronnes | 30 à 43 px, centre optique compris | 1,0 à 1,2 px |
| Similitude ajustée | échelle 0,98 · rotation +2,90° | 1,0007 · −0,16° |
| Corrélation du patch socle | (+30, +9) px, corrélation 0,94 | — |

Un déplacement uniforme à **tous** les rayons, centre optique compris, signe un
mouvement rigide — une respiration de mise au point serait nulle au centre.
Ceci valide l'extrinsèque à 4 marqueurs du 02/09.

DREAM place pourtant le socle SVPRO au **même pixel** les deux jours
(384,5 · 333,3 ; écart-type 0,01) : il reproduit le cadrage de son affinage au
lieu de suivre l'image, et l'écart DREAM ↔ marqueurs (+28,1 · +6,9 px) vaut
exactement le déplacement mesuré. Même mode d'échec hors domaine que le biais
de 52 px de l'arducam.

**Conséquence :** DREAM retrouve la caméra sans marqueur, mais seulement pour un
point de vue qu'il a déjà vu. La branche SVPRO du dashboard multicam n'est pas
fiable avec `vgg_montage0901_ft_e30` tant que la caméra reste où elle est.


- **Le biais DREAM de 52 px est corrigé : 53,8 px → 1,81 px de médiane.**
  Fine-tune `vgg_montage0901_ft_e30` (30 epochs, 6 h 43, meilleure epoch 29),
  parti de `vgg_ultimate_v4_mix_ft_e30` qui n'est **pas** modifié. Mesuré sur
  **800 trames tenues à l'écart**, dont aucune n'a de jumelle dans
  l'entraînement (séparation médiane 26° en espace articulaire) :

  | | avant | après |
  |---|---|---|
  | médiane | 53,82 px | **1,81 px** |
  | détection | 54,8 % | **100 %** (7/7 keypoints) |
  | sous 10 px | 0,3 % | **99,9 %** |
  | pire trame | 274,79 px | 5,79 px |
  | `base` | 66,96 px | 1,18 px |

  **Sans régression** sur `real_3cam` : médiane 2,32 px avant *et* après, sous
  10 px 79,2 % → 78,9 %. Les 12,8 % de `real_3cam` gardés dans le mélange ont
  fait leur travail.

  **Ce que ça tranche.** L'hypothèse d'un montage de caméra différent est
  écartée ; celle de l'**extrapolation hors domaine** est confirmée. Le réseau
  n'avait jamais vu un bras dans cette région parce que
  `synthetic_data_collector_v3.py:505` impose `TABLE_CLEARANCE = 0.13` m, or le
  pick travaille entre 72,5 et 114,5 mm : **100 % des poses réelles y étaient
  rejetées**. D'où le mur mesuré sur J2 dans `synthetic_50k`, qui s'arrête net à
  −103,5° (432 poses dans la dernière tranche puis zéro) quand J1 va à ±167,9° et
  J3 à ±145°. Rejoué hors ligne, le filtre à 130 mm reproduit exactement ce mur
  (±103,6°). 1404 poses réelles ont suffi à le combler.

- **`scripts/build_mix_ndds.py`** — assemblage du mélange par symlinks
  (39 040 trames : 51,2 % synthétique, 36,0 % montage_0901 ×10, 12,8 %
  `real_3cam`) et découpe d'un test réellement tenu à l'écart. Le bloc contigu
  ne suffit pas : la trajectoire repasse sur ses pas, 121 poses sur 1042
  revenant à moins de 2,5° d'une pose vue plus de 50 trames plus tôt. À 150
  poses de test, 30 sur 150 avaient leur jumelle dans le train ; à 400, une
  seule. `purge()` efface les liens d'un assemblage précédent — sans elle un
  second tirage plus court laissait 2 500 liens périmés, dont 129 pointant sur
  des trames passées du train au test.

- **`mycobot_gateway/.../synthetic_data_collector_v3_garde_basse.py`** —
  sous-classe du collecteur v3 exposant `table_clearance` en paramètre ROS
  (défaut 0,05 m). Le fichier d'origine n'est pas modifié. Écrit avant que le
  fine-tune ne rende la régénération inutile ; gardé pour le jour où la zone
  basse devra être couverte en synthétique.

- **`scripts/capture_poses_hautes.py`** — capture dans le domaine
  d'entraînement, bâtie sur les poses de `pick_place_positions.json` déjà jouées
  par l'opérateur. Ajoute à `capture_trajectoires.py` un contrôle
  d'auto-collision par capsules (repris du collecteur synthétique : `pose_sure`
  ne vérifiait que le sol et le volume de la base) et un critère de direction de
  la pince. Non exécutée : J5 et J6 ne répondent plus aux commandes, `power_on`
  compris.

### Corrigé

- **`arducam_extrinsic_dream_v4.yaml` n'était comparable à rien.**
  `self_calibrate_arducam.py:66-67` charge `cam_0` (focale ≈ 527) via
  `convert_to_ndds.py:102` (`arducam → cam_0`), alors que l'arducam de ce banc
  est **`cam_3`** (focale ≈ 495) — c'est ce que déclare
  `arducam_extrinsic_pick.yaml` et ce qu'utilise `pick_dashboard`. **6,4 %
  d'écart de focale, plus les mauvais coefficients de distorsion.** S'y ajoute
  un montage physique différent (cf. `convert_to_ndds.py:87-92`). Le désaccord
  de ~1 m latéral avec `markers` et `handeye` n'est donc pas une énigme
  ouverte : ce fichier n'a jamais mesuré la même caméra. Il sort de la liste des
  questions en suspens. `pick_and_place_live_dashboard.py` n'est **pas**
  concerné, il prend `cam_3` par le registre.

- **`link1` et `link2` sont le même point 3D dans la FK**, pas un artefact de la
  vue zénithale comme supposé : ils se projettent sur le pixel **exact** dans
  les deux caméras (195,5/342,5 et 425,7/299,2). DREAM a donc deux sorties pour
  un seul point physique — indissociables par construction, quelle que soit la
  caméra ou le nombre de vues.

- **Le bras bouge à nouveau en simulation de tri.** Le plugin
  `gz-sim-joint-position-controller-system` avait disparu de
  `mycobot_pro_320_pi_gazebo.urdf` dans cette copie du dépôt — il est présent
  dans `~/ros_jazzy`, où la démo fonctionnait. Sans lui, les topics
  `/model/mycobot_320/joint/<j>/cmd_pos` n'ont **aucun abonné** : mesuré le
  28/08, `ros2 control list_controllers` rend « No controllers are currently
  loaded! » et `/joint_states` reste à zéro pendant tout le tri. La démo allait
  pourtant jusqu'à « Sorting complete » parce qu'elle est en boucle ouverte —
  seule la **téléportation** des cubes (`gz set_pose`) donnait l'illusion d'un
  pick-and-place. Plugin restauré tel quel.

### Ajouté

- **SVPRO affinée à 3,5 px — au niveau de l'arducam.** Une fois le bras écarté,
  le marqueur **23 est redevenu visible** (il était masqué pendant toute la
  capture). Deux conséquences.

  D'abord une **validation indépendante** de l'extrinsèque à 2 marqueurs : 23
  n'avait jamais servi à l'ajustement et il y reprojetait déjà à **3,8 px**.

  Ensuite un meilleur ajustement : 3 marqueurs, **12 coins** bien étalés, RMS
  1,03 px, validation croisée 7,3 / 3,3 / 11,4 px (contre 11,8 / 14,5 à deux
  marqueurs).

  Arbitrage sur le marqueur **25**, que la SVPRO ne décode pas et qu'aucun
  ajustement n'a donc pu utiliser — localisé par contours sur 34 trames live :

  | extrinsèque | erreur sur 25 | centre |
  |---|---|---|
  | **3 marqueurs (retenue)** | **3,5 px** | 2,9 px |
  | 2 marqueurs (01/09) | 4,7 px | 3,6 px |
  | `svpro_extrinsic_servo` (24/08) | 18,3 px | 18,9 px |

  Jeu SVPRO réétiqueté. `svpro_extrinsic_servo.yaml` reste **non modifié** :
  `pick_dashboard` continue de l'utiliser tel quel.

- **SVPRO récupérée : 21,5 px → 2,7 px, sans nouvelle capture (01/09).**
  `training/calibration/svpro_extrinsic_montage_0901.yaml`. Le jeu SVPRO n'est
  plus écarté, il est réétiqueté et utilisable.

  La SVPRO ne décode que **2 marqueurs sur 4** — 23 est masqué par le bras
  (conséquence directe d'avoir mis le robot au-dessus de la planche), 25 est
  parfaitement visible mais mal décodé (d'où les faux ID 987, 653… en détection
  agressive). Deux marqueurs ne donnent pas 2 points mais **8 coins**, et 8
  points coplanaires suffisent à un PnP.

  Les positions 3D de ces coins ne sont pas supposées : elles sont
  **rétro-projetées depuis l'arducam** sur le plan Z=0, l'arducam étant validée
  à 3,5 px. Contrôle de cohérence — les côtés reconstruits valent 50,7 / 49,2 /
  50,7 / 49,4 mm pour un marqueur de 50 mm. L'ordre canonique des coins ArUco
  règle la correspondance entre les deux caméras exactement.

  | validation | nouvelle | ancienne |
  |---|---|---|
  | marqueur **25**, hors ajustement, localisé par contours sur 27 trames | **4,5 px** (centre 3,2) | 18,4 px |
  | marqueurs 19/26 sur le NDDS regénéré | 2,7 px | 21,5 px |

  Le test « un marqueur de côté » donnait 11,8 et 14,5 px, mais il est
  **pessimiste** : ajuster 6 degrés de liberté sur un seul carré de 50 mm est
  mal conditionné. Le chiffre honnête est celui du marqueur 25 tenu entièrement
  hors de l'ajustement : **4,5 px**, du même ordre que l'arducam.

  Caméra trouvée à (0,373 ; 0,510 ; 0,787) m contre (0,309 ; 0,512 ; 0,781) —
  **64 mm de dérive**, essentiellement en X. `svpro_extrinsic_servo.yaml` n'est
  **pas** modifié : `pick_dashboard` continue de l'utiliser tel quel.

  ⇒ Les deux jeux NDDS sont désormais exploitables : **1102 trames par caméra**,
  arducam 3,8 px et svpro 2,7 px.

- **Jeu réel capturé sur le montage actuel + conversion NDDS (01/09).**
  `training/dream/captures/real_montage_0901/` — **1102 poses × 2 caméras**,
  885 Mo, capturé en 27 min sans un seul incident (aucune pose ratée, aucune
  image non lue). Écart médian entre images consécutives **2,46°** contre 94,3°
  dans `real_3cam`. Luminance et netteté stables de bout en bout : le
  verrouillage d'exposition (arducam 75) et de focus (SVPRO 90) a tenu.

  `scripts/convert_capture_ndds.py` — convertisseur **autonome**
  (`convert_to_ndds.py` n'est ni modifié ni importé). Il ne le réutilise pas
  pour deux raisons : celui-ci mappe `arducam → cam_0` alors que la caméra est
  `cam_3`, et il s'appuie sur des poses caméra approximatives codées en dur. Ici
  les intrinsèques viennent du `_camera_settings.json` écrit **par la capture**,
  et l'extrinsèque est celle des marqueurs, validée. La projection applique la
  **distorsion** — sans elle les `projected_location` ne tombent pas où le
  keypoint apparaît et DREAM apprendrait des cartes décalées.

  1102 trames par caméra, 0 hors image, 0 débordant la fenêtre réseau.

- **Étiquettes validées par les marqueurs, et la SVPRO écartée.** Contrôle
  quantitatif : projeter les 4 ArUco de positions connues et mesurer l'écart à
  leur détection dans les images de la capture elle-même.

  | caméra | écart projeté ↔ détecté | verdict |
  |---|---|---|
  | **arducam** | **médiane 3,5 px** (max 4,0) | étiquettes fiables |
  | svpro | médiane 21,5 px (max 28,0) | **inutilisable** |

  `svpro_extrinsic_servo.yaml` (24/08) ne décrit plus la position actuelle de la
  SVPRO. Non corrigeable depuis cette capture : elle ne détecte que **2
  marqueurs sur 4** (19 et 26, vus 111 fois sur 111 trames analysées ; 23 et 25
  jamais), or un PnP en demande 4. Le dossier NDDS est renommé
  `..._ETIQUETTES_FAUSSES_21px` avec un LISEZ_MOI. **Les images et les angles
  restent bons** — seules les étiquettes sont fausses, une extrinsèque SVPRO
  refaite suffirait à récupérer le jeu.

  ⇒ **L'affinage se fera sur l'arducam seule**, qui est de toute façon la caméra
  du pick.

- **`scripts/capture_trajectoires.py` — jeu réel POUR CE MONTAGE, par
  trajectoires à petits pas.** Script **autonome** : il n'importe ni
  `pick_dashboard` ni rien qui le lise. Balaie 72 trajectoires autour de 4
  configurations de base × 3 azimuts × 6 joints ; `--simuler` compte tout sans
  bouger le bras. Au pas de 2,5° : **1621 poses retenues, 35 écartées** hors
  fenêtre réseau, 3242 images (2 caméras), ~70 min. Écart médian entre images
  consécutives **2,46°** — contre 94,3° dans `real_3cam`.

  Deux enseignements tirés de `panda-3cam_azure` (NVlabs) dictent la méthode :

  | | NVlabs Panda | `real_3cam` |
  |---|---|---|
  | images (1 caméra) | 6394 | 2500 |
  | écart image à image (médiane) | **0,23°** | **94,3°** |
  | structure | 10 trajectoires continues | 2500 poses indépendantes |
  | robot pendant la capture | en mouvement, ~10°/s | à l'arrêt |
  | robot dans le cadre | 53 % de la largeur | 29 % |

  **On ne filme pas en mouvement**, contrairement à eux : NVlabs enregistre
  l'état articulaire synchronisé à la trame, alors qu'ici les angles arrivent
  par requête-réponse TCP. À 10°/s, 100 ms de latence font **1° d'erreur
  d'étiquette**. On garde donc l'arrêt à chaque prise — étiquettes exactes,
  angles **mesurés** jamais la consigne — avec des pas petits pour retrouver la
  densité.

- **Agrandir le robot dans le cadre : testé, ÉCARTÉ.** L'arducam sort du
  1600×1200 ; capturer en grand, recadrer autour du robot et redescendre en
  640×480 le fait passer de 29 % à **53 %** du cadre, exactement la proportion
  de NVlabs — et l'erreur **double, 61 → 143 px** (75 px à 42 %). La
  transformation d'intrinsèque est vérifiée correcte (le squelette FK suit le
  bras au pixel dans l'image recadrée), donc le résultat est réel : **le réseau
  est verrouillé sur le cadrage de son affinage**, pas limité par la taille du
  robot. Une image que l'œil trouve bien meilleure lui est étrangère.

  ⇒ Corollaire pour toute capture future : **le cadrage d'entraînement doit
  être celui de l'inférence** — 640×480 direct, arducam à sa place, exposition 75.

- **Le biais DREAM n'est corrigeable par aucune transformation 2D (01/09).**
  75 correspondances, 13 poses, FK et extrinsèques validées :

  | modèle ajusté | RMS | sur la planche |
  |---|---|---|
  | aucun (DREAM = FK) | 56,9 px | 122 mm |
  | translation | 24,3 px | 52 mm |
  | similitude (échelle **0,845**, rot +8,1°) | 19,8 px | 42 mm |
  | affine complète (6 param.) | 17,0 px | **36 mm** |

  Le décalage **n'est pas constant** : `dx` suit J1 (+8 px à J1=0° → +53 px à
  J1=60°) tandis que `dy` reste à ≈ −43 px. Un décalage constant ne peut donc
  pas le corriger, et même l'affine complète laisse 36 mm. La dispersion par
  pose vaut déjà 20-24 px : **une fois tout le systématique retiré il reste le
  bruit propre de DREAM, ~40 mm.** Pour une saisie au millimètre, rédhibitoire.

  L'échelle **0,845** dit que DREAM voit le robot 15 % plus petit que la
  réalité — ce qu'on attend d'un réseau affiné caméra plus loin. Converge avec
  le montage différent de `real_3cam` (`convert_to_ndds.py:87-92`).

  ⇒ **Pour utiliser DREAM sur ce banc il faut le réaffiner sur CE montage.**
  D'ici là l'extrinsèque marqueurs reste la référence du pick.

- **La fusion multi-caméras ne corrige pas ce biais — mesuré, pas supposé.**
  Sur une même pose : arducam 7/7 détectés, erreurs 52→98 px ; SVPRO 3/7,
  erreurs 117→207 px (J4, J5, bride non détectés). La SVPRO est 2 à 3× pire.
  La fusion `solve-then-fuse` pondère par la reprojection avec
  `JOINT_CONFIDENCE_PX_THRESHOLD = 15 px` : à 117-207 px la SVPRO reçoit un
  poids **nul** partout et la fusion se replie sur « MONO via arducam ». C'est
  un mécanisme de **robustesse** (jamais pire que la meilleure caméra, comble
  les occlusions), pas un correcteur de biais commun aux deux vues.

- **`fk_vs_dream_series.py --balayage` : écran de visibilité avant de bouger.**
  Une pose dont les keypoints FK tombent hors de la fenêtre réseau
  (x ∈ [80, 560], marge 30 px) ne mesure rien — elle est écartée sans être
  jouée. Sur le balayage du 01/09 : **8 poses sur 21 rejetées**. Répond au
  constat que le bras est parfois coupé dans l'arducam.

- **`scripts/fk_vs_dream_series.py` — le biais DREAM est mesuré : ~52 px
  systématiques (01/09).** Sur des poses de travail (bras au-dessus de la
  planche, pince vers le bas), avec une FK et des extrinsèques déjà validées,
  les keypoints DREAM se décalent **tous dans la même direction** :

  | modèle ajusté (22 correspondances, 4 poses) | RMS résiduel |
  |---|---|
  | aucun (DREAM = FK) | 56,5 px |
  | **translation** `(+31,6, −41,2)` | **22,0 px** |
  | similitude (échelle 0,905, rot +10,7°) | 17,3 px |
  | affine complète | 16,8 px |

  Une translation seule absorbe l'essentiel ; échelle et rotation n'apportent
  que 4,7 px. Décalage moyen **51,2 px**, dispersion 23,3 px. À 1,06 m et
  f ≈ 495 px, 52 px valent **~11 cm** sur la planche — l'ordre de grandeur des
  pick qui ratent de quelques centimètres.

  **Cause la plus probable : le réseau a été affiné sur `real_3cam`, où
  l'arducam était sur un AUTRE montage** (cf. `convert_to_ndds.py:87-92`). Il a
  appris un a priori de point de vue. Ceci explique aussi que la
  self-calibration place la caméra ~1 m à côté : le PnP absorbe un décalage
  uniforme de 52 px en une grande translation.

  Alternative non exclue : un décalage constant en XY monde (indiscernable d'un
  décalage image sous une caméra zénithale). La SVPRO trancherait, mais elle ne
  détecte que 0-3/7.

- **DREAM ne voit que 75 % de l'image.** `image_preprocessing: shrink-and-crop`,
  640×480 → 400×400 : la fenêtre réseau est **x ∈ [80, 560]**, deux bandes
  verticales de 80 px sont jetées. Quand le bras part à gauche (J1 ≈ 88°) la
  bride tombe à x ≈ 60, **hors champ réseau** — la détection s'effondre à 1/7.
  Ce n'est pas « le bras a quitté la planche », c'est le recadrage. La
  bibliothèque inverse correctement le recadrage (`convert_keypoints_to_raw_from_netin`),
  donc ce n'est **pas** la cause des 52 px : vérifié, les 7 keypoints étaient
  dans la fenêtre sur les 4 poses mesurées.

- **Diagnostic robuste au rebranchement de l'arducam.** Caméra retrouvée par son
  nom V4L2 (son `/dev/videoN` change au replug) et exposition **75** réimposée à
  chaque capture (elle est perdue au replug). Un balayage 20→300 confirme que
  l'exposition ne change pas la détection (0 à 4/7, aucun optimum) — on la fige
  pour que les mesures soient comparables, pas pour améliorer quoi que ce soit.

- **`scripts/fk_vs_dream_diagnostic.py` — départage la FK et DREAM.** La
  self-calibration markerless laissait un résidu systématique (`link3` à
  23,6 px) qu'aucune pose de caméra n'expliquait : erreur de FK, ou biais de
  détection ? DREAM ne peut pas trancher — dans son schéma la FK est une
  **entrée** du PnP, pas une sortie, donc s'en servir pour vérifier la FK est
  circulaire. L'outil prend une référence extérieure aux deux : les extrinsèques
  **marqueurs** déjà calculées (`arducam_extrinsic_pick` 20/08,
  `svpro_extrinsic_servo` 24/08), qui ne doivent rien à DREAM. Il projette le
  squelette FK à travers elles sur **les deux caméras à la fois** et le compare
  aux détections DREAM. Le bras ne bouge pas. `--brut --angles …` rejoue hors
  ligne sur les images enregistrées, sans matériel.

  **Verdict mesuré le 31/08 (figure `docs/fk_vs_dream.png`) : la FK et les deux
  extrinsèques sont validées, l'écart est du côté de DREAM.** Le squelette vert
  épouse le bras sur toute sa longueur dans les deux vues — deux caméras, deux
  extrinsèques calculées séparément, deux géométries opposées (zénith / côté) :
  elles ne peuvent pas se tromper de la même manière par hasard. Le keypoint
  `base` sert de juge de paix, sa projection étant **fixe** et indépendante des
  angles : la FK le place juste, DREAM le rate de 57 px (arducam) et 62 px
  (svpro). Écarts médians FK↔DREAM 73 px et 132 px.

  ⚠ Ceci **ne prouve pas** un biais DREAM général : dans cette pose le bras est
  sorti de la planche, au-dessus du clavier — le mode d'échec déjà mesuré le
  31/08 (7/7 → 0-1/7). Les 3/7 et 2/7 « détectés » sont des détections fantômes,
  instables d'une trame à l'autre (6/7 et 3/7 à la capture précédente). La
  mesure du vrai biais demande de refaire ce tableau sur des poses favorables.

- **Conséquence : les 23,6 px de `link3` ne sont pas une erreur de FK.** La
  chaîne cinématique et les intrinsèques `cam_3` / `cam_2` sont saines.

- **`scripts/pick_and_place_live_dashboard.py` — self-calibration markerless au
  lancement.** Même tableau de bord que `pick_dashboard`, mais l'extrinsèque est
  refaite à chaque démarrage avec le robot comme mire (FK des encodeurs ↔
  keypoints DREAM), sans marqueur. Il **importe** `pick_dashboard` et remplace
  `Vision` à l'exécution : `pick_dashboard.py` n'est pas modifié.
  **État : la calibration n'est pas encore exploitable** — voir les Notes.

- **Bibliothèque DREAM restaurée dans `/home/genji/DREAM`** (persistant), avec
  `/tmp/DREAM` en lien symbolique pour les 10 scripts qui codent ce chemin en
  dur. Elle avait disparu : `/tmp` est vidé au redémarrage. Après un reboot,
  refaire `ln -sfn /home/genji/DREAM /tmp/DREAM`.

- **`sim_sorting_grasp` — les quatre objets tries par saisie PHYSIQUE.**
  4/4 le 31/08 sur le banc `sim_grasp.launch.py`, sans aucune téléportation :
  bras au JTC `mycobot_controller`, pince au `gripper_position_controller`,
  chaque prise vérifiée sur la pose Gazebo de l'objet. Les quatre objets
  finissent **à plat au fond** de leur bac (0,0° d'inclinaison, z au millimètre
  du fond), écart au centre −6/+3, −5/+0, −2/+4 et −13/+4 mm pour une ouverture
  utile de 95 mm. Cycle complet en **115 s**.
  `ros2 run mycobot_gateway sim_sorting_grasp`.
- **[`docs/PICK_AND_PLACE_SIMULATION.md`](docs/PICK_AND_PLACE_SIMULATION.md).**
  Le banc de tri en simulation : résultat mesuré, comment le lancer, le graphe
  ROS, la géométrie de la pince en chiffres (point outil, ouverture et
  encombrement selon l'angle), le cycle étape par étape, et les trois
  contraintes non évidentes — bac vert par-dessus l'épaule, plafond de
  hauteur à ~140 mm, doigts qui entrent dans le bac mais ne peuvent pas s'y
  ouvrir.

- **`mycobot_gateway/setup.cfg`.** Il manquait : sans lui `setuptools` installe
  les points d'entrée dans `install/mycobot_gateway/bin`, où `ros2 run` ne
  regarde pas. Tout nœud ajouté au paquet depuis la migration vers Osama_ws
  restait donc introuvable (« No executable found ») alors que la compilation
  réussissait. Les exécutables présents dans `lib/` dataient d'avant.

- **Frottement sur les doigts de la pince simulée** (μ = 1,6 sur `gripper_left1`
  et `gripper_right1`, plus `kp`/`kd`). Ils n'en avaient aucun de déclaré alors
  que les cubes du monde de tri sont à μ = 1,0.
- **Course de la pince simulée portée de 0,7 à 1,10 rad.** Mesuré dans Gazebo :
  les doigts sont écartés de 136 mm au repos et encore de **67 mm** à 0,7 rad —
  trop pour pincer un cube de 40 mm. La course vaut ~98,6 mm/rad ; à 1,10 rad
  ils se referment à **17,9 mm**.

### Corrigé (suite — 31/08)

- **Les deux barres extérieures de la pince ne sont plus soudées à la bride.**
  `gripper_left2` / `gripper_right2` étaient déclarées `fixed`, donc absorbées
  dans `link6` (`link6_fixed_joint_lump__gripper_left2_visual`) : elles
  restaient immobiles pendant que le doigt tournait, d'où deux bras noirs à
  l'horizontale — la pince paraissait cassée sur les côtés alors que la saisie
  fonctionnait. Ce sont en réalité les barres extérieures d'un quadrilatère
  articulé : mesuré sur les meshes, la barre part du pivot (−0,047 ; −0,010)
  dans une direction parallèle **à 0,0° près** à la bielle motrice. C'est donc
  un parallélogramme, et la barre tourne du même angle que son servo. Passées
  en `revolute` et pilotées : le bout de barre reste à 1,0–1,3 mm du doigt sur
  toute la course. Le `gripper_position_controller` attend désormais **6**
  valeurs et non 4 (`teleop/mycobot_teleop.py` mis à jour en conséquence).

- **L'objet est posé au fond du bac, plus lâché au-dessus.** Il tombait de 15 à
  25 mm, rebondissait sur la paroi et restait couché sur le rebord (mesure :
  cube bleu à 44,6° d'inclinaison, les trois autres à 0,0°). La collision des
  doigts avec le bac demande **deux** conditions simultanées — être sous le
  rebord (30 mm) ET plus écarté que la paroi interne (±47,5 mm) — or refermés
  sur l'objet les doigts ne font que ±34 à ±44 mm. Ils peuvent donc descendre
  au fond. Le lâcher se fait en deux temps : on rend la largeur exacte de
  l'objet (force de serrage nulle, il repose déjà), on remonte, puis seulement
  on ouvre en grand. Marge latérale la plus faible : 1,5 mm sur le cube bleu.
  Résultat : les quatre objets à 0,0° d'inclinaison, au fond.

- **Cycle 4 objets ramené à 115 s.** Chaque mouvement attendait une durée
  **fixe** (4 s de trajectoire + 2,5 s de repos, soit ~6,5 s × 8 mouvements par
  objet, l'essentiel du temps passé à ne rien faire). `move_to` dimensionne
  désormais la durée sur le trajet réel et rend la main dès que l'écart passe
  sous 0,35°. L'IK est passée de 150 à 60 itérations et s'arrête au premier
  résultat franc au lieu de balayer les 12 orientations.

### Notes — self-calibration markerless, mesures du 31/08

Trois causes de mauvaise détection ont été isolées, chacune divisant par trois
le nombre de keypoints trouvés. Elles valent pour toute capture DREAM en direct :

- **Le tampon V4L2 doit être vidé avant chaque capture.** Sans ça on lit une
  trame antérieure, prise *pendant* le déplacement, donc floue : détection de
  7/7 à 2/7 pour cette seule raison. Six lectures à jeter suffisent.
- **Le bras doit rester au-dessus de la planche en bois.** Des poses plus
  dépliées le sortent sur le tapis gris et les pieds du trépied : 7/7 → 0-1/7.
  Le fond compte plus que l'étalement des keypoints.
- **La pince doit pointer vers le bas**, comme en travail. Les poses de
  calibration à `J5=90` mettaient l'outil **à l'horizontale** (90° de la
  verticale mesurés sur −X bride, contre 7-15° pour `pick`/`pick_approach`) :
  orientation jamais prise en production, donc hors de la distribution sur
  laquelle DREAM a été affiné. Les poses sont désormais dérivées des points de
  travail enregistrés, en ne faisant tourner que J1 — cette rotation conserve
  exactement l'inclinaison de l'outil.

Une fois ces trois points corrigés : **4/4 keypoints sur six poses sur huit,
29 correspondances**, contre 10 au départ.

**Ce qui bloque encore** : le résidu de reprojection reste à 10,97 px avec
`link3` à **23,6 px sur 6 points**. Avec de bonnes détections partout, aucune
position de caméra unique n'explique les quatre keypoints — c'est un désaccord
**systématique**, donc un problème de MODÈLE et non de capture (FK qui ne colle
pas au robot réel, biais de détection propre à `link3`, ou intrinsèque `cam_3`).
Le garde-fou refuse d'écrire l'extrinsèque tant qu'un keypoint est aberrant,
même quand la médiane passe.

**Fait dur à connaître** : `link1` et `link2` sont le **même point 3D** (vérifié
sur 400 poses aléatoires, écart maximal 0,000 mm). Les compter tous les deux,
c'est compter deux fois la même mesure. Et vus d'une caméra au zénith, `base`
les rejoint sur le même pixel — la perspective ne les sépare que parce que la
caméra n'est pas exactement à l'aplomb de la base.

**Question ouverte** : `arducam_extrinsic_dream_v4.yaml` (en production) place la
caméra à **1,572 m** de la base, alors que `arducam_extrinsic_markers.yaml` et
`arducam_extrinsic_handeye.yaml` disent 1,095 et 1,118 m — ces deux références
indépendantes s'accordant à 2,3 cm près. Non tranché : une self-calibration
markerless ne peut pas se valider elle-même, elle dit que deux extrinsèques sont
en désaccord, pas laquelle a raison.

### Notes

- La saisie **physique** en simulation fonctionne depuis le 31/08 (voir
  `sim_sorting_grasp` ci-dessus). Le servo gauche bloqué venait de bornes
  posées exactement sur 0 dans l'URDF, corrigé le même jour. Trois autres
  causes ont été mesurées puis levées, et elles valent pour le vrai bras :
  - **le point outil est le centre des PATINS, pas le bout des doigts.**
    Viser l'extrémité place la consigne 15 mm trop loin sur l'axe Z de la
    pince — soit exactement la largeur d'un patin. Le cube de 40 mm rattrapait
    l'erreur par sa largeur, le cylindre de 44 mm non : les quatre joints
    atteignaient la consigne **au millième**, preuve de zéro contact.
    `TOOL_OFFSET` vaut `(-0.001, +0.0078, 0.166)` m dans le repère link6.
  - **le poignet ne doit pas tourner entre la saisie et la levée.** Résoudre
    l'IK indépendamment à chaque hauteur laisse φ changer d'un point au
    suivant, et l'objet se dévisse des doigts. `solve_column` impose un φ
    unique à toute une colonne de poses.
  - **le bac vert n'est atteignable que par-dessus l'épaule.** L'outil sort à
    ~22° d'azimut de J1, ce qui demanderait J1 ≈ 187° à l'azimut 164,7° :
    au-delà de la butée. La branche J1 ≈ −35°, J3 > 0, J5 < 0 y va.
- Monter les gains du `mycobot_controller` (100 → 2000-4000) a été essayé pour
  compenser l'affaissement et **retiré** : le suivi empire (J1 raté de 34 deg,
  J5 de 22 deg, contre 3 à 13 avant).

- **Un statut « objet saisi » sur une pince VIDE ne trompe plus la machine.**
  Mesuré le 28/08 sur la figurine imprimée, roulis 0 : la pince rend statut 2
  avec un angle de **22** — deux degrés au-dessus de la pince vide — et la
  figurine est retrouvée **poussée de 18,3 mm**. `_saisie` concluait sur le
  statut seul : elle partait en remontée pour rien, *et* n'inscrivait jamais le
  roulis raté, condamnant la machine à rejouer l'angle qui pousse. Le statut est
  désormais démenti par l'angle quand celui-ci est lisible (un angle illisible,
  lui, ne dément rien). `_saisie` lit l'angle via `Pont.angle_pince()` au lieu
  de reparser la réponse brute.

- **Une lecture parasite de la pince ne fait plus lâcher l'objet.** Mesuré le
  28/08 sur douze lectures pendant une remontée en trois paliers : deux statuts
  « 6 » (la pince ne rend que 0-3) et un angle « 65535 » (le −1 du registre lu
  en 16 bits non signés). Une seule suffisait à conclure « objet lâché » — la
  remontée s'arrêtait et la pince s'ouvrait **en l'air**, jetant le rouleau
  hors de la planche. `porte_objet` relit désormais jusqu'à trois fois, ignore
  tout témoin illisible, et répond « tenu » si les deux témoins le restent :
  croire tenir ce qu'on ne tient pas coûte un cycle, croire avoir lâché ce
  qu'on tient jette l'objet.
- **Un roulis qui POUSSE l'objet n'est plus rejoué** (`ctx.prises_ratees`).
  À 389 mm seules les inclinaisons −30 et −45 résolvent, et à −30 les roulis
  0, 30, 60 et 90 passent tous la géométrie : le roulis 0 referme la pince à
  vide et pousse le rouleau de 6,4 mm, le roulis +30 le saisit (statut 2,
  angle 26) et le tient jusqu'à Z=170. La géométrie ne les sépare pas ; seule
  la prise réelle le fait. Le couple raté passe en dernier — écarté, jamais
  supprimé, sinon un objet devient insaisissable.
- **L'outil se couche avant que le vertical ne bloque**
  (`INCLINAISONS_PAR_PORTEE` : seuil 325 → **320 mm**). Le seuil était « un
  milieu raisonné, jamais vérifié ». Balayage de `colonne_continue` : le
  vertical descend jusqu'à 320 mm et refuse à partir de 324, l'outil couché
  passe partout. Le rouleau blanc à 324 mm tombait exactement du mauvais côté
  et refusait de descendre.

- **Le rouleau se saisit par sa BANDE, plus par son trou**
  (`PRISE_PAR_EPAISSEUR` inclut `scotch`). Il gardait le centroïde de son
  anneau — c'est-à-dire le trou. Mesuré le 27/08 sur le rouleau bleu : la prise
  se fait (statut 2, angle 24, signature d'un rouleau tenu) puis l'objet glisse
  à la remontée, et chaque essai raté le **pousse** — 65 mm de dérive en sept
  tentatives. Six décalages latéraux (16 et 22 mm dans les quatre directions)
  échouent, et le couple monté à 250 aussi : ni la visée ni la force, les
  doigts ne prenaient qu'un quart de rouleau.
- **Couple de serrage par catégorie** — `scotch` à 250, le petit robot reste au
  défaut (pièce imprimée à maillons fins, montée à 250 le 25/08 puis
  redescendue le même jour).
- **La descente ne creuse plus sous la planche** — `Z_PRISE_MIN` passe de −18 à
  **−8 mm**, exactement la consigne nominale. Approfondir ne sert à rien
  (mesuré : à 312 mm, −14/−18/−20 se referment tous sur du vide et les doigts
  touchent la planche) et le bras arrive déjà 6 à 25 mm sous sa consigne. La
  prise nominale ne bouge pas d'un millimètre ; seules les reprises sont bornées.
- **Une tache trop grande n'est plus un carton** (`AIRE_CARTON_MIN/MAX`, 0,4 à
  2,0 fois l'aire attendue). Le 27/08, marqueur 11 absent, une tache de
  230 × 236 mm — **543 cm², plus de quatre fois le grand carton** — a été nommée
  « petit » à 226 mm, c'est-à-dire sur la balle, et le cycle est parti en boucle.
  Le gabarit par côtés ne pouvait pas l'arrêter : porté à 260 mm pour un carton
  vu de biais, il accepte un carré de 236. Le test se fait **après** le
  recentrage sur le cœur sombre — avant, il effaçait aussi le vrai grand carton.
- **La reconstruction par marqueur ne téléporte plus une boîte** : elle ne sert
  qu'à garder en vie une boîte déjà suivie qui vient de perdre son ouverture
  parce qu'on l'a remplie. Le 27/08 l'étiquette « petit » s'est posée **sur le
  bras**, à 210 mm, pendant qu'il portait la balle.
- **Le journal se déverse sur la sortie standard** — il ne vivait que dans la
  fenêtre Qt, et la seule trace après un cycle raté était une capture tronquée.

### Ajouté

- **Une boîte pleine se place par son marqueur** (`Vision._apprend_forme` /
  `_forme_depuis_marqueur`). Une boîte qui se remplit perd son ouverture (mesure
  du 25/08 : 126 → 59 cm²), donc son nom *et* le polygone dont le point de
  largage a besoin. L'écart marqueur → ouverture, appris quand elle était vide,
  la replace — exprimé dans le repère du MARQUEUR, il suit aussi une boîte
  tournée. Mesuré le 27/08 sur le vrai banc, écart gelé 5 s plus tôt :
  reconstruction à **6,5 mm d'écart médian (13 max)** pour le petit et **10,3
  (16,1)** pour le grand, contre 28 à 40 mm de marge intérieure du point de
  largage. Rien n'est persisté.
- **`pose_marqueur` rend l'orientation du marqueur** dans le plan de la planche,
  prise sur son premier côté ramené en base.

### Corrigé

- **Une ouverture là où une boîte est déjà suivie n'est plus prise pour un objet
  à trier.** Une boîte ne cesse pas d'être une boîte parce qu'on y met quelque
  chose. Mesure du 27/08, petit carton à (392, −133) marqueur 11 invisible : son
  ouverture est trouvée 38 fois sur 40 et **volée par le filtre des objets 33
  fois** — nommée « petit » 5 fois sur 40. Après correction : **75/80**, puis
  80/80 une fois le marqueur revenu.
- **La hauteur de largage compense l'affaissement du bras**
  (`z_largage_commande`, `affaissement_largage`). Mesuré le 27/08 : la pointe
  arrive 11,9 mm sous la consigne à 340 mm de portée et 25,3 mm à 470 — la garde
  de 25 mm au-dessus du rebord était donc mangée dès 410 mm et **nulle à 470**
  (pointe à 82,7 mm pour un rebord mesuré à 82,9). Vérifié à un azimut autre que
  celui de la régression : 108,0 / 107,1 / 109,0 mm atteints pour 108 voulus.

- **La pince ne s'ouvre plus si le bras n'est pas arrivé** (`_largage`,
  `ECART_LARGAGE_MAX = 45 mm`). Le 26/08 le largage a été commandé en
  (401, 204) à 450 mm, le bras s'est immobilisé en (373, −52) — 256 mm avant —
  et la pince s'est ouverte : le petit robot est tombé à côté du petit carton.
  `va_vers` rend la main quand le bras ne bouge **plus**, ce qui n'est pas la
  même chose qu'être à la cible. Au-delà de la tolérance, l'objet reste en main
  (`ECHEC_PORTANT`) et le point jamais atteint est mémorisé
  (`Contexte.largages_rates`) pour ne plus être proposé.
- **Une boîte identifiée par son marqueur ne se déplace plus sur une occlusion**
  (`SuiviCarton.marque_vue`). Le bras qui se place au-dessus du carton pour
  déposer le fait sortir de vue plus que `PEREMPTION_CARTON`, et la détection
  revient décalée de 50 à 170 mm ; cette position d'occlusion était adoptée,
  comptée comme un déplacement (« carton grand déplacé » ×4 dans le journal) et
  périmait le point de largage en plein transfert. La péremption ne relocalise
  plus une boîte marquée, et un saut marqué demande **deux images concordantes**
  (~0,2 s) au lieu d'une seule.
- **`marque` signifie « cette position vient du marqueur »**, non « le marqueur
  est visible quelque part » : une position relayée par la SVPRO, corrigée d'un
  décalage appris de 14 à 60 mm, n'a plus cette autorité.

### Modifié

- **Un carton au-delà de `PORTEE_LARGAGE_CONFORT` (400 mm) se vise par son bord
  proche**, plus par son milieu : tous les candidats gardent le même recul des
  parois, donc le bord proche dépose dedans lui aussi. Sur le carton du 26/08 le
  premier point de largage passe de 450 à 431 mm.

### Ajouté

- **Un objet déjà dans un carton n'est plus une cible** (`Fenetre._depose`,
  `MARGE_DEPOSE = 15 mm`) — la balle déposée était redétectée au fond de la
  boîte, **35,4 mm à l'intérieur de l'ouverture**, et le cycle repartait la
  chercher.
- **Le petit robot se saisit par son point le PLUS ÉPAIS**
  (`Vision.point_le_plus_epais`, `PRISE_PAR_EPAISSEUR`) — transformée de
  distance, moyennée sur tout ce qui dépasse 85 % de l'épaisseur maximale. Le
  centroïde de l'enveloppe convexe suivait les membres articulés : mesuré
  **23,5 mm hors du ventre**, sur un ventre de 41 mm de large. C'est ce qui
  faisait refermer la pince sur un maillon, d'où `objet saisi` puis `objet
  lâché pendant la remontée`. Le scotch garde le centroïde — c'est le centre de
  son anneau. Après correction : `objet saisi (angle 39)`, tenu jusqu'au
  largage.
- **Un décalage SVPRO par carton** au lieu d'un seul pour les deux — mesuré, la
  SVPRO tombe à 14 mm de l'arducam sur le grand carton et à 60 mm sur le petit,
  qu'elle voit par la tranche. Une moyenne des deux est fausse pour les deux.

- **L'ouverture du carton se mesure sur son cœur sombre** (`_coeur_sombre`) —
  une paroi de carton à l'ombre est sombre elle aussi, elle se colle à
  l'ouverture et le contour les avale toutes les deux. Le petit carton, **115 ×
  70 mm au mètre ruban**, était ainsi mesuré 105 × 203 mm. Un seuil d'Otsu à
  l'intérieur du seul creux les sépare : **67 × 115,5 mm**, soit la mesure
  réelle. Conséquences en chaîne — le point de largage se choisit sur ce
  polygone, donc il tombait au-dessus de la paroi plutôt que dans la boîte ; et
  les deux cartons, mesurés faux, devenaient indiscernables.
- **Rien à moins de 200 mm de la base n'est un carton** (`RAYON_BASE_MIN`) — le
  bras au repos était détecté comme un creux de 70 × 164 mm à 57 mm de la base
  et prenait le nom de « petit carton ». C'est le carton fantôme au milieu de la
  table, qui ne bougeait pas quand on déplaçait le vrai. Le masque cinématique
  ne suffit pas : il exige les angles, donc le pont vers la Pi, et sans lui il
  ne masque rien.
- **Désignation du grand carton par un clic** (`VueCliquable`,
  `_designe_grand`) — un clic sur un carton dans le flux caméra le déclare
  GRAND, l'autre devient le petit ; gardé dans `scripts/cartons_designes.json`,
  il suit les cartons qui bougent. Filet de sécurité : depuis que l'ouverture
  est mesurée juste, le gabarit sépare les deux cartons de lui-même. Le
  détecteur n'écrit jamais la désignation seul — laissé libre, il y a inscrit
  l'ombre du bras comme « petit carton » à (54, −18).
- **Identification des cartons par marqueur ArUco collé** *(optionnel, second
  moyen d'arriver au même résultat)*
  (`scripts/aruco_service.py`, `Vision.cartons_marques`) — `id 10` = grand
  carton, `id 11` = petit, 45 mm de côté, collés **à plat sur un rabat**. Le
  marqueur donne le nom sans ambiguïté *et* la hauteur du rebord (son plan est
  celui du rebord). `cv2.aruco` fait segfaulter l'OpenCV 4.6 du système où
  tourne le tableau de bord : la détection est déportée dans un processus du
  venv qui reste ouvert et reçoit les images par un tube — **4,5 ms par image**,
  contre ~1 s si on relançait un interpréteur à chaque fois. Service absent, la
  géométrie reprend la main sans bruit. Feuille à imprimer à 100 % :
  `~/marqueurs_cartons.png`.
- **Identité des cartons par continuité** (`CONTINUITE_CARTON = 150 mm`) — un
  carton déjà nommé garde son nom tant qu'il reste près de là où on l'a vu.
  C'est ce qui permet de le déplacer à la main sans qu'il échange son nom avec
  l'autre. L'ordre de décision est désormais : marqueur, puis continuité, puis
  robe et gabarit (ce dernier réduit au rôle d'amorce).
- **Hauteur de largage calée sur le rebord mesuré** (`fsm.z_largage`,
  `GARDE_LARGAGE = 25 mm`) — au lieu d'un rebord supposé à 60 mm. La garde
  réelle était de 17 mm, et négative pour un carton plus haut.
- **Tri par catégorie : trois classes d'objets, deux cartons de destination**
  (`scripts/pick_dashboard.py`, `scripts/pick_fsm.py`) — `scotch` → petit
  carton, `balle` et `robot` → grand carton. Le **cycle** est validé sur le
  robot réel le 24/08 pour les trois classes (prise, transport, largage dans un
  carton). L'**étiquetage grand/petit ne l'est pas** : voir « Connu, non
  résolu » plus bas. Chaque classe est reconnue par une signature qui ne
  dépend pas de l'éclairage : le **scotch est un anneau** (un trou dans le
  contour — à l'exposition 75 son bleu se lit H15 S90 V48, indistinguable du
  bois sombre), le **robot est noir désaturé** (S=44 contre S=170 pour le bois
  même à l'ombre) et long d'au moins 60 mm, la **balle** garde son détecteur
  jaune. Cycle mesuré : 58 à 99 s, saisie confirmée par le statut pince.
- **Deux cartons détectés et suivis séparément** — un `SuiviCarton` par
  destination, chacun rattrapé en 0,12 s quand on le déplace à la main, sans
  que la cible de l'autre bouge.

### Corrigé (25/08, après-midi)

- **Les objets étaient mesurés au plan du rebord des cartons (83 mm)** au lieu
  du plan où ils reposent (`HAUTEUR_OBJET`, 12 mm) — soit **7 % trop gros**.
- **Plafond du gabarit scotch 70 → 90 mm** : le rouleau blanc en fait 72,8 et
  était rejeté avant même d'être classé. Un seul des deux scotchs était détecté.
- **Plafond du gabarit robot 140 → 200 mm** : le petit robot a des membres
  articulés et son encombrement dépend de la pose où on le trouve — 71×109 mm
  ramassé, **79×146 pattes étalées**. À 140 il était rejeté pour 6 mm.
- **Le couple de la pince avait été monté à 250 pour le robot, puis annulé** :
  c'est une pièce imprimée en 3D à maillons fins, que le serrage casserait. Le
  lâchage venait de la visée, pas de la force. La raison est écrite dans le
  code pour qu'on ne le remonte pas.

### Validé sur le robot réel (25/08)

| Objet | Carton | Largage | Prise | Cycle |
|---|---|---|---|---|
| scotch blanc | petit | (358,7 · −156,7) Z=89,8 | confirmée, angle 30 | 64 s |
| scotch bleu | petit | (349,8 · −167,4) Z=90,5 | confirmée, angle 25 | 96 s |
| petit robot | grand | (311,0 · 167,4) Z=91,3 | confirmée, angle 39 | 68 s |

### Mesuré (25/08)

- **Le rebord des cartons est à 82,9 mm, pas 60.** Triangulation des deux vues
  sur l'ouverture, écart des rayons 12 mm. Or 60 mm était le plan sur lequel
  toute la géométrie des cartons se projetait : entre Z=0 et Z=100 le centre
  d'un carton se déplace de **50 mm**.
- **La piste « hauteur des parois par les deux caméras » est fermée.** Elle
  tient sur le carton proche (Z = 82,9 mm, écart 12 mm) et pas sur le lointain :
  la SVPRO en voit la **paroi du fond par la tranche**, pas l'ouverture, et la
  triangulation rend Z = **−27 mm** — sous la table — avec 39 mm d'écart entre
  les rayons. Ni l'appariement des centroïdes ni le recouvrement des masques ne
  la rattrapent.
- **Les dimensions séparent les deux cartons, une fois l'ouverture mesurée
  juste.** Contours gonflés par l'ombre des parois : 160×214 et 144×205 mm, 16 %
  d'écart pour 18 % de bruit — indiscernables. Cœurs sombres : **115 ± 7 cm²
  contre 74 ± 1 cm²**, soit six fois le bruit. La piste « dimensions » était
  bonne, c'est la mesure qui était fausse.
- **Détection des deux cartons, 25 images consécutives, bras dégagé** :
  avant 2/20 et 14/20 avec l'étiquette qui basculait à chaque image ; après
  **25/25 et 25/25**, étiquette stable, tremblement du centre 0,5 et 1,1 mm.
- **Point de largage vérifié dans les deux cartons** : marge aux parois +32 mm
  (petit) et +41 mm (grand), tous deux atteignables, largage à Z = 108 mm.
- **Enveloppe de largage balayée sur tout le plateau** (IK seule, pas de
  mouvement) : X de 200 à 480 mm, Y de −240 à +240 mm par pas de 40 mm.
  **Aucun trou** — toute position en deçà de `PORTEE_CARTON_MAX` (460 mm) admet
  une solution de largage, l'inclinaison de l'outil passant de 0° au centre à
  −60° aux angles. Un carton déplacé n'importe où sur la planche est donc
  atteignable.

### Connu, non résolu

- **Un objet déposé déforme le creux de son carton.** Le scotch blanc lâché
  dans le petit carton l'a fait passer de 74×127 à **83×172 mm** : l'aire ne
  sépare plus les deux boîtes et l'étiquette peut s'inverser sur une détection
  à froid. Contourné — la désignation est gardée dans
  `scripts/cartons_designes.json` et sert d'amorce — mais la mesure elle-même
  reste fausse tant qu'il y a quelque chose dans la boîte.
- **Le suivi du petit carton a sauté à (500 · −27), hors planche**, pendant le
  cycle du robot du 25/08. Sans conséquence — le robot visait le grand — mais
  c'est une fausse détection à traiter.

- **Lequel des deux cartons est le grand — RÉSOLU le 25/08.** La cause n'était
  pas le critère mais la mesure : le contour avalait l'ombre de la paroi et
  gonflait l'ouverture. Cœurs sombres, les deux cartons sont à 115 et 74 cm²,
  six fois le bruit. Restent en filet trois autres moyens d'y arriver — le clic,
  le marqueur ArUco, la continuité. Historique de ce qui avait été essayé sur
  les contours gonflés et n'avait pas tenu :
  Ni l'aire de l'ouverture (10 915 contre 9 981 mm² à une position, 138×202
  contre 62×113 mm à une autre — elle dépend trop de l'angle de vue), ni la robe
  (brun contre noir, mesurée `S174 V87` / 2 % de pixels sombres contre
  `S148 V52` / 59 %) n'ont tenu : le sens a dû être inversé deux fois et le
  24/08 au soir le scotch bleu, dirigé vers `petit`, a atterri dans le grand
  carton. Le transport et le largage sont justes ; c'est l'identité de la boîte
  qui ne l'était pas.
- **Masque du bras déduit de la cinématique** (`Vision.masque_bras`) — la
  silhouette du bras est projetée et retirée de l'image avant toute détection.
  Son ombre était un creux sombre cerclé de brun, donc une ouverture de carton
  parfaite.
- **Hauteur de prise par catégorie ET par régime** (`Z_PRISE_PAR_CLASSE`) —
  balle (−5 / 25 mm), scotch (2 / 11), robot (2 / 10). Chaque essai de saisie
  raté descend ensuite de 4 mm plutôt que de refaire le même geste.
- **Enveloppe de dépose portée de 360 à 460 mm** — l'outil se couche aussi pour
  larguer, comme il le fait déjà pour saisir.

### Corrigé

- **Le carton fantôme au milieu de la table** — trois fois de suite la machine a
  visé une ouverture inexistante (211, 1), (205, −16), (212, 6) et y a lâché
  l'objet. C'était l'ombre du bras : elle le suit image après image, donc elle
  se confirme aussi bien qu'un vrai déplacement, et aucun filtre de forme ou de
  taille ne l'arrête. Un carton ne peut plus être localisé à moins de 200 mm du
  bras, distance mesurée au bras **entier** et non à sa pointe. La mémoire sur
  disque contenait aussi ce fantôme et le ressortait à chaque redémarrage ; elle
  est désormais **une par carton** et n'est écrite que sur une détection propre.
- **La cible sautait d'un objet à l'autre en cours de descente** — le bras
  masquait le scotch visé, le détecteur trouvait l'autre rouleau 311 mm plus
  loin et la machine repartait à zéro. Porte de suivi à 80 mm.
- **Un changement de caméra n'est plus lu comme un déplacement de l'objet** —
  les 10 mm d'écart de repérage entre l'arducam et la SVPRO relançaient un
  `DETECTION` complet (11 s perdues, objet immobile).
- **Le dégagement exigeait la balle spécifiquement** et pouvait boucler sept
  fois à vide pendant que d'autres objets attendaient ; il exige maintenant la
  **vue de dessus** de n'importe quel objet, et ordonne son balayage par
  l'azimut de la cible dès le premier cycle.
- **Le scotch passait pour le robot** quand son trou n'était pas vu : la
  fermeture morphologique le bouchait (28 px pour l'anneau bleu). Fermeture
  supprimée, et le robot exige désormais 60 mm de longueur minimale.

### Mesuré

- **La limite verticale de 355 mm est mécanique.** Elle avait été mesurée en
  exigeant aussi `Z_TRANSFERT` au-dessus du point de prise ; en ne demandant que
  le survol et la prise, elle ne bouge pas d'un millimètre (350 mm passe,
  360 non). Piste fermée, ne pas re-tenter.
- **La SVPRO ne peut pas classifier comme l'arducam** — vue oblique, elle prend
  une paroi de carton pour le robot et ne voit pas les anneaux du tout. Elle
  fournit des positions ; c'est l'arducam qui nomme. Les deux vues affichent
  alors les mêmes étiquettes.

### Ajouté

- **Invariant de dépose : objet en main ⇒ jamais de retour au ramassage**
  (`scripts/pick_fsm.py`) — garde unique et non contournable dans
  `MachineEtats.pas()`. Deux états nouveaux : `RECHERCHE_CARTON` (cherche le
  carton en hauteur sans lâcher, balayage J1, repli sur la dernière position
  connue persistée) et `ECHEC_PORTANT` (garde l'objet et s'arrête, même en
  automatique). Seule une perte de prise — statut pince 1 ou 3 — relance la
  saisie. Le cycle tournait auparavant avec la balle en main indéfiniment :
  `TRANSFERT` échouait → `ECHEC` → `ATTENTE` → `DEGAGEMENT`.
- **Le carton est jugé AVANT la saisie** — `DETECTION` refuse de démarrer un
  cycle si le carton n'est ni vu ni mémorisé à portée. C'est le seul moment où
  le bras est dégagé et où la caméra le voit sans obstacle.
- **Point de largage choisi dans l'ouverture, au plus près du milieu** — viser
  le centre n'est pas obligatoire : mesuré, un centre à 363 mm inatteignable
  (à *toutes* les hauteurs de largage, 100 à 160 mm) pour une ouverture dont le
  bord proche est à 290 mm. Les candidats sont classés par distance au milieu,
  reculés des parois. Mesure : largage à 2–22 mm du milieu, 31–43 mm de marge.
- **Suivi du carton (`SuiviCarton`)** — lissage tant que la détection reste
  proche, hystérésis de 6 images concordantes avant d'admettre un déplacement,
  garde de taille (±45 %), péremption 4 s. Le rectangle affiché est la position
  suivie, pas la détection brute.
- **La SVPRO assiste l'arducam** — l'arducam reste la source du X/Y ; la SVPRO
  ne fournit que la hauteur, par triangulation des deux rayons, remplaçant
  l'hypothèse « centre de balle à 35 mm ». Relais complet quand le bras masque
  la vue de dessus. Refus si les rayons s'écartent de plus de 25 mm. Mesure du
  24/08 : écartement 2,3 mm, hauteur réelle 29,9 mm, correction XY 2,01 mm.
- **Chronomètre de cycle** — durée par état dans le journal, secondes qui
  défilent sur l'étape en cours, ligne `CYCLE COMPLET : XX s — les 3 étapes les
  plus coûteuses` à chaque retrait.
- **Tests** — `tests/test_pick_fsm_depose.py` (17 tests : invariant de dépose,
  point de largage, descente depuis le bras dressé) et
  `tests/test_suivi_carton.py` (8 tests).

### Corrigé

- **Chaque mouvement coûtait 22,7 s d'attente** (`va_vers`) — l'arrivée était
  jugée sur l'atteinte de la consigne à 1,2° près, or l'affaissement laisse un
  écart permanent d'environ 1,9° sur J2 : le test n'était jamais satisfait et
  l'attente allait au bout de sa patience. Mesuré identique à vitesse 25 et 50,
  ce qui prouve que le temps ne venait pas du robot. L'arrivée se détecte
  désormais à l'**immobilité** du bras : **22,7 s → 1,35 s par mouvement**, à
  vitesse inchangée.
- **Détection du carton par la couleur** — carton H14 S171 V60 et planche
  H15 S187 V84 : même teinte, l'ancien seuil prenait la planche entière pour un
  carton (tache de 30 000 px², centroïde à 300 mm de la vraie boîte). Remplacé
  par la recherche d'un **creux sombre entouré de brun** dans le plateau projeté
  depuis les marqueurs.
- **Matrice intrinsèque non rescalée** (`pick_dashboard.Vision`) — la SVPRO est
  calibrée en 800×600 et lue en 640×480 ; avec la matrice brute du `.npz`, les
  marqueurs se reprojetaient à 200 mm de leur position. Passe par
  `camera_registry.load_intrinsics`.
- **`PORTEE_MAX` refusait des balles atteignables** — 335 mm alors que la
  mesure donne 330, 340 et 350 mm résolus (roulis +30, +30, +60) et 360 non.
  Une balle à 343,6 mm était refusée. Porté à **355 mm**. Incliner l'outil
  n'ajoute rien : testé de +10 à +30°, aucune solution.
- **Plantage du largage sur `None @ TOOL`** — le bouton « détecter le carton »
  remet `R_carton` à `None` ; un clic pendant la boucle faisait lever
  `matmul: Input operand 0 does not have enough dimensions`. Le largage repasse
  par la recherche.
- **Approche refusée depuis le bras dressé** — la pointe au repos est à 518 mm,
  la cible d'approche à 110 : le garde-fou anti-plongeon (220 mm par ordre)
  refusait, et le cycle bouclait. Découpage en étapes interpolées dans l'espace
  **articulaire** — descendre par paliers au-dessus de la balle ne marche pas,
  à Z=340 l'outil ne peut pas être tenu vertical. Le nombre d'étapes se règle
  sur le profil réel : l'interpolation n'est pas monotone, la pointe monte
  d'abord à 562 mm avant de plonger.
- **Veto de dernière seconde avant le largage — retiré** — à cet instant le bras
  masque le carton, la détection sautait de 55 à 171 mm et le cycle repartait en
  boucle sans jamais déposer. Une détection de carton à moins de 120 mm sous la
  pointe est désormais ignorée : c'est le bras ou son ombre.
- **Boucle infinie sur échec** — arrêt après 3 échecs d'affilée sans progrès,
  compteur remis à zéro par chaque dépose réussie ; le fil du robot s'arrête dès
  que la machine ne change plus d'état.
- **Extrinsèque SVPRO** — dérivée à 16,5 mm d'erreur moyenne sur les 4
  marqueurs, recalibrée sur 16 coins (RANSAC+LM, leave-one-out) : **1,57 mm**,
  au niveau de l'arducam (1,24 mm).

### Performance

- **Le solveur ne cherche plus le roulis à chaque fois** — un roulis qui échoue
  épuise les 22 amorces (5 s), celui qui marche répond en 40 ms. Le roulis
  retenu est réessayé en premier, rangé **par bande d'allonge de 25 mm** (celui
  appris à 257 mm échoue à 357 mm). La pose du carton est mise en cache tant
  qu'il n'a pas bougé de plus de 12 mm. Mesure : **16,7 s → 0,04 s** au retour
  sur une position connue ; 0,83 s après un déplacement réel de 110 mm.
- **L'affaissement n'est plus redécouvert à chaque cycle** — la correction
  articulaire est retenue sur disque et réinjectée dès la première passe de
  convergence. Elle valait auparavant deux passes, donc deux mouvements
  (mesure : passe 1 à 10,79 mm, passe 2 à 4,15, passe 3 à 0,38).
- **Pause de stabilisation supprimée sur les transits** — la seconde d'attente
  après un mouvement ne sert qu'avant une *mesure* ; se dégager, transférer et
  se retirer n'en mesurent aucune.
- **Attente de pince adaptative** — on attend un statut décidé (1/2/3) au lieu
  de 2,2 s forfaitaires ; remontée en 3 paliers au lieu de 4.

### Ajouté

- **Asservissement visuel en boucle fermée (`mycobot_gateway/visual_servo/`)** —
  machine à états pick-and-place complète, testable image par image sans matériel :
  fusion multi-caméras, suivi de Kalman avec compensation de latence, loi de
  commande saturée, superviseur de sûreté à 9 conditions, IK différentielle sur
  **matrice de rotation** (jamais d'angles d'Euler). Lancement :
  `ros2 launch mycobot_gateway visual_servo.launch.py` — démarre **désarmé**
  (`dry_run:=true`), attend un `start` explicite sur `/visual_servo/command`.
  47 tests unitaires.
- **Calibration extrinsèque caméra→base** (`training/calibration/calibrate_camera_base_extrinsic.py`) —
  16 coins au lieu de 4 centres, RANSAC+LM, pooling multi-images, validation
  **leave-one-out** (le seul chiffre qui mesure un point neuf). Résultats :
  arducam RMS 1,01 px / LOO 3,1–3,5 mm ; svpro RMS 1,36 px / LOO 0,4–3,2 mm.
  Stabilité vérifiée après 2 jours : **0,8 à 1,7 mm** de dérive.
- **Cycle pick-and-place complet validé sur robot réel (20/08/2026)** — balle
  localisée par vision, approche, descente par paliers, saisie vérifiée par
  statut pince, transport, dépôt en bac confirmé par statut **et** par image.

### Corrigé

- **`send_coords` est inutilisable sur cette unité** — comparaison A/B sur cible
  et métrique identiques (267 mm à parcourir) : méthode officielle Elephant
  Robotics **247,8 mm d'erreur** (9 % du trajet) contre **18,2 mm** (93 %) via
  `send_angles` + IK. Les deux reçoivent `OK` du bridge : la méthode constructeur
  **échoue en silence**. Cause mesurée : blocage de cardan, toute la tâche se
  déroulant entre RY = −78° et −83°.
- **Orientation cible tournée selon l'azimut** — garder une orientation de bride
  fixe en visant un azimut différent tord le poignet : résidu IK **20,0 mm** sur
  33° d'écart, contre **0,19 mm** avec `Rz(Δazimut) @ R_référence`. Placement
  final obtenu à 3,9 / 0,6 / **0,1** mm en X/Y/Z.
- **Compensation de l'affaissement gravitaire** — le bras arrive systématiquement
  ~13 mm plus bas que commandé à vide, ~15 mm chargé, de façon reproductible sur
  tous les paliers. Compensé, l'erreur verticale tombe à **~2 mm**.
- **Branche IK** — toutes les poses historiques (`observation_clear`, pick du
  17/08) sont sur la branche *coude bas*, plaquée contre la butée J2 (**marge 0°**),
  ce qui rendait toute boucle fermée impossible et expliquait les sauts de branche
  de 150° sur J4. La branche *coude haut* (J3 < 0) atteint les mêmes poses avec
  **23 à 72° de marge**. Transition validée sur matériel.
- **Vérification de prise** — un statut de pince **inconnu** ne vaut plus
  vérification réussie (`is not True` au lieu de `is False`) : `bridge_pi_simple.py`
  n'implémente pas `get_pro_gripper_status`, ce qui rendait le contrôle
  silencieusement inopérant. Utiliser **`scripts/gripper_bridge.py`** sur la Pi.
- **Levage de contrôle** — délai d'expiration ajouté : chargé, un levage commandé
  à +5 mm donne **−2,6 mm** réels, et l'étape bouclait indéfiniment.
- **Perte d'objet pendant la montée** — surveillée à chaque période au lieu de la
  seule arrivée à hauteur de transport.
- **Passe de serrage désactivée par défaut** — sans effet mesuré : la pince cale à
  l'angle 52 dès le premier contact et commander 12 ne la bouge pas. Le seul
  levier réel est `set_pro_gripper_torque`.

- **Pick-and-place vision-guidé (démonstrateur autonome)** — localise un objet par
  caméra puis l'exécute en cartésien sur le vrai robot, sans dashboard :
  - `scripts/pick_and_place_vision.py` (contrôle : approche top-down → descente →
    serrage → vérif statut → dépose ; `--keep-ori`, `--approach-ori`).
  - `scripts/pick_and_place_vision_live.py` (perception+glue : détecteur `color`/`yolo`,
    `--camera-source {rosbridge,v4l2}`, `--robot-via {rosbridge,socket}`).
  - `mycobot_gateway/vision/multiview_localizer.py` — extrinsèque DREAM live,
    `pixel_ray`, `triangulate` (2 vues), repli plan-table mono.
  - Orientation de prise MyCobot `[-91.3, 10.2, -148.9]` (pas `[180,0,0]`) ;
    `send_coords` plafonné à ±350 mm côté firmware.
- **Extrinsèque ArUco table** — 4 marqueurs 80 mm à positions mesurées,
  `training/calibration/calibrate_arducam_markers.py` (RMS 0.71 px), localisation au cm.
  Fichiers : `workspace_markers.yaml`, `arducam_extrinsic_markers.yaml`,
  `aruco_markers_workspace.pdf`.
- **Bridge** — action `set_color` (LED Atom) dans `scripts/gripper_bridge.py`.
- **Dataset gripper 8-kp (scaffolding)** — `training/dream/convert_to_ndds_gripper.py`
  (`--gripper-absent`), `training/capture_real_3cam.py` (gripper 110 mm au garde-au-sol).

- **Dashboard DREAM — multi-caméras / fusion (auto-détection)** : le dashboard
  prend maintenant 1 ou 2 caméras calibrées de façon flexible, sans édition de
  code. Nouveaux éléments :
  - `mycobot_gateway/vision/camera_registry.py` — sonde `v4l2-ctl`, identifie
    arducam/SVPRO, charge et **rescale** leur intrinsèque existante (`cam_3` /
    `cam_2` 800×600→640×480), fixe l'exposition (arducam 75, SVPRO normale).
  - **Fusion *solve-then-fuse*** — chaque caméra résout d'abord son propre `q`
    (mode cohérence par vue), puis on fusionne **par joint**, pondéré par
    l'observabilité (keypoint observant détecté ET reprojection ≤ 15 px). Le `q`
    fusionné n'est jamais pire que la meilleure caméra sur chaque joint, et lève
    l'occlusion (une vue reprend ce que l'autre perd). Remplace le bundle partagé
    `solve_joint_angles_multiview` (conservé mais inutilisé) qui basculait de
    branche (J1 −43°). Repli **MONO via {caméra}** si la primaire devient aveugle.
  - `launch/dream_multicam.launch.py` — launch unique qui auto-détecte les
    caméras et spawne une branche `camera_publisher + dream_inference` par
    caméra + `joint_sync` + `bridge_tour` + dashboard.
  - Dashboard : param `cameras`, badge « 🔗 FUSION N vues » / « MONO via … »,
    vues empilées **verticalement** (chaque vue secondaire porte le même HUD que
    la primaire). **Tableau keypoint = fusion** (erreur moyenne des caméras
    détectant chaque point, `(fusion)`/`(caméra)`/`non détecté`) + ligne
    **Détection globale (fusion) : N/7 kp** (union des vues).
  - `camera_publisher` (param `output_topic`) et `dream_inference` (param
    `output_prefix`) paramétrés pour lancer une instance par caméra.
  - Astra hors périmètre (pas de nœud V4L2 ni d'intrinsèque PnP).
  Détails : [`docs/DREAM_VALIDATION_DASHBOARD.md`](docs/DREAM_VALIDATION_DASHBOARD.md)
  § Multi-caméras. ⚠ Fusion 2-cam non encore validée sur matériel réel (SVPRO à
  brancher) ; chemin mono validé.
- **Dashboard DREAM — 3 filtres temporels au choix (aucun par défaut)** : groupe
  de boutons radio `aucun` · `kalman` · `passe_bas` (EMA α=0.3) · `moyenne`
  (fenêtre glissante 6). Le Kalman n'est **plus** activé d'office. Changer de
  filtre purge les trois états (`reset_kalman()`). Le sous-dossier CSV suit le
  filtre actif (`kalman/`, `passe_bas/`, `moyenne/`).
- **Dashboard DREAM — anti-clignotement** : keypoints secondaires **tenus 0.8 s**
  après leur dernière détection (`display_keypoints`, affichage seul — le solveur
  garde les détections réelles) ; pastille de pose verte tant qu'une vue a détecté
  ≥4 keypoints dans la dernière seconde (`recently_detecting`), corrige la pastille
  qui jaunissait sans mouvement.
- **Dashboard DREAM — `reset_kalman()`** : sur `SET Angles` / `SET Coords` /
  `Pose automatique`, les filtres de Kalman sont réinitialisés. Le mouvement
  commandé étant connu comme réel, le portail anti-aberration ne le gèle plus
  (avant : la courbe filtrée restait bloquée sur l'ancien angle, ex. J2 −45°
  rejeté). La prochaine mesure DREAM devient la nouvelle base.
- **Dashboard DREAM — CSV filtrés séparés** : quand un filtre temporel est actif,
  les acquisitions vont dans un sous-dossier au nom du filtre (`…/kalman/`,
  `passe_bas/`, `moyenne/` — colonne `dream` = valeur filtrée) ; sans filtre,
  valeur brute dans le dossier parent. Les deux séries restent comparables sans
  mélange.
- [`docs/DREAM_VALIDATION_LAUNCH.md`](docs/DREAM_VALIDATION_LAUNCH.md) — procédure
  de lancement des 5 nœuds du dashboard de validation DREAM, table de diagnostic
  (quel symptôme → quel nœud manquant), et le piège `.venv` qui casse toute
  commande ROS2 (Qt xcb / `KeyError: 16`). Inclut le diagnostic de latence du
  16/07 (cause racine `net.core.rmem_max`, correctifs caméra mesurés puis revertés).
- [`docs/CAMERA_CALIBRATION.md`](docs/CAMERA_CALIBRATION.md) — calibration caméra.

### Modifié

- **Dashboard DREAM — réglage Kalman** : `q_pos` abaissé `radians(3.0)²` →
  `radians(0.5)²` (courbe plus lisse au repos). Labels KPI `MAE`/`RMSE` annotés
  `(J1–J6)` pour rappeler que le compteur couvre les 6 joints.
- **Dashboard DREAM — poids solveur** `_CONSISTENCY_REG_VEC`
  `[1.5, 1.5, 40, 40, 40, 1.5]` → `[10, 40, 40, 40, 40, 1.5]` : J2 épinglé à
  l'encodeur (40) pour corriger la bascule de branche monoculaire sous la caméra
  quasi-zénithale (~45° → ~2-3°) ; J1 légèrement raffermi (10). Détails et
  arbitrages : [`docs/DREAM_VALIDATION_DASHBOARD.md`](docs/DREAM_VALIDATION_DASHBOARD.md)
  § Filtrage temporel / Poids solveur.

### Diagnostiqué (aucun correctif appliqué)

- **Warnings `⚠️ Dropped frame`** de `camera_publisher` : la caméra négocie
  **YUYV (10 fps max)** au lieu de MJPG (30 fps) — `cv2.CAP_PROP_FOURCC` est
  silencieusement ignoré par le backend GStreamer — alors que le timer tire à
  30 Hz. Deux `read()` sur trois tombent donc à vide. Confirmé par
  `v4l2-ctl --list-formats-ext`.
- **Exposition manuelle=75 trop basse** pour l'éclairage actuel (image quasi
  noire, pixels 11-49/255) — valeur calée sur l'éclairage de session4, à re-tuner
  comme le prévoit le docstring de `set_manual_exposure()`.
- **Gripper** : `bridge_tour` et `dream_validation_dashboard` n'ont **aucun**
  support gripper ; seul `bridge_pi_simple.py` expose `gripper_open`/`gripper_close`
  via l'API générique tout-ou-rien `set_gripper_state(flag, speed)`.

---

## [1.16.0] - 2026-07-13

### 🎯 Ancre de pose multi-vue + diagnostic d'observabilité J5

Investigation déclenchée par un squelette vert (encodeurs/FK) visiblement décalé
du bras réel dans le dashboard de validation, alors que le squelette DREAM
suivait correctement le bras.

- **Bug trouvé et corrigé — ancre de session dégénérée** : l'ancre de pose
  caméra (`dream_validation_dashboard.py`) était calculée comme une médiane de
  30 solves `solvePnP` pris pendant la fenêtre de démarrage — mais le bras était
  systématiquement **statique** à ce moment-là (étendue de pose mesurée : 0° sur
  les 6 joints). Une médiane de solves répétés sur une seule pose ne moyenne que
  le bruit de détection, elle ne peut ni voir ni corriger l'ambiguïté de rotation
  qu'une vue monoculaire unique laisse sous-contrainte pour une chaîne de
  keypoints quasi colinéaire. Mesuré : RMS 10.85px à la pose de capture, RMS
  122.85px après un déplacement de 30° sur J2 (erreur croissante vers le bout de
  la chaîne — signature classique de dégénérescence PnP mono-vue).
  **Fix** : l'ancrage accumule maintenant une fenêtre glissante de 30 à 50 frames
  et n'accepte de figer l'ancre qu'une fois une diversité de pose confirmée
  (≥3 poses distinctes, ≥15° de variation sur ≥2 joints) ; toutes les
  correspondances 3D–2D de la fenêtre sont alors poolées pour ajuster UNE seule
  pose caméra. Message d'instruction affiché tant que le bras reste statique.
  **Aucun fichier d'extrinsèque, ni avant ni après** — l'ancre reste dérivée en
  direct à chaque lancement. Validé sur le robot réel : squelette vert
  correctement projeté après le fix.
- **Diagnostic — J5 structurellement faiblement observable** : seul le keypoint
  `link6` dépend de la rotation propre de J5 (un seul point 2D pour un DoF). Un
  test de sensibilité (`training/dream/j5_observability_test.py`, angle balayé
  sur toute sa plage mécanique, autres joints + pose caméra fixes) montre une
  bande d'ambiguïté de **~15° (vue de face) à ~23° (vue de dessus)** — plusieurs
  valeurs de J5 reprojettent à moins de 5px les unes des autres, indiscernables
  au bruit typique du détecteur. **Conclusion : c'est un problème de géométrie,
  pas de réglage du solveur** — augmenter `reg_weight` masquerait le symptôme
  sans le résoudre. Pistes non implémentées : seconde caméra, ou prior
  géométrique plus fort. `reg_weight` et le solveur laissés inchangés.

### Ajouté

- `training/dream/j5_observability_test.py` — test de sensibilité J5 (caméra
  synthétique construite en code, aucune calibration extrinsèque chargée).
- `training/dream/j5_observability_test*.png` — preuve expérimentale (3 angles
  de vue).
- Avertissement structurel J5 permanent dans le panneau KPI du dashboard.
- KPI « Erreur RMS des angles (J1-J4, hors J5/J6) » — même logique que
  l'exclusion déjà en place pour J6, pour que le chiffre de validation globale
  ne mélange pas silencieusement un joint connu géométriquement ambigu.

### Modifié

- `mycobot_gateway/mycobot_gateway/dream_validation_dashboard.py` — ancrage de
  pose multi-vue (voir ci-dessus) ; logs de diagnostic à la capture de l'ancre
  (couverture par keypoint, étendue de pose, RMS de reprojection sur la
  fenêtre).

---

## [1.15.0] - 2026-07-13

### 🖥️ Dashboard PyQt de validation temps réel DREAM vs encodeurs

Premier des 3 dashboards de validation demandés (voir réunion "Validation Modèle
IA — Cercles EndEffector") : superposition en direct des keypoints reconstruits
depuis les encodeurs (FK) et des keypoints détectés par DREAM, sur le flux caméra
réel.

- **Aucune extrinsèque pré-calibrée** : la pose caméra est résolue à chaque frame
  par `solvePnP` (points 3D FK aux angles encodeurs courants ↔ détections 2D
  DREAM), à partir de l'intrinsèque Arducam seule (`training/calibration/cam_3.meta.json`).
  Évite la péremption d'un fichier d'extrinsèque figé (cf. caméra bougée juin→juillet).
- Testé en aveugle (sans matériel) avec des messages ROS2 synthétiques : overlay,
  calcul d'erreur par keypoint et rendu Qt validés (erreur de reprojection ~0 px
  sur vérité terrain connue).
- Dashboards 2 (pilotage + KPI) et 3 (courbes 6 joints encodeur vs IA) : onglets
  scaffoldés en placeholder. Nécessitent un ancrage de pose caméra pour être bien
  posés — l'estimation conjointe angles+pose caméra à partir d'une seule vue
  monoculaire est mathématiquement indéterminée sans lui (vérifié : erreur de
  reprojection quasi nulle atteignable avec >60° d'erreur angulaire).

### Ajouté

- `mycobot_gateway/mycobot_gateway/dream_validation_dashboard.py` — dashboard
  PyQt5, 3 onglets, en-tête avec logo ABMI. `ros2 run mycobot_gateway
  dream_validation_dashboard` (`--ros-args -p sim:=true` pour Gazebo).
- `mycobot_gateway/mycobot_gateway/assets/abmi_engineering_logo.jpeg`
- `training/dream/dream_angle_solver.py` — solveur angles+pose caméra conjoint à
  partir des seuls keypoints 2D (parké : confirmé mal posé sans ancrage, voir
  ci-dessus ; conservé pour référence future).

### Modifié

- `mycobot_gateway/setup.py` — entry point `dream_validation_dashboard`.

---

## [1.14.0] - 2026-07-08

### 🔬 Eye-to-hand : plateforme visual-servoing + cartographie détection vs récupération d'angles

Exploration de l'estimation d'angles par caméra unique (eye-to-hand) sur les 3
caméras réelles. Constat structurant : **détection et récupération d'angles sont
deux problèmes séparés.**

- **Détection par caméra** (real_3cam, `vgg_ultimate_v4_mix_ft_e30`) : svpro 98%,
  astra 95%, arducam 89%. → la caméra **astra est bonne** ; l'échec de l'astra
  fraîche (48%) était un problème de **placement** (hors-domaine), pas la caméra.
- **Récupération d'angles** : la caméra **mono** (arducam/svpro, sans depth) est
  mal conditionnée — angles à 7–24° même amorcés (ambiguïté de profondeur). Le
  **depth (astra)** la lève (self-test j1–j4 <2°). → pour une caméra unique, la
  profondeur est indispensable.
- **Self-calibration marker-free** (`self_calibrate_arducam.py`) : cale
  l'extrinsèque sur les keypoints DREAM. **Limite prouvée** : circulaire — elle
  absorbe le biais du détecteur (le squelette FK suit les détections décalées, pas
  le vrai bras). Un extrinsèque **indépendant** (4 ArUco) reste nécessaire.

### Ajouté

- `training/dream/visual_servoing_platform.py` — plateforme 6 fenêtres (une par
  joint) : angle réel (encodeur) vs estimé (caméra), modes live + rejeu.
- `training/dream/visual_servoing_dashboard.py` — dashboard avancé : vue caméra
  (squelette FK vérité + keypoints IA superposés) + 6 courbes + barre d'état.
- `training/dream/keypoint_accuracy_curve.py` — courbe PCK + erreur/keypoint
  (évaluation modèle sans calibration ; découpage par caméra via `offset:every`).
- `training/dream/check_dream_detection.py` — pré-check détection (zéro calibration).
- `training/dream/self_calibrate_arducam.py` — extrinsèque robot-as-target (marker-free, RANSAC).
- `training/dream/capture_arducam.py` — capture arducam RGB + encodeurs (réglage image 3-cam).
- `training/dream/ik_reach_point.py` — point → IK → angles (+ `--send`), validé réel (1° mécanique).
- `training/calibration/arducam_preview.py` — preview arducam + reprojection marqueurs/squelette robot.

### Modifié

- `training/dream/plot_angle_error_curve.py` — ajout du **mode 2D** (arducam mono,
  reprojection) en plus du mode 3D depth (astra).

---

## [1.13.0] - 2026-07-08

### 🎯 Pose estimation — sim-to-real comblé : réel 91.6% (fine-tune mixte terminé)

Le fine-tune mixte annoncé en 1.12.0 est **terminé et validé**.
`vgg_ultimate_v4_mix_ft_e30`
(`checkpoints_dream/vgg_ultimate_v4_mix_ft_e30/best_network.pth`) fait passer la
détection réelle de **≈27% (v4 synth-only) à 91,6%** sur `real_3cam_val_ndds`
(1500 frames jamais vues, 3 caméras), sans régression synthétique.

- **Détection par keypoint** (3 caméras, 1500 frames) : base/link1/link2 100%,
  link3 97,3%, link4 89,8%, link5 75,7%, link6 78,4% — overall **91,6%**.
- **Erreur médiane** : overall 2,91px (base ~1,6 · link3 7,2 · link4 15,9 ·
  link5 21,9 · link6 27,4). Les distaux restent le point faible relatif mais ont
  le plus progressé pendant le fine-tune (+27–33% de MSE).
- Entraînement : depuis le checkpoint v4 (`--pretrained`), mix 50K synth + réel
  oversamplé ×5, `scale_limit=0.3`, poids kp `[1,1,1,1,1.5,1.5,6.0]`, 30 epochs
  (best 27), val_loss 0,000942, 13,8 h.
- **Biais d'échantillonnage corrigé** : `evaluate_dream.py` en défaut 500 frames
  tombait à 100% sur arducam (step=3,0 en phase avec l'ordre des caméras) ;
  `--max-samples 1500` rétablit les 3 caméras et améliore les distaux.

Plan et méthodo : [`training/dream/FINETUNE_MIX_REAL3CAM_PLAN.md`](../training/dream/FINETUNE_MIX_REAL3CAM_PLAN.md).

### 🔭 Prochaine direction — pose estimation eye-to-hand + visual servoing

Cadre fixé pour la suite : caméra **fixe eye-to-hand** placée devant le bras
→ DREAM estime les keypoints → conversion en angles articulaires → **courbe
d'écart par joint** (angles estimés vs encodeurs réels) comme livrable
d'évaluation, puis **visual servoing** pour le pick-and-place. Maillons manquants
identifiés : calibration extrinsèque `T_base_camera` de la caméra fixe, puis
brique glue keypoints → angles (reprojection-min sur la FK existante
[`training/dream/mycobot_fk.py`](training/dream/mycobot_fk.py) /
[`training/dream/mycobot_ik.py`](training/dream/mycobot_ik.py)).

### Ajouté — outillage pose estimation eye-to-hand (astra RGB-D)

Pipeline complet keypoints → angles → courbe d'écart par joint, caméra astra
fixe devant le bras. Validé en simulation ; premier run réel en cours.

- [`training/dream/estimate_angles_from_keypoints.py`](training/dream/estimate_angles_from_keypoints.py)
  — remonte des keypoints DREAM aux angles j1..j6. Mode 2D (reprojection, `cv2`)
  et **mode 3D** (depth → correspondance 3D). Self-tests : le 3D récupère
  j1–j4 à <2° **sans amorçage** (la profondeur supprime la fragilité mono) ;
  j5 faible, **j6 non observable** (keypoint sur l'axe de j6 — limite structurelle).
- [`training/calibration/oni_grabber_rgbd.cpp`](training/calibration/oni_grabber_rgbd.cpp)
  — grabber OpenNI Astra : couleur + depth aligné couleur (D2C) + FOV (intrinsèques)
  vers `/dev/shm`. Extension du grabber couleur existant.
- [`training/calibration/calibrate_astra_extrinsic_shm.py`](training/calibration/calibrate_astra_extrinsic_shm.py)
  — extrinsèque `T_base_camera` par recalage 3D (Kabsch) sur les marqueurs sol,
  sans ChArUco. Sort `astra_extrinsic.yaml` + `cam_astra.npz`.
- [`training/calibration/check_astra_markers.py`](training/calibration/check_astra_markers.py),
  [`training/calibration/astra_preview.py`](training/calibration/astra_preview.py)
  — aide au cadrage / preview live couleur+depth.
- [`training/dream/capture_astra_rgbd.py`](training/dream/capture_astra_rgbd.py)
  — dataset RGB-D + encodeurs (mouvement calqué sur `capture_real_3cam` :
  home d'abord, `speed=25`, `settle=3s`). Réutilise le bridge TCP validé.
- [`training/dream/plot_angle_error_curve.py`](training/dream/plot_angle_error_curve.py)
  — le livrable : DREAM → depth → angles vs encodeurs → courbe d'écart par joint.
- [`training/calibration/CALIBRATION_ASTRA_EXTRINSIC.md`](training/calibration/CALIBRATION_ASTRA_EXTRINSIC.md)
  — procédure de calibration extrinsèque.

### Modifié — Documentation

- [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) — historique modèles DREAM : `vgg_ultimate_v4_mix_ft_e30` finalisé (91,6% réel), date à jour.
- [`SESSION_RESUME.md`](SESSION_RESUME.md) — entrée datée 8 juillet 2026 (état pose estimation + direction eye-to-hand).

---

## [1.12.0] - 2026-07-06

### 🎯 Pose estimation — record synthétique 99.4% (v4) + fine-tune mixte réel en cours

`vgg_ultimate_v4_e50` (50K synthétique, intrinsèques caméra corrigées) évalué à
**99.4% de détection** (2.61px erreur moyenne), dépassant le précédent record
v2 (97.7%). Voir [`training/dream/VGG_ULTIMATE_V4_50K.md`](training/dream/VGG_ULTIMATE_V4_50K.md).

Le transfert sim-to-real reste bloqué à ≈27% sur `real_3cam_ndds` malgré ce
gain. Un fine-tune depuis `best_network.pth` sur un mix synthétique 50K + réel
3 caméras ×5 (`train_dream_ultimate_v4_mix.py`, `scale_limit=0.3`, 30 epochs)
est en cours pour combler l'écart — voir
[`training/dream/FINETUNE_MIX_REAL3CAM_PLAN.md`](../training/dream/FINETUNE_MIX_REAL3CAM_PLAN.md).

### Modifié — Documentation

- [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) — historique modèles DREAM à jour (v4, mix fine-tune)
- [`training/README.md`](training/README.md), [`training/dream/README.md`](training/dream/README.md) — tableaux de résultats à jour
## [1.15.2-pre] - 2026-06-09 — branche `feature/pick-and-place`

### Calibration main-œil robot réel — pipeline complet + nœuds caméra

#### Ajouté

- [`mycobot_gateway/calibrate_hand_eye_node.py`](mycobot_gateway/mycobot_gateway/calibrate_hand_eye_node.py) :
  nœud interactif de calibration main-œil (eye-to-hand). Détecte le marqueur ID 20
  via ArUco solvePnP, propose un balayage automatique de 30 poses (j4/j5/j6), résout
  la transformation T_base←cam via OpenCV Tsai, sauvegarde en YAML.
- [`mycobot_gateway/calibrate_extrinsic_node.py`](mycobot_gateway/mycobot_gateway/calibrate_extrinsic_node.py) :
  nœud d'étalonnage extrinsèque caméra (PnP sur 4 marqueurs sol fixes).
- [`mycobot_gateway/reach_target_aruco_node.py`](mycobot_gateway/mycobot_gateway/reach_target_aruco_node.py) :
  nœud de déplacement du bras vers une cible ArUco localisée par `aruco_localizer_node`.
- [`mycobot_gateway/orbbec_camera_publisher.py`](mycobot_gateway/mycobot_gateway/orbbec_camera_publisher.py) :
  publisher dédié caméra Orbbec (OpenCV → `/camera/image_raw`).
- [`mycobot_gateway/camera_live_view.py`](mycobot_gateway/mycobot_gateway/camera_live_view.py) :
  visualiseur local (cv2.imshow) du flux `/camera/image_raw`.
- [`mycobot_gateway/camera_web_view.py`](mycobot_gateway/mycobot_gateway/camera_web_view.py) :
  serveur HTTP mjpeg du flux caméra (port 8080).
- [`scripts/aruco_dictionary_probe.py`](scripts/aruco_dictionary_probe.py) :
  outil diagnostic — détecte quel dictionnaire ArUco correspond au marqueur physique.
- [`scripts/measure_aruco_workspace.py`](scripts/measure_aruco_workspace.py) :
  mesure les positions X/Y/Z des marqueurs workspace depuis une image capturée.
- [`training/calibration/camera_extrinsic.yaml`](training/calibration/camera_extrinsic.yaml) :
  matrice extrinsèque caméra mesurée (T_base←cam).
- [`training/calibration/workspace_markers.yaml`](training/calibration/workspace_markers.yaml) :
  positions XY des marqueurs workspace (IDs 19/25/23/26) en repère base robot.

#### Modifié

- [`mycobot_gateway/aruco_localizer_node.py`](mycobot_gateway/mycobot_gateway/aruco_localizer_node.py) :
  IDs workspace mis à jour (0-3 → 19/25/23/26), taille 50 mm → 25 mm, positions
  chargées depuis `workspace_markers.yaml` au lieu d'être codées en dur.
- [`mycobot_gateway/joint_sync.py`](mycobot_gateway/mycobot_gateway/joint_sync.py) :
  parsing d'angles unifié — accepte `ANGLES:`, `angles:`, `angles_ok:` ;
  ignore les réponses d'erreur `-1` (lecture série ratée).
- [`mycobot_gateway/bridge_tour.py`](mycobot_gateway/mycobot_gateway/bridge_tour.py) :
  IP par défaut `.225` → `.221` ; logs send/recv abaissés à `debug` (réduit le bruit).
- [`setup.py`](mycobot_gateway/setup.py) : entry points ajoutés pour
  `orbbec_camera_publisher`, `camera_live_view`, `camera_web_view`.

---

## [1.15.1-pre] - 2026-06-03 — branche `feature/pick-and-place`

### Pick-and-place Gazebo — débug visuel (GUI + ArUco textures + HOME stable)

#### Modifié

- [`launch/pick_and_place_aruco.launch.py`](mycobot_gateway/launch/pick_and_place_aruco.launch.py) :
  flag `-s` (server-only) retiré → Gazebo ouvre sa GUI graphique (`DISPLAY=:1` requis).

- [`mycobot_description/worlds/precision_benchmark.sdf`](mycobot_description/worlds/precision_benchmark.sdf) :
  - Marqueurs workspace (IDs 0-3) : cubes colorés → dalles 10×10 cm avec texture PBR
    ArUco `DICT_4X4_1000` (albedo_map PNG 240×240 px, bordure blanche imprimée).
  - Cube cible (ID 10) : corps rouge conservé + face supérieure avec texture ArUco ID 10.

- [`mycobot_gateway/pick_and_place_aruco_node.py`](mycobot_gateway/mycobot_gateway/pick_and_place_aruco_node.py) :
  - `HOME_ANGLES` : `[0,0,0,0,0,0]` → `[0,-0.8,1.4,-0.8,0,0]` rad — position stable
    au-dessus du workspace, élimine le tremblement sous gravité.
  - Ajout `_gripper_base_world()` : position de `gripper_base` en frame monde via FK
    complète + transform fixe (`joint6output_to_gripper_base: xyz=[0,-0.007,0.056]`).
  - `_do_grasp()` et SETTLING-carrying : `ee_pos + 0.02` → `gripper_base_world + 0.025`
    (cube suit le point de saisie réel, ne flotte plus au-dessus du bras).

- [`urdf/320_pi/mycobot_pro_320_pi_benchmark.urdf`](mycobot_description/urdf/320_pi/mycobot_pro_320_pi_benchmark.urdf) :
  `initial_value` pour joints 2/3/4 mis à `[-0.8, 1.4, -0.8]` — correspond à
  `HOME_ANGLES`, robot stable dès le spawn.

#### Ajouté

- `mycobot_description/worlds/textures/aruco_4x4_{0000..0003,0010}.png` — 5 PNG ArUco
  générés via OpenCV (`DICT_4X4_1000`, 200 px + bordure 20 px).
- `mycobot_description/materials/textures/` — même jeu de PNG (copie de référence).
- `CMakeLists.txt` : `materials/` ajouté à la liste `install(DIRECTORY ...)`.

#### Limitation connue

L'IK (`inverse_kinematics_position`) optimise uniquement la position de link6, pas
l'orientation de la pince. À la position de saisie, la pince pointe latéralement
(~5 cm en Y), pas verticalement vers le bas. Correction future : IK avec contrainte
d'orientation ou champ TCP configurable.

---

## [1.15.0-pre] - 2026-06-03 — branche `feature/pick-and-place`

### Pick-and-place ArUco — pipeline complet sim + robot réel

Orchestrateur unifié qui consomme `/aruco/object_pose` (fourni par
`gz_sim_localizer` en Gazebo ou `aruco_localizer_node` sur robot réel) et
exécute un cycle pick-place complet via IK numérique + `JointTrajectory`.

#### Ajouté

- [`mycobot_gateway/pick_and_place_aruco_node.py`](mycobot_gateway/mycobot_gateway/pick_and_place_aruco_node.py) —
  orchestrateur FSM à 9 états (INIT → WAIT_POSE → IK_PLAN → MOVING →
  SETTLING → GRASP → RELEASE → DONE). Paramètre `mode` :
  - **`sim`** : grasp émulé par `gz service set_pose` (téléportation Gazebo),
    l'objet suit l'EE via FK pendant le transport.
  - **`real`** : commandes gripper JSON sur `/to_robot` (no-op si pas de pince
    physique — câblé pour le futur).
  Motion via `/mycobot_controller/joint_trajectory` (ros2_control en sim,
  `trajectory_to_robot_bridge` sur robot réel) — interface identique.

- [`launch/pick_and_place_aruco.launch.py`](mycobot_gateway/launch/pick_and_place_aruco.launch.py) —
  pipeline complet Gazebo : `gz_sim` + `ros2_control` + `gz_sim_localizer` +
  `fk_ee_pose` + `pick_and_place_aruco` (mode sim). Réutilise le monde
  `precision_benchmark.sdf` (cube cible déjà présent).

- [`launch/pick_and_place_aruco_real.launch.py`](mycobot_gateway/launch/pick_and_place_aruco_real.launch.py) —
  pipeline robot réel : `bridge_tour` + `trajectory_to_robot_bridge` +
  `fk_ee_pose` + `aruco_localizer` + `pick_and_place_aruco` (mode real).

#### Architecture du pipeline (sim et réel)

```
[gz_sim_localizer]          [aruco_localizer]
 (GT Gazebo)                 (cam_0 + ArUco)
        ↓                          ↓
        └──────┬────────────────────┘
               ↓ /aruco/object_pose
    [pick_and_place_aruco_node]
               ↓ JointTrajectory
    [mycobot_controller]     [trajectory_to_robot_bridge]
     (ros2_control Gazebo)    (→ /to_robot → bridge_tour → Pi)
```

#### Commandes de lancement

```bash
# Simulation Gazebo
ros2 launch mycobot_gateway pick_and_place_aruco.launch.py

# Robot réel (prérequis : bridge Pi actif + marqueurs posés)
ros2 launch mycobot_gateway pick_and_place_aruco_real.launch.py

# Paramètres utiles
ros2 launch mycobot_gateway pick_and_place_aruco.launch.py \
    settle_time:=3.0 target_x:=0.25 target_y:=0.05 \
    place_x:=0.20 place_y:=-0.18
```

#### Corrigé

- `KeyError: 'angles'` dans l'état `MOVING` : l'index du plan était incrémenté
  dans `_advance_plan()` **avant** la transition, donc `MOVING` lisait le
  segment suivant (GRASP, sans clé `angles`). Fix : stocker le segment courant
  dans `self._current_seg` au moment de la transition et le lire depuis là.

#### État de validation

- Pipeline compilé et import vérifié ✅
- Validation end-to-end Gazebo : **validée le 3 juin 2026** ✅
  - Cycle complet `home → approach_pick → grasp_pos → GRASP → lift →
    approach_place → place_pos → RELEASE → retreat → home_end → DONE`
  - IK : 6 waypoints, erreur 0.0 mm pour chaque solution
  - Grasp sim : `gz service set_pose` opérationnel
- Validation robot réel : **à faire** (prérequis : imprimer marqueurs ArUco)

---

## [1.14.0-pre] - 2026-04-28 (soir) — branche `feature/calibration-cam`

### 🎯 Calibration intrinsèque mesurée — finding majeur sur le dataset DREAM

Calibration ChArUco des deux Arducams Pi (cam_0, cam_3) avec un nouvel outil `training/calibration/calibrate_camera.py`. **Les K mesurés divergent de ~14 % du `fx=fy=610` codé en dur dans le `_camera_settings.json` du dataset DREAM `real_cam0`.** C'est très probablement la cause majeure du gap de détection link4-6 observé depuis 1.11.0.

### Ajouté — `training/calibration/`

- [`calibrate_camera.py`](training/calibration/calibrate_camera.py) — calibrateur ChArUco unifié (UVC `--source v4l2` + Astra `--source astra` via OpenNI wrapper). Quality gating (markers / sharpness / coverage grid / diversité temporelle), rejet outliers per-view-error, **auto-save** quand `target_samples` atteint, fallback save-on-quit ≥ 12 vues, CLAHE optionnel pour capteurs bruités. Presets caméra auto-appliqués via `--name` (cam_* → arducam, astra* → astra_rgb).
- [`generate_board.py`](training/calibration/generate_board.py) — génère un PNG ChArUco à imprimer aux dimensions exactes (DPI configurable).
- [`probe_charuco.py`](training/calibration/probe_charuco.py) — probe single-frame (a servi à débusquer 2 régressions OpenCV 4.6 : `DetectorParameters()` et `CharucoBoard((sx,sy),…)` qui segfault sur access aux propriétés — fix par fallback legacy `_create()`).
- [`probe_astra.py`](training/calibration/probe_astra.py) — probe Astra 15 s, 4 modes (raw / CLAHE / swap-RB / swap-RB+CLAHE).

### Mesuré

| Caméra | Vues | RMS px | fx | fy | cx | cy |
|--------|------|--------|----|----|----|----|
| **cam_0** | 18 | **0.67** | 525.67 | 529.70 | 317.73 | 226.00 |
| **cam_3** | 21 | **0.68** | 496.31 | 494.14 | 313.37 | 248.01 |

### Comparaison avec dataset DREAM existant

| Param | Dataset (`_camera_settings.json`) | cam_0 mesuré | Écart |
|-------|-----------------------------------|--------------|-------|
| fx | 610 | 525.67 | **−13.8 %** |
| fy | 610 | 529.70 | **−13.2 %** |
| cx | 320 | 317.73 | −0.7 % |
| cy | 240 | 226.00 | **−5.8 %** |

**Implication** : les `projected_location` GT du dataset ont été calculées avec un `fx=610` qui ne correspond à aucune caméra physique. Pour un point 3D à distance D, l'erreur sur le pixel projeté est ~14 % et **croît avec la distance au centre image**. Cohérent avec les link4-6 (loin du centre quand le bras est étendu) à 3-36 % de détection en 1.12.0-pre. Le réseau a entraîné sur des GT erronés sur les distal — convergence impossible.

### Différé — calibration Astra

Tentatives infructueuses (cf. SESSION_RESUME.md) :
- 640×480 standard : 5-6 markers détectés sur 27 → `interpolateCornersCharuco` retourne 0
- 1280×720 RGB888 @30 fps : USB 2.0 saturé (663 Mbps > 480) → image corrompue
- 1280×720 GRAY8 @30 fps : grabber freeze après quelques secondes
- Chessboard pur (`findChessboardCorners` + `findChessboardCornersSB`) : 0 corners

À refaire en session dédiée avec board fixé au mur + Astra sur trépied. Custom HD grabber compilé localement dans `/tmp/oni_grabber_hd.cpp` (non commit).

### Prochaines actions

1. **🔴 Régénérer les GT** du dataset `real_cam0` avec K cam_0 mesurés (`cv2.projectPoints(..., K, dist)`).
2. **🔴 Ré-évaluer DREAM** sur dataset corrigé avec checkpoint mixed e50.
3. **🟡 Si gap subsiste** : retrain mixte v2 sur GT corrigé.

---

## [1.13.0-pre] - 2026-04-28 (après-midi) — branche `feature/calibration-cam`

### 🧪 DREAM — test cheap d'ajout de cam3 dans le mix (extrinsèques approximatives)

Hypothèse à valider : la 2ᵉ caméra réelle (`cam3`, vue latérale) — restée hors du mix v1 parce que ses extrinsèques n'étaient pas calibrées — pourrait débloquer les distal keypoints (link4–link6) en exposant le modèle à une vue où le foreshortening n'écrase pas le bras. Test "cheap" : on réutilise les extrinsèques approximatives existantes dans `convert_to_ndds.py` (sans calibration chessboard) et on retrain pour voir le signal.

### Ajouté

- `/tmp/dream_data/real_cam3` — 2000 frames NDDS générées via `convert_to_ndds.py --source real --cameras cam3` avec les extrinsèques approximatives (`xyz=(0, 0.5, 0.3)`, `rpy=(0, 0.2, -π/2)`) et fx=610 partagé avec cam0.
- `/tmp/dream_data/mixed_v2_cam03` — mix par symlinks : 2K cam0 ×3 + 2K cam3 ×3 + 6K synth subset = 18K total (même taille que `mixed_real_synth` v1 pour comparaison directe).
- `training/checkpoints_dream/vgg_mixed_v2_cam03/` — checkpoint après 25 epochs (2h35 sur RTX 4000 Ada). Train loss finale 0.000256, val loss 0.000356 (vs v1 e25 val=0.000334 — légèrement plus haut, cohérent avec annotations cam3 bruitées).

### Mesuré (3 évaluations sur le même checkpoint v2)

| Eval | v1 (`vgg_mixed_real_synth` e50) | **v2 (`vgg_mixed_v2_cam03` e25)** | Δ |
|------|----------------------------------|------------------------------------|---|
| cam0 strict (real_cam0 split=all) | 47.3 % det · 2.78 px med | **40.2 %** det · 2.77 px med | **-7.1 pts** ⚠️ |
| cam3 strict (real_cam3 split=all) | 25.1 % det · 237 px med ❌ | **35.1 %** det · **2.75 px** med (proximaux) | **+10 pts det**, erreur OVERALL ÷22 ✅ |
| synth val (synthetic split=val 1000f) | 91.9 % det · 2.72 px med | **93.1 %** det · 2.93 px med | +1.2 pts ✅ |

#### Détail per-keypoint v2 sur cam0

| Keypoint | v1 e50 | v2 e25 | Note |
|----------|--------|--------|------|
| base | 0 % | 0.8 % | non détecté |
| link1 / link2 | 100 % @ 2.78 | 100 % @ 2.76 | identique |
| link3 | 88.8 % @ 2.20 | 72 % @ 5.83 | **régression -16.8 pts** |
| link4 | 35.6 % @ 81 | **3.0 % @ 112** | **effondrement** |
| link5 | 3.8 % @ 7 | 5.0 % @ 254 | détection ↗, erreur ↗↗ |
| link6 | 3.0 % @ 62 | 0.6 % @ 293 | régression nette |

#### Détail per-keypoint v2 sur cam3

| Keypoint | baseline (v1 sur cam3) | v2 e25 |
|----------|------------------------|--------|
| base | 2.2 % @ 249 | 0.4 % @ 312 |
| link1 / link2 | 1.6–1.8 % @ 95 | **100 % @ 2.75** ✅ |
| link3 | 20.4 % @ 167 | **41.2 % @ 5.68** ✅ |
| link4 | 48.6 % @ 210 | 0.8 % @ 235 |
| link5 | 50 % @ 240 | 2.6 % @ 243 |
| link6 | 51 % @ 330 | 0.6 % @ 291 |

Logs : `/tmp/eval_v2_cam0.log`, `/tmp/eval_v2_cam3.log`, `/tmp/eval_v2_synth.log`, `/tmp/eval_cam3_baseline.log` (eval croisée du v1 sur cam3, point de référence).

### Verdict

- ✅ **Le modèle PEUT apprendre cam3** : link1 et link2 passent de 1.6 % à 100 % détection avec une médiane 2.75 px (équivalent cam0). La preuve que les images cam3 contiennent l'info utile pour le pipeline DREAM.
- ✅ **Le synth ne souffre pas** (+1.2 pts) — le doublement de la diversité réelle n'a pas écrasé les features synthétiques.
- ⚠️ **Mais cam0 régresse de 7 pts** sur les distal (link3 -16.8, link4 -32.6, link5/link6 effondrés). Le modèle a appris du bruit dans les annotations cam3 et ce bruit s'est propagé sur les distal partout.
- 🟰 **Bilan net** : on échange perf cam0 contre perf cam3 sans gain global. Le test cheap a délivré son signal : **les extrinsèques cam3 approximatives sont effectivement load-bearing**.

### Décision pour la prochaine session

**Calibrer cam3 proprement** (chessboard OpenCV pour intrinsèques + extrinsèques mesurées physiquement ou par PnP sur le checkpoint v1) **avant le retrain v3**. Sinon on plafonnera autour de 35–40 % per-cam avec des trade-offs cam0↔cam3 systématiques.

Plan v3 (post-calibration) :

1. Calibration chessboard cam0 + cam3 (5 min/cam, OpenCV).
2. Mesure ou PnP des extrinsèques cam3 par rapport à la base du robot.
3. Refactor `convert_to_ndds.py` : `REAL_CAMERA_INTRINSICS` devient par-cam (dict `{cam0: K0, cam3: K3}`), update `REAL_CAMERA_TRANSFORMS["cam3"]` avec les valeurs mesurées.
4. Régénérer `real_cam0_v3` + `real_cam3_v3` avec les bonnes annotations.
5. Build `mixed_v3` : même structure (2K cam0 ×3 + 2K cam3 ×3 + 6K synth = 18K).
6. Retrain 50 epochs (au lieu de 25 — la val loss n'avait pas plateauté).
7. Cible : ≥ 50 % cam0 + ≥ 50 % cam3 simultanément.

### Inchangé

- Aucune modification de code dans `mycobot_gateway` ni `mycobot_description`. Pipeline pick-and-place, sorting, téléop : intacts.
- Le checkpoint `vgg_mixed_real_synth` (v1 e50, baseline 47.3 % cam0) reste celui à utiliser pour toute inférence en attendant v3.

---

## [1.12.0-pre] - 2026-04-28 — branche `feature/calibration-cam`

### 🧪 DREAM — évaluation finale du modèle mixte sur tous les splits

Reprise de l'évaluation après installation des dépendances (`pandas` ajouté à `venv_dream`). Trois passes sur `vgg_mixed_real_synth/best_network.pth` (= e50) couvrent désormais **(a) réel strict, (b) synthétique strict, (c) réel relaxed**, ce qui ferme le diagnostic ouvert depuis 1.11.0.

### Mesuré (3 évaluations, 28/04/2026)

| Eval | Dataset | Split | Frames | Det rate | OVERALL méd. | link6 det% / méd. |
|------|---------|-------|--------|----------|--------------|--------------------|
| (a) strict | `real_cam0` | all | 500/2000 | **47.3 %** | 2.78 px | 3.0 % / 61.6 px |
| (b) strict | `synthetic` | val | 1000/4000 | **91.9 %** | 2.72 px | 73.2 % / 18.59 px |
| (c) relaxed (peak=0.001) | `real_cam0` | all | 500/2000 | **48.0 %** | 2.78 px | 8.6 % / 170.7 px |

Logs bruts : `/tmp/eval_a_real_strict.log`, `/tmp/eval_b_synth_val.log`, `/tmp/eval_c_real_relaxed.log`.

### Verdict

- **Le mix-training a fonctionné comme attendu** : gain massif sur réel (+21 pts vs synth-only `vgg_weighted_50k_e50` à 26 %) au prix d'une régression contrôlée sur synth (-6.4 pts vs synth-only à 98.3 %). Le modèle n'a *pas* oublié le synth.
- **Le relaxed thresholding ne débloque rien** : +0.7 pt de détection sur réel, mais base passe à 28 % avec une médiane d'erreur de **328 px** (largeur image = 640) et link6 à 170 px. Les peaks à conf < 0.01 sont du bruit, pas des bonnes prédictions masquées. Hypothèse définitivement réfutée.
- **Bottleneck identifié** : les *distal keypoints* (link4–link6) restent l'obstacle sur réel. Sur synth val, link6 est déjà à 73.2 % seulement (vs 100 % pour base/link1/link2) — le modèle peine sur les keypoints éloignés du repère même sur du synth, et sur réel cette difficulté s'effondre à 3 %.
- Conclusion = ce qui était prescrit en 1.11.0 §"Prochaine session" : **enrichir le dataset réel avec des poses bras-étendu** pour exposer le modèle à plus de configurations distal.

### Comparaison avec le baseline synth-only (`vgg_weighted_50k_e50`)

| Métrique | synth-only e50 | **mixte e50** | Δ |
|----------|----------------|---------------|---|
| Détection synth val | 98.3 % | 91.9 % | -6.4 pts |
| Détection réel all | 26.0 % | **47.3 %** | **+21.3 pts** |
| link6 médiane réel | n/d (5.6 % det) | 61.6 px | gain net en détection mais erreur élevée |

### Ajouté

- `pandas` dans `venv_dream` (utilisé par `evaluate_dream.py` pour exporter les résultats par-keypoint).

### Pas changé

- Aucune modification de code ni de checkpoints. La doc `docs/TELEOP_SIM_TESTING.md`, le pipeline pick-and-place, le pipeline de téléop : intacts.

### Prochaines actions (priorité)

1. **🔴 Capturer 5–10 K poses réelles supplémentaires** biaisées vers bras-étendu (cf. CHANGELOG 1.11.0 §"Prochaine session" pour le plan détaillé). Adapter `training/capture_real.py` pour favoriser `|j2| < 30°` + `j3 ∈ [60°, 110°]` (configurations où link4-6 sont visibles et bien séparés).
2. **🔴 Retrain mixte v2** sur le dataset enrichi (~30 K frames, 50 epochs natif DREAM).
3. **🟡 Cible** : détection ≥ 70 % tous keypoints sur réel, link6 médiane ≤ 10 px — seuil minimum pour passer au pose-driven pick-and-place sur robot réel.
4. **🟢 Optionnel** : tester l'inférence DREAM en sim Gazebo via `ros2 launch mycobot_gateway pick_and_place.launch.py` (le checkpoint mixte y sera meilleur que le synth-only pour les link4-6, à confirmer).

---

## [1.11.0] - 2026-04-23 (soir)

### 🎯 Pose estimation — diagnostic complet + option 1 épuisée

Session dédiée à débloquer la **pose estimation DREAM** (bloqué ~26 % détection réel depuis mi-avril). Verdict : le modèle `vgg_mixed_real_synth` résout proximal (link1/2/3 à 100 %) mais **n'a pas appris les distal keypoints** (link4/5/6 <= 36 % détection) sur les images réelles. Plus d'entraînement sur la même data (option 1) raffine le proximal mais **ne déplace pas la détection globale** (47.3 % → 47.3 %). Reste à faire : collecter plus de données réelles diverses (option 2).

### Ajouté — Tooling DREAM

- [`training/dream/evaluate_dream_relaxed.py`](training/dream/evaluate_dream_relaxed.py) — wrapper de `evaluate_dream.py` qui monkey-patch les seuils de peak detection sans toucher la lib vendored `/tmp/DREAM/`. CLI : `--peak-thresh` (défaut 0.001 vs lib 0.01) et `--next-best-score` (défaut 0.05 vs lib 0.25).
- Backup du checkpoint pré-resume : `training/checkpoints_dream/vgg_mixed_real_synth/best_network.e25.{pth,yaml}`.

### Ajouté — Claude Code project structure

Structure complète pour que les sessions Claude aient le contexte projet dès le démarrage :

- [`CLAUDE.md`](CLAUDE.md) à la racine — project overview, 3 envs Python, branch map, POC scope (digital twin · AI physics · VLA · pose estimation)
- [`.claude/settings.json`](.claude/settings.json) — permissions partagées projet-wide
- [`.claude/rules/`](.claude/rules/) (5) — `python-environments` · `ros2-conventions` · `real-robot-safety` · `git-branching` · `documentation`
- [`.claude/commands/`](.claude/commands/) (5) — `launch-sim` · `launch-teleop` · `real-robot-preflight` · `train-dream` · `collect-synthetic`
- [`.claude/skills/`](.claude/skills/) (6) — `teleop-troubleshoot` · `dream-workflow` · `gazebo-setup` · `real-robot-session` · `isaac-sim-integration` · `lerobot-dataset`
- [`.claude/agents/`](.claude/agents/) (6) — `ros2-debugger` · `dream-trainer` · `teleop-tuner` · `urdf-surgeon` · `digital-twin-engineer` · `vla-integrator`
- [`.claude/hooks/validate-ros2-build.sh`](.claude/hooks/validate-ros2-build.sh) — inactif par défaut (à câbler dans settings si désiré)

La skill `isaac-sim-integration` contient la roadmap 5-phases pour Isaac Sim (USD conversion → ROS2 bridge → synth data DREAM → Isaac Lab parallel envs → real-robot validation). **Aucune migration démarrée** — uniquement la planification. Gazebo reste sur `main`.

### Mesuré

| Checkpoint | Real det | link6 (det / med px) |
|------------|----------|-----------------------|
| `vgg_weighted_50k_e50` (synth-only) | 12.8 % | 5.6 % / 395 |
| `vgg_mixed_real_synth` e25 | 47.3 % | 1.2 % / 263 |
| **`vgg_mixed_real_synth` e50 (best)** | **47.3 %** | **3.0 % / 62** |

### Validé

- Hypothèse "confidence threshold trop strict" réfutée : relaxer `peak_thresh` de 0.01 à 0.001 débloque 48 % de détection sur link5 mais la médiane d'erreur explose de 2.97 px à 176 px → les peaks low-conf sont du bruit, pas des bonnes prédictions masquées.
- Hypothèse "unlearned" confirmée par visualisation (`/tmp/dream_eval_viz_mixed/montage_eval.png`) : bras entièrement visible + GT bien placée + prédictions distal hors bras.

### Prochaine session (24/04/2026)

1. Choisir (a) nouveau dataset `real_cam0_v2` ou (b) append in-place
2. Adapter `training/capture_real.py` pour biaiser vers poses bras-étendu
3. Capturer 5-10 K nouvelles poses (FK safety obligatoire)
4. Retrain mixte v2 (~30 K frames, 50 épochs)
5. Cible : détection ≥ 70 % tous keypoints, link6 médiane ≤ 10 px avant pick-and-place

---

## [2.2.0] - 2026-04-23

### 🎨 Dashboard ABMI + boutons dynamiques

Refonte complète de la GUI [`teleop/teleop_dashboard.py`](teleop/teleop_dashboard.py) sur la charte **ABMI** (navy `#1B1A3E` + pink `#E6417A`) avec logo intégré. Trois onglets, KPI cards, caméra opérateur inline, comparaison sim ↔ réel côte à côte et ActionButton dynamiques avec feedback visuel.

### Ajouté

- **3-tab UI** (ttkbootstrap Notebook) — 🏠 Home · 📊 Analytics · 🎛️ Tuning
- **5 KPI cards** (`KpiCard` widget) sur Home : Execution mode, Command rate, SIM avg RMS, REAL avg RMS, Signal health — chacune avec accent coloré contextuel (vert / jaune / rose selon les seuils)
- **Badge de mode auto** en haut à droite : SIM / REAL / BOTH / OFFLINE, détecté par fraîcheur des topics `/joint_states` et `/from_robot` (fenêtre 2 s)
- **Caméra opérateur intégrée** — `mycobot_teleop.py` advertize `/teleop/camera/image` (JPEG compressée à 320 px de large, q=60, ~10 Hz via monkey-patch de `cap.read`) · le dashboard l'affiche dans le panneau gauche de Home. Plus besoin de fenêtre OpenCV séparée.
- **Comparaison SIM ↔ REAL** : bar chart RMS par joint (bleu/rose) sur Home · paires miroir de plots joint angles & tracking error sur Analytics
- **Hand position en cm** (au lieu de m) pour lecture directe
- **ActionButton dynamiques** (5 sur Home, 1 sur Tuning, 3 presets) :
  - Tooltip au survol (Toplevel navy) décrivant l'action + ses effets
  - Feedback visuel : label swap `⟳ …` → `✓` / `✗` pendant ~1,4 s
  - Désactivation in-flight pour absorber les double clicks
  - Toast horodaté dans la status bar Home (`✓ Send robot home · 14:23:05`)
- **Presets de gains** — 🐢 Safe start (0.6/0.6/0.6/0.3) · ⚙️ Nominal (1.2/1.2/1.6/0.25) · ⚡ Reactive (1.6/1.6/2.0/0.15). Le preset actif reste highlighted en SUCCESS solide.
- **Polling passif** de `get_angles` (0.3 s) pour remonter les angles réels quand `/joint_states` n'est pas là
- [`teleop/assets/abmi_logo.png`](teleop/assets/) — logo chargé automatiquement

### Modifié

- [`docs/TELEOP_DASHBOARD.md`](docs/TELEOP_DASHBOARD.md) — **réécrit** pour l'UI 3-tabs, sections par onglet, tableau topics in/out, troubleshooting mis à jour
- [`docs/TELEOPERATION.md`](docs/TELEOPERATION.md) — section dashboard regénérée + topic `/teleop/camera/image` ajouté dans le listing des publications de Stage 4
- [`README.md`](README.md) — ligne dashboard dans le tableau outils, commentaire T4 rafraîchi

### Non changé

- Protocole de téléopération · filtres (Kalman + EMA + slew 1°/frame) · mapping main → joints · bridge_tour / `trajectory_to_robot_bridge`
- Gains validés le 22/04/2026 sur robot physique : 1.2 / 1.2 / 1.6 / 0.25 (le preset ⚙️ Nominal)

---

## [2.1.0] - 2026-04-22 (soir)

### ✅ Premier test sur robot physique validé

Session de validation end-to-end sur le **MyCobot 320 Pi physique** (IP `10.10.0.221`). Le pipeline complet Astra → Wilor → rosbridge → JTC topic → trajectory_to_robot_bridge → bridge_tour → Pi → pymycobot est fonctionnel avec une latence main→bras de ~150–250 ms, imperceptible visuellement. Mouvements coordonnés, pas d'oscillation ni saturation sur les gains initiaux 0.6/0.6/0.6.

### Ajouté — Documentation

- `docs/TELEOP_ARCHITECTURE_VIZ.md` — visuel détaillé du pipeline complet (9 étapes, types, conversions d'unités, latences mesurées, exemples chiffrés). Répond au besoin de comprendre exactement comment la détection se traduit en mouvement.
- `docs/REAL_ROBOT_TEST_PROCEDURE.md` étendu :
  - Protocole de calibration sécurisé validé (gains 0.6/0.6/0.6, tfs 0.3, speed 25, montée progressive)
  - Conditions de Ctrl+C immédiat
  - Tableau de résultats du premier test
  - Points à creuser pour les prochaines sessions

### Ajouté — Infrastructure test réel

- `scripts/real_robot_preflight.sh` — check pré-vol 5 étapes avec exit codes distincts.
- `mycobot_gateway/gripper_to_robot_bridge.py` — bridge prêt pour gripper physique (non câblé : robot actuel sans pince).
- Flag `--no-gripper` dans `mycobot_teleop.py`.

### Corrigé

- IP par défaut Pi dans les docs : `10.10.0.225` → `10.10.0.223`.
- `bridge_tour` accepte `pi_ip` et `pi_port` comme paramètres ROS2.

### Validé — Session 22/04/2026 (soir)

| Check | Résultat |
|-------|----------|
| ping Pi + TCP 5005 | ✅ |
| bridge_tour TCP connect + ping/pong | ✅ |
| `get_angles`, `home`, `send_angles [45,0,…]` | ✅ |
| Téléop main complète (Wilor → bras physique) | ✅ |

### Points non bloquants

- `bridge_tour` receive_loop : ne log pas `📥 Reçu de Pi` (non bloquant pour téléop)
- Axe J6 (doorknob) : mapping `j6 = yaw * roll_gain` à valider visuellement sur réel

---

## [2.0.0] - 2026-04-22

Version majeure : **téléopération par la main** opérationnelle en simulation Gazebo, avec dashboard live de tuning + rapport de performance Excel.

### Ajouté — Téléopération

**Pipeline de téléopération** (hand-tracking → MyCobot) :
- `teleop/mycobot_teleop.py` — script principal Wilor + Orbbec Astra → joints via rosbridge. Arguments CLI exhaustifs (gains par axe, inversion, fps, time_from_start, camera backend).
- `teleop/orbbec_capture.py` — wrapper shared-memory pour Astra S via `oni_grabber` binaire OpenNI2. Auto-spawn, watchdog, survie aux Ctrl+C (start_new_session).
- `mycobot_gateway/trajectory_to_robot_bridge.py` — nœud ROS2 qui convertit `JointTrajectory` (rad) → JSON `send_angles` (deg) pour le `bridge_tour` / robot réel, avec rate-limit 15 Hz et deadband 1°.
- `mycobot_gateway/launch/mycobot_teleop.launch.py` — orchestration complète (Gazebo + controllers + rosbridge + bridge_tour + trajectory bridge) avec target `sim`/`real`/`both`.

**Dashboard de tuning** (`teleop/teleop_dashboard.py`) :
- GUI ttkbootstrap theme "darkly" connectée à rosbridge.
- 4 sliders live : x/y/z gain + `time_from_start`, appliqués via `/teleop/gains`.
- Bouton **⟲ Recalibrate hand origin** qui reset l'initial_pose de Wilor via `/teleop/recalibrate`.
- 3 plots matplotlib temps-réel (fenêtre 10 s) : Wilor XYZ / commandé vs actual / tracking error par joint avec ligne 5° cible.
- Tableau stats par joint : RMS, max, jitter avec flags colorés `✓ OK / △ JITTERY / ⚠ UNSTABLE`.
- Indicateur connexion rosbridge + compteurs de messages par topic.

**Performance analyzer** (`teleop/performance_analyzer.py`) :
- Générateur de rapport Excel multi-onglets avec verdict `READY / CAUTIOUS / NOT READY`.
- Mode `--guided` : protocole scripté 7 phases (idle, up/down, left/right, forward/back, combined, gripper, rest) sur 64 s.
- Mode `--duration N` : enregistrement passif libre.
- Onglets : Summary (verdict coloré), Per-joint tracking (+ bar chart), Scenarios, Signal health, raw_hand/raw_cmd/raw_actual.

**Pipeline de filtres porté du R5A / LeRobot** :
- Stage 1 (dans `HandTracker`) : jump clamp 2 m/s + Kalman XYZ (dt=1/30, q=r=5e-3).
- Stage 2 (sur les joints) : EMA α=0.20 + slew rate limiter 1 °/frame (= 30 °/s @ 30 Hz).
- Stage 3 (sur le gripper) : deadband 3° + EMA α=0.25 + slew 4 °/frame.

**Mapping main → joints** :
- Position delta-based (rel=(0,0,0) → tous joints 0°) :
  - Y → J1 base yaw, Z → J2 shoulder, X → J3 elbow
- Orientation (Euler ZYX) :
  - pitch → J4 + J5 (split 50/50, EE pointe comme la paume)
  - yaw → J6 (doorknob twist autour axe optique)
- `BASE_SCALE_DEG_PER_M` = 150 (tuné itérativement depuis 600 → 300 → 200 → 150).

**Gripper en Gazebo** :
- 4 joints revolute commandés explicitement (plus de `<mimic>`) — contournement du manque de support DART pour les contraintes mimic + limitations URDF pour les 4-bar linkages.
- `gripper_position_controller` (`JointGroupPositionController`) pilote les 4 joints simultanément via un `Float64MultiArray` avec signes mirrors `[servo_left, servo_right, tip_left, tip_right] = [-0.7, +0.7, +0.7, -0.7]` fermé.

**Robustesse** :
- Wrapper `try/except` sur `pose_computer.compute_relative_pose` pour éviter que le capture thread daemon meure silencieusement sur une exception Wilor.
- Watchdog `oni_grabber` qui respawn automatiquement si les frames s'arrêtent > 2 s.
- Bridge `/clock` Gazebo → ROS2 ajouté au launch (sans lui, le JTC dérive avec des deltas temporels erronés).
- Auto-resume du tracker au démarrage (sinon `tracking_paused=True` par défaut).

### Ajouté — Documentation téléopération

- `docs/TELEOPERATION.md` — pipeline complet, workflow 5 terminaux, filtres, mapping, limitations, historique des 25 commits.
- `docs/TELEOP_DASHBOARD.md` — manuel utilisateur du dashboard avec ascii art de l'UI, guide de tuning step-by-step, troubleshooting.
- `docs/TELEOP_TUNING.md` — référence exhaustive des paramètres (constantes module, flags CLI, controller.yaml) + troubleshooting complet.

### Ajouté — URDF / simulation

- Bloc `<ros2_control>` dans `mycobot_pro_320_pi_gazebo.urdf` avec 10 joints commandés (6 arm + 4 gripper).
- Plugin `gz_ros2_control/GazeboSimROS2ControlPlugin` lié au `controller.yaml`.
- `mycobot_description/config/controller.yaml` — 3 controllers : `joint_state_broadcaster`, `mycobot_controller` (JTC), `gripper_position_controller` avec PID par joint.

### Corrigé

- Bug `rclpy` dans env conda (Python 3.10 vs ROS2 Jazzy 3.12) → `--use-rosbridge` obligatoire documenté.
- IP Pi exposée en paramètre ROS de `bridge_tour` (`pi_ip`, `pi_port`) au lieu de hardcoded 10.10.0.218.

### Limitations connues

- Cinématique 4-barres du `pro_adaptive_gripper` non reproduisible en Gazebo (DART ne supporte pas les contraintes mimic, URDF pas de closed-loops). Contournement : commande explicite des 4 joints. Impact cosmétique uniquement — sur le robot réel, pymycobot gère le mécanisme mécaniquement.
- Axe J6 (doorknob) : mapping actuel `j6 = yaw`, à valider visuellement via le log RPY ajouté dans T3.

---

## [1.10.0] - 2026-04-23

### Ajouté
- **Pick-and-place multi-objets par couleur** (branche `feature/pick-and-place-sorting`)
  - Monde Gazebo `worlds/pick_and_place_sorting.sdf` :
    table 1.0×0.6 m, 4 objets à trier (cube rouge, cube bleu, cylindre vert, boîte
    jaune) côté +X, 4 bacs de réception colorés à parois côté −X, tous dans
    l'enveloppe d'atteinte ~0.32 m du MyCobot 320.
  - `color_object_detector` : segmentation HSV sur la caméra top-down, rétro-projection
    pinhole vers le repère robot, publie `/sorting/detections` (`color,x,y;…`),
    `/sorting/detector_status`, `/sorting/debug_image`.
  - `sorting_orchestrator` : machine à états qui boucle sur les détections,
    plan IK par objet, séquence approche/grasp/lift/place/retreat. Le « grasp »
    est émulé via le service Gazebo `/world/<world>/set_pose` (téléport du modèle
    sur l'EE pendant le portage, dépose dans le bac à la couleur correspondante).
  - Launch `pick_and_place_sorting.launch.py` : Gazebo + spawn + bridges (joints
    + 4 caméras) + détecteur (T+6 s) + orchestrateur (T+10 s).
- **Visuels caméra réalistes** dans le URDF Gazebo : les 4 caméras embarquent
  désormais un corps gris foncé + objectif noir cylindrique + LED rouge,
  au lieu de cubes 3 cm colorés qui ressemblaient aux objets à trier.

### Corrigé
- **`color_object_detector` : paramètre boolisé par YAML 1.1** —
  les valeurs `'y'` / `'x'` étaient coercées en `True` par rclpy (YAML 1.1
  truthy). Renommé en `image_u_to_world_axis_name` / `image_v_to_world_axis_name`
  avec valeurs `'world_y'` / `'world_x'`.
- **Axe Y de la caméra top-down inversé** : ajout de `flip_u: True` dans le
  launch ; les positions détectées correspondent maintenant aux positions SDF
  (vérifié rouge à −0.12, bleu à +0.12).

---

## [1.9.0] - 2026-04-21

### Documentation
- Réécriture complète de `SESSION_RESUME.md` (nettoyage du contenu fusionné corrompu)
- Mise à jour de tous les fichiers README et docs pour refléter l'état actuel

---

## [1.8.0] - 2026-04-15

### Ajouté
- **Gripper adaptatif** : Intégration du `pro_adaptive_gripper` d'Elephant Robotics dans le URDF Gazebo
  - 7 maillages DAE (gripper_base, left1/2/3, right1/2/3)
  - Joints fixés (pas de support `mimic` dans Gazebo Harmonic)
  - Mesh `link6_2022.dae` pour compatibilité avec les maillages du gripper
- **Vérification physique** : Limites articulaires corrigées selon l'URDF officiel elephantrobotics
  - J2 : ±159.9° → ±134.6°
  - J3, J4 : ±159.9° → ±145.0°
- **Anti-collision** : Rejet par cinématique directe dans le collecteur synthétique
  - Table clearance (z < 2cm)
  - Base column proximity check
  - Elbow height validation
  - Extreme fold-back rejection (|j2+j3| > 3.8 rad)
- **Pipeline d'automatisation** : `scripts/train_pipeline.sh` (merge → NDDS → training)
- **Script de merge** : `training/dream/merge_and_convert.py` pour combiner datasets réels+synthétiques
- **Monitoring** : `scripts/monitor_collection.sh` pour suivre la collecte en temps réel
- **Monde Gazebo v2** : `worlds/randomized_v2.sdf` — 6 lumières, 12 objets clutter, 3 murs
- **Collecteur v2** : `synthetic_data_collector_v2.py` — anti-collision FK, domain randomization avancée
- **Launch v3** : `synthetic_data_v3.launch.py` — collecte avec monde randomized_v2

### Corrigé
- **Stale install** : Suppression du répertoire `install/` orphelin dans `src/mycobot_R6A/`
- **Shebang Python** : `#!/usr/bin/python3` pour éviter conda Python 3.13
- **GZ_SIM_RESOURCE_PATH** : Ajout dans les launch files pour résoudre les meshes

---

## [1.7.0] - 2026-04-16

### Ajouté
- **DREAM fine-tuning expérimental** : `training/dream/finetune_real.py`
  - v1 (σ=4) : 0% détection — bug sigma mismatch avec DREAM natif
  - v2 (σ=2) : 0% détection — belief maps effondrées (MSE sur grille quasi-vide)
- **Dataset mixte** : `/tmp/dream_data/mixed_real_synth/` (18K frames — 10K réel ×5 + 8K synth)
- **Training mixte natif** : DREAM `train_network.py` sur dataset 18K, epoch 1 val=0.000474
- **Documentation ARCHITECTURE.md** : réécriture complète

---

## [1.6.0] - 2026-04-15

### Ajouté
- **DREAM VGG 50K** : training sur 50K frames synthétiques
  - Synthétique : 98.3% détection, 3.15px médiane
  - Réel (sim-to-real) : 13.2% détection, 172px médiane
- **Pick-and-place Gazebo** : `pick_and_place_node.py` + `pick_and_place.launch.py` (Step C)
- **DREAM inference node** : `dream_inference_node.py` — nœud ROS2 temps réel (YAML, venv, API)
- **Analyse adéquation** : conversion px→mm→degrés documentée

---

## [1.5.0] - 2026-04-03

### Ajouté
- **Module DREAM** : `training/dream/` — keypoint-based pose estimation (NVlabs DREAM 1.3.0)
  - `mycobot_fk.py` — Forward Kinematics + projection caméra (7 keypoints, paramètres DH)
  - `convert_to_ndds.py` — conversion datasets → format NDDS
  - `train_dream.py` / `train_dream_augmented.py` — wrappers d'entraînement
  - `evaluate_dream.py` — évaluation par keypoint (filtre sentinel -999.99)
  - `infer_dream.py` — inférence single-image + PnP
  - `visualize_ndds.py` — vérification visuelle des annotations
  - `manip_configs/mycobot320.yaml` — configuration 7 keypoints
- **Résultats training DREAM** :
  - ResNet-H : tué à epoch 10 (BatchNorm instable)
  - VGG-base : 25 époques, val=0.000438, 96.1% détection synth, 3.1px médiane
  - VGG-aug : 25 époques, val=0.000667, 96.6% détection synth, 3.1px médiane
- **Sim-to-real baseline** : ~26% détection réel (vs 97% synth) — domain gap identifié

### Corrigé
- Fix `evaluate_dream.py` : filtre coords < -900 (sentinel DREAM -999.99)

---

## [1.4.0] - 2026-04-02

### Ajouté
- **Capture réelle** : `training/capture_real.py`
  - 2000 poses × 2 caméras Pi = 4000 images réelles
  - FK safety : protection table, câbles, limites articulaires
  - 0 collisions sur 2000 poses
- **Diagnostic signal visuel** :
  - Corrélation pose↔pixel = 0.004 (quasi-nulle)
  - Robot = 15.4% (cam0) / 5.7% (cam3) des pixels
  - Dérive d'éclairage pendant capture (luminosité 140→82→143)
- **Dataset réel** : `datasets/real_dataset/` (4000 images, via Git LFS)

### Corrigé
- Gestion robuste des erreurs lors de la sauvegarde d'images

---

## [1.3.0] - 2026-04-01

### Ajouté
- **Camera server Pi** : `scripts/pi_camera_server.py` — serveur TCP pour 2 caméras Arducam USB
  - TCP:5006, streaming JPEG, nommage cam0/cam3
- **Prévisualisation caméras** : `training/preview_cameras.py`

---

## [1.2.0] - 2026-03-31

### Ajouté
- **Pipeline training v2** : `training/train.py` — multi-view ResNet50
  - Résultat synthétique : **12.97° MAE** (4 caméras)
  - ResNet18 single-view : 22.6° MAE
  - ResNet50 single-view : 16.5° MAE
- **Dataset synthétique** : `datasets/synthetic_dataset/` (5000 poses × 4 vues = 20K images, Git LFS)
- **Vérification dataset** : script montage + histogrammes + stats
- **Domain Randomization** : éclairage variable, materials aléatoires
- **Monde Gazebo v1** : `worlds/randomized.sdf` avec table et fond simple
- **PerImageNormalize** : normalisation par image pour les données réelles
- `training/dataset.py` — MyCobotDataset, MyCobotMultiViewDataset

---

## [1.1.0] - 2026-03-31

### Ajouté
- **Simulation Gazebo Harmonic** : intégration `ros_gz_sim` + bridge
  - URDF Gazebo compatible (`mycobot_pro_320_pi_gazebo.urdf`) avec inertials et plugins
  - 4 caméras simulées (front, right, left, top) à 640×480
  - Joint controllers Gazebo (`gz-sim-joint-position-controller`)
- **Collecteur données synthétiques v1** : `synthetic_data_collector.py`
  - Poses aléatoires → capture image + angles → format labels.csv
  - Collecte 5000 poses (20K images total, 4 caméras)
- **Launch files Gazebo** : `gazebo_sim.launch.py`, `synthetic_data.launch.py`

---

## [1.0.0] - 2026-03-26

### Ajouté
- **Architecture distribuée** Tour ↔ Raspberry Pi via TCP/IP
- **Bridge TCP** : `bridge_tour.py` (ROS2) ↔ `bridge_pi_simple.py` (Pi standalone)
  - Communication JSON bidirectionnelle sur TCP:5005
  - Auto-reconnexion Pi
- **Modes de contrôle** :
  - `simple_gui.py` : Interface graphique Tkinter (angles, coords, gripper, LED)
  - `slider_control.py` : Sliders RViz + Joint State Publisher
  - `teleop_keyboard.py` : Contrôle clavier WASD+ZX
  - `robot_commander.py` : CLI interactif
  - `joint_sync.py` : Synchronisation robot réel → RViz
- **URDF MyCobot 320 Pi** : modèle RViz + config RViz prête à l'emploi
- **Réseau** : PC Tour (10.10.0.115) ↔ Raspberry Pi (10.10.0.225)
- **Documentation** : README, SESSION_RESUME, guides de déploiement

### Validé
- Communication TCP ping/pong
- Contrôle LED (RGB)
- Lecture/écriture angles joints
- Mouvements go_home, go_zero
- Gripper open/close
- Synchronisation RViz temps réel

---

## [0.1.0] - 2026-03-26

### Initial
- Initialisation du dépôt
- Structure packages ROS2 (`mycobot_gateway`, `mycobot_description`)
- Configuration réseau Tour (10.10.0.115) / Pi (10.10.0.225)
