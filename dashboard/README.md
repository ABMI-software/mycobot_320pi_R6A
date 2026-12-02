# MyCobot Dashboard

Interface web centrale pour piloter le MyCobot 320 et regrouper les vues du projet.
Angular 21, connectée à ROS2 par le WebSocket de **rosbridge** (bibliothèque `roslib`).

```
Navigateur (PC, tablette) ──WebSocket :9090──> rosbridge (tour) ──/to_robot──> bridge_tour ──TCP──> Pi ──> bras
                          <────────────────────────────────────/from_robot──── « OK: ... » / « ERROR: ... »
```

## Démarrer sans robot

```bash
npm install          # si erreur « edgesOut » (bug de npm 10.9) : npx npm@11 install
npm run mock:ros     # terminal 1 : faux rosbridge qui imite la Pi
npm start            # terminal 2 : http://localhost:4200
npm test             # tests unitaires (Vitest)
```

Node 20.19+ ou 22.12+ requis.

Le faux rosbridge imite aussi la scène Gazebo de `sim_scene_control` (`/real_table/*`). Si le port
9090 est déjà pris, le lancer sur un autre port et l'indiquer à l'interface :
`MOCK_ROS_PORT=9091 npm run mock:ros` (PowerShell : `$env:MOCK_ROS_PORT=9091; npm run mock:ros`),
puis `http://localhost:4200/?ros=ws://localhost:9091`.

## Organisation du code

```
src/app/
  core/
    ros/                     Connexion à ROS, sans rien de spécifique au robot
      ros-client.ts            Contrat RosClient (publish, subscribe, callService, status)
      roslib-ros-client.ts     Implémentation réelle : une seule connexion, reconnexion auto
      provide-ros.ts           Enregistrement dans l'injection de dépendances + URL rosbridge
      testing/fake-ros-client.ts   Faux RosClient pour les tests
    robot/                   Ce qui est propre au MyCobot
      robot.config.ts          Topics, butées articulaires, vitesse
      robot.service.ts         Commandes (sendAngles, sendCoords, goHome, goZero, powerOn, setServos, readAngles, readCoords) : seul endroit qui écrit du JSON pour la Pi
    sim-scene/               Scène Gazebo « cube et bac rouges » (nœud sim_scene_control)
      sim-scene.config.ts      Topic d'état, services Trigger, délais, commande de lancement
      sim-scene.service.ts     État de la scène, journal, randomize / pick (fourni par la vue)
  views/
    views.ts                 REGISTRE DES VUES : menu, routes et accueil sont générés ici
    home/                    Accueil (une carte par vue)
    servos/                  Servos du bras : fixer (ON) / relâcher (OFF), liaison avec la Pi (remplace scripts/servos_gui.py)
    joint-control/           Pilotage du bras : onglet angles des 6 axes, onglet position de l'outil (X Y Z RX RY RZ)
    sim-scene/               Scène Gazebo : randomiser le cube et le bac, lancer la prise (remplace sim_scene_panel.py)
  shared/                  Composants réutilisables : icon (SVG), status-pill, toaster (notifications)
  app.*                    Coque : barre latérale, barre du haut, bandeau hors ligne, notifications
tools/mock-rosbridge.mjs     Faux rosbridge pour le développement
```

## Ajouter une vue

1. `npx ng generate component views/ma-vue`
2. Ajouter une entrée dans `src/app/views/views.ts` :

   ```ts
   {
     path: 'ma-vue',
     title: 'Ma vue',
     icon: 'gauge', // nom d'icône de shared/icon/icon.ts
     description: 'Une phrase pour la carte de l’accueil.',
     loadComponent: () => import('./ma-vue/ma-vue').then((m) => m.MaVue),
   },
   ```

Le menu, la route `#/ma-vue` et la carte de l'accueil apparaissent automatiquement.
`npm test` vérifie que chaque vue déclarée se charge.

## Règles communes

- **Une vue n'utilise jamais `roslib` directement.** Elle passe par `RobotService` (commandes robot),
  par un service de domaine comme `SimSceneService`, ou par `RosClient` (autres topics et services,
  par exemple `/joint_states` ou une caméra).
- **Une nouvelle commande robot** : ajouter son type dans `RobotCommand`, puis une méthode publique
  dans `RobotService`, avec sa validation et son test dans `robot.service.spec.ts`.
- **Valider avant d'envoyer.** Une commande invalide lève une erreur et n'est jamais publiée.
  La vue affiche le message d'erreur.
- **Pas de commande différée.** Hors connexion, `publish` lève `RosNotConnectedError` au lieu de
  mettre le message en file d'attente, et les boutons de commande sont désactivés.
- **État dans des signals**, composants en `ChangeDetectionStrategy.OnPush`. L'application tourne
  sans Zone.js : seuls les composants dont un signal a changé sont redessinés, même avec des
  topics à haute fréquence.
- **Style** : identité ABMI reprise de `teleop/teleop_dashboard.py` (palette, logo, couleurs
  des axes). Tout le système de design est dans `src/styles.scss` :
  - Couleurs, ombres, rayons, durées : uniquement les variables (`--surface`, `--accent`, `--ok`,
    `--danger`, `--joint-1` à `--joint-6`…), jamais de valeur en dur dans un composant.
  - En-tête de vue : `<header class="page-head">` avec `.eyebrow`, `h1` et `.lead`.
  - Bloc de contenu : `<section class="card">` + `.card-head` / `.card-title` / `.card-body`.
  - Boutons : `.btn` + `.btn-primary` (action principale, verte), `.btn-danger` (action qui lâche
    le bras, toujours après confirmation), `.btn-secondary`, `.btn-ghost` ou `.btn-icon` ;
    `.is-loading` fait tourner l'icône pendant une requête. Étiquettes : `.tag` (+ `.tag-ok`,
    `.tag-info`, `.tag-warn`, `.tag-danger`, `.tag-accent`). Erreurs : `.alert`. Journal horodaté : `.log`.
  - Curseurs : stylés globalement ; poser `--range-color`, `--z` et `--v` sur un parent pour la
    couleur et le remplissage de la piste (voir la vue de pilotage).
  - Icônes : `<app-icon name="…" />` (SVG, `shared/icon/icon.ts`), pas d'emoji : leur rendu
    change d'un système à l'autre.
  - Polices Inter et JetBrains Mono embarquées dans le build : l'interface ne charge rien
    depuis Internet.
  - Un axe garde partout la même couleur (`--joint-N`), y compris sur les futures courbes.
- **Retours du robot** : `RobotService.feedback$` (flux) et `feedbackLog` (journal). La coque
  affiche déjà chaque réponse de la Pi en notification : une vue n'a rien à faire pour ça.
- **Tests** : chaque vue a un `.spec.ts` qui injecte `FakeRosClient`.

## Tester avec le vrai backend (sur la tour)

**Étape A : sans robot, vérifier ce que l'interface publie.** Ne pas lancer `bridge_tour`.

```bash
ros2 launch rosbridge_server rosbridge_websocket_launch.xml
ros2 topic echo /to_robot std_msgs/msg/String          # autre terminal
```

1. Ouvrir l'interface (voir ci-dessous) : le badge doit indiquer « Connecté à rosbridge ».
2. Pilotage du bras, onglet « Angles des axes » → régler J1 sur 10 → « Envoyer les angles ».
   `topic echo` doit afficher `data: '{"action":"send_angles","angles":[10,0,0,0,0,0],"speed":20}'`.
3. Simuler une réponse de la Pi ; elle doit s'afficher en bas de l'interface :
   `ros2 topic pub --once /from_robot std_msgs/msg/String "{data: 'OK: test'}"`
4. Onglet « Position de l'outil » → « Lire la position actuelle » : `topic echo` affiche
   `{"action":"get_coords"}`. Simuler la réponse pour remplir les champs :
   `ros2 topic pub --once /from_robot std_msgs/msg/String "{data: 'COORDS: [153.2, -64.1, 251.0, -179.9, 0.3, -90.0]'}"`.
   Modifier Z → « Envoyer la position » : `topic echo` affiche
   `{"action":"send_coords","coords":[...],"speed":20,"mode":1}` (`mode` 1 = linéaire, 0 = angulaire).
5. Servos du bras : à l'ouverture, `topic echo` affiche `{"action":"get_angles"}` ; sans réponse, la
   Pi est « muette » et la vue réessaie toutes les 5 s. Simuler la réponse
   (`"{data: 'ANGLES: [0.0, 8.0, -127.0, 40.0, 0.0, 0.0]'}"`) : ON et OFF s'activent. ON publie
   `{"action":"power_on"}` ; OFF ouvre une confirmation, puis publie `{"action":"power_off"}`.
   L'état affiché ne change qu'à l'accusé : `"{data: 'OK: moteurs allumés'}"` ou `'OK: moteurs relâchés'`.

**Étape B : avec le robot.** Lancer `scripts/real_robot_preflight.sh`, puis `bridge_tour` comme
d'habitude. Garder l'arrêt d'urgence physique à portée de main et rester à vitesse 20.
Avant tout envoi, cliquer sur **« Lire la pose actuelle »** : au démarrage les curseurs sont à 0°, pas
à la position du bras. Ensuite, ne modifier qu'un axe de quelques degrés. Le bas de l'interface doit afficher
`OK: angles envoyés [...]`.

**« Position home » et « Tout à 0° » font bouger le bras dès le clic**, sans passer par « Envoyer ».
Tout à 0° met le bras à la verticale (J3 passe de −127° à 0° depuis home) : vérifier l'espace au-dessus.

En position cartésienne, l'envoi reste bloqué tant que la position n'a pas été lue. Ne déplacer qu'un
axe de quelques millimètres, puis **relire la position** : `send_coords` répond `OK` même quand le bras
manque sa cible (247,8 mm d'erreur mesurés le 20/08/2026, blocage de cardan près de RY = −80°, voir
`CLAUDE.md` § « Commande cartésienne »).

**Servos du bras : OFF relâche tous les servos, le bras tombe sous son poids.** Le tenir avant de
confirmer, comme avec `scripts/servos_gui.py`. La Pi ne renvoie pas l'état des servos : la vue affiche
le dernier ordre accusé, « État inconnu » tant qu'aucun ordre n'a été donné depuis son ouverture.

**Scène Gazebo, sans robot.** Sur la tour :

```bash
ros2 launch rosbridge_server rosbridge_websocket_launch.xml
ros2 launch mycobot_gateway real_table.launch.py demo:=false panel:=false   # autre terminal
```

`demo:=false` évite une prise automatique au lancement, `panel:=false` le panneau Tkinter en double.
La vue passe à « Prête » dès le premier état de `sim_scene_control` (publié chaque seconde).
« Randomiser cube + bac », puis « Lancer la prise » ; après une prise, il faut randomiser à nouveau.
Sans état pendant 10 s, la vue repasse « Hors ligne » et affiche la commande de lancement.

## Ouvrir l'interface sur la tour ou une tablette

- Développement : `npm run start:lan` sur la tour, puis `http://<IP-tour>:4200` depuis la tablette.
- Version construite : `npm run build`, puis servir le dossier avec n'importe quel serveur statique :
  `python3 -m http.server 8080 -d dist/mycobot-dashboard/browser` → `http://<IP-tour>:8080`.

L'interface se connecte à rosbridge sur **la machine qui la sert**, port 9090.
Pour forcer une autre adresse : `http://localhost:4200/?ros=ws://10.10.0.115:9090`.

## Points ouverts

- **Robot réel** : le pilotage en angle (`send_angles`) a été testé sur le bras le 20/11 et
  fonctionne. `send_coords`, `go_home` et `go_zero` restent à confirmer.
- **Pas de bouton d'arrêt d'urgence, volontairement.** Côté Pi, l'action `emergency_stop` appelle
  `release_all_servos()` : les moteurs sont relâchés et le bras tombe. Proposition : ajouter côté
  Pi une action `stop` qui appelle `mc.stop()` (arrêt du mouvement, position maintenue), puis
  l'exposer dans la barre du haut.
- **Butées articulaires et limites cartésiennes** (`robot.config.ts`) : valeurs de la documentation
  Elephant Robotics et de pymycobot, absentes du dépôt. À confirmer sur le robot.
- **Actions de la Pi non exposées, volontairement** : `emergency_stop` et la commande texte `stop`
  relâchent les moteurs, le bras tombe. `power_off`, qui fait la même chose, n'est proposé que dans
  « Servos du bras », derrière une confirmation. Pince et pro gripper : aucune pince n'est montée.
- **Scène Gazebo** : seule la scène `real_table` (cube et bac rouges) a son écran. Le panneau du
  tri (`tri_scene_panel.py`) lance des programmes sur la tour : il faudrait d'abord un nœud ROS qui
  le fasse. Les étapes de la prise jouées par le faux rosbridge sont inventées.
