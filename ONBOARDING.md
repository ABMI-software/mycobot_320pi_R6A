# Arrivée sur le projet R5A — mission « bridge PC ↔ Pi »

*Guide d'arrivée pour une mission d'un mois (décembre 2026). À lire le premier
jour, avant d'ouvrir le code.*

---

## 1. Le projet en cinq minutes

Un bras **MyCobot 320 Pi** (Elephant Robotics, 6 axes, pince adaptative Pro)
sert de plateforme de recherche : simulation Gazebo, estimation de pose par
vision (DREAM), tri d'objets guidé par caméra, téléopération à la main.

Le système tourne sur deux machines :

```
 PC Tour (Ubuntu 24.04, ROS2 Jazzy)                 Raspberry Pi (dans le socle du bras)
 ┌──────────────────────────────┐   TCP 5005    ┌───────────────────────────────┐
 │ dashboards, vision, tri, IK  │ ────────────▶ │ scripts/gripper_bridge.py      │
 │ mycobot_gateway/bridge_tour  │ ◀──────────── │   └─ pymycobot ─ série ─ bras  │
 └──────────────────────────────┘  JSON + '\n'  └───────────────────────────────┘
```

Tout ordre moteur passe par cette liaison TCP. C'est elle que tu vas fiabiliser.

Lectures, dans cet ordre :
1. [`CONTRIBUTING.md`](CONTRIBUTING.md) — les règles du dépôt (elles font foi).
2. [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) — la topologie complète.
3. [`CLAUDE.md`](CLAUDE.md), sections « Safety — real robot » et « Commande
   cartésienne » : l'historique des pannes du banc. Le reste (DREAM, Gazebo)
   est hors de ta mission.

---

## 2. Pourquoi cette mission

La liaison PC ↔ Pi est le maillon qui fait perdre le plus de temps au banc.
Constats relevés dans le code et dans les séances :

| Constat | Où | Conséquence observée |
|---|---|---|
| Serveur **mono-client** : `listen(1)`, une seule connexion servie | `scripts/gripper_bridge.py:105` | Un client resté ouvert (typiquement un `bridge_tour` laissé par le preflight) **fige le bridge** : la connexion TCP d'un nouveau client est acceptée par le noyau, puis plus rien ne répond. |
| `settimeout(None)` sur le socket client | `scripts/gripper_bridge.py:138` | Un client mort sans FIN (câble, Wi-Fi, PC suspendu) n'est jamais détecté. |
| Traitement **séquentiel bloquant** : chaque commande s'exécute avant de lire la suivante | `handle_connection()` | Le 01/12/2026, un flux de téléop à 15 Hz a dépassé le débit du bridge : **106 Ko en file** dans le socket, le bras rejouait des poses vieilles de plusieurs minutes. Corrigé côté PC par un « un ordre à la fois » (`one_in_flight` dans `bridge_tour.py`), pas côté Pi. |
| **Adresse de la Pi non fixe** (.218, .219, .223, .224 vus entre août et octobre) | DHCP | À chaque séance on cherche l'adresse à la main. Un `ping` ne prouve rien : une autre machine répond sur l'ancienne adresse sans servir le bridge. |
| **Protocole non spécifié** : JSON ou texte brut, une ligne par message, une réponse par ligne | `process_command()` | Une trentaine d'actions (`send_angles`, `get_angles`, `pro_gripper_*`, `emergency_stop`…) connues seulement en lisant le code. Plusieurs clients PC (`bridge_tour.py`, `gripper_tcp_client.py`, `pick_fsm.py`…) les réimplémentent chacun. |

---

## 3. Livrables attendus

Du plus sûr au plus ambitieux. Les deux premiers sont le minimum de la mission.

1. **Spécification du protocole** (`docs/BRIDGE_PROTOCOL.md`) : format des
   trames, liste des actions, réponses, codes d'erreur, contraintes de cadence
   (≥ 1,5 s entre deux ordres pince, imposé par Elephant). Établie à partir du
   code **et** de captures Wireshark de vraies séances (`tcp.port == 5005`).
2. **Faux robot + tests** : un serveur qui parle le protocole sans bras (ou le
   vrai bridge avec un `MyCobot` simulé), et des tests sous `tests/` qui
   rejouent des séquences : client qui disparaît, deux clients, rafale de
   commandes, trame coupée en deux `recv`. On doit pouvoir valider le bridge
   sans toucher au bras.
3. **Gestion de session robuste** côté Pi : timeout et heartbeat, détection
   d'un client mort, politique claire quand un second client arrive (reprise
   de la main ou refus explicite — **jamais** un silence). Le bridge ne doit
   plus pouvoir rester figé.
4. **Découverte de la Pi** (broadcast UDP ou mDNS) : le PC trouve le bridge
   tout seul et exporte `MYCOBOT_PI`.

À chaque livrable : une entrée dans [`CHANGELOG.md`](CHANGELOG.md), et pour
tout ce qui touche au bridge, **un essai sur le vrai bras décrit dans la PR**.

### Planning indicatif

| Semaine | Objectif |
|---|---|
| S1 | Poste, environnements, première séance sur le bras **accompagnée**, captures Wireshark |
| S2 | Spécification du protocole, faux robot, premiers tests |
| S3 | Robustesse des sessions, découverte de la Pi |
| S4 | Validation sur le bras, documentation, passation |

### Hors périmètre

DREAM, l'article, Gazebo, l'IK, les campagnes de précision ISO 9283. Si un
sujet t'y emmène, en parler d'abord à l'encadrant.

---

## 4. Le poste de travail

### Trois environnements Python — ne jamais les mélanger

| Environnement | Activation | Usage |
|---|---|---|
| Python système + ROS2 | `conda deactivate && source /opt/ros/jazzy/setup.bash` | tout ce qui est `ros2`, `colcon`, `rclpy` |
| conda `hand-teleop` | `conda activate hand-teleop` | téléopération (hors mission) |
| `venv_dream` | `source ~/ros_jazzy/venv_dream/bin/activate` | DREAM (hors mission) |

**Avant toute commande ROS2 : `conda deactivate`.** Le Python 3.13 de conda
masque le 3.12 de ROS2 et les imports échouent sans message clair.

Le bridge de la Pi est du **Python pur** (sockets, `threading`, `pymycobot`) :
pas besoin de ROS2 pour la plus grande partie de la mission.

### Construire et sourcer

```bash
conda deactivate
cd ~/ros_jazzy
colcon build --base-paths src --packages-select mycobot_gateway --symlink-install
source install/setup.bash
```

Toujours depuis `~/ros_jazzy`, jamais depuis `src/`.

### Une seule fois par clone

```bash
bash scripts/installer_hooks.sh   # active le hook pre-commit
bash scripts/etat_session.sh      # où en est la copie, fichiers locaux manquants
```

Le hook bloque : secrets, IP du banc (`10.10.0.x`) ou chemin `/home/<user>/`
**ajoutés** dans le code, message de commit hors format `type(scope): résumé`.
L'adresse de la Pi se lit dans `os.environ['MYCOBOT_PI']`.

### Accès à distance

Le PC Tour est joignable par Tailscale + SSH ; lancer les tâches longues dans
`tmux`. Demander l'accès à l'encadrant. La Pi : `ssh er@$MYCOBOT_PI`.

---

## 5. Repères pour un développeur C# / C++

| Tu connais | Ici |
|---|---|
| `Socket.Accept()` bloquant + thread par client | `socket.accept()` + `threading.Thread`, ou `selectors` / `asyncio` |
| `async/await` | `asyncio` (même modèle), utilisable côté Pi |
| `lock` / mutex | `threading.Lock()` — le GIL **ne protège pas** des séquences lire-modifier-écrire |
| `ReceiveTimeout` | `sock.settimeout(s)` → lève `socket.timeout` |
| NUnit / xUnit | `pytest` (`tests/conftest.py` existe déjà) |
| `System.Text.Json` | module `json` |
| Service Windows | unité `systemd` sur la Pi |

Conventions : 4 espaces, f-strings, `pathlib.Path`, pas de commentaires qui
répètent le code (seulement le *pourquoi*), pas de code défensif pour des états
impossibles — on valide aux frontières (et une trame TCP **est** une frontière).

---

## 6. Travailler sur le vrai bras

Le bras peut blesser une main et casser la pince. Ton habilitation électrique
ne couvre pas ce rituel :

1. **Trouver la Pi par un aller-retour TCP, pas par un ping** :
   `timeout 3 bash -c 'echo > /dev/tcp/$MYCOBOT_PI/5005'`.
2. `bash scripts/real_robot_preflight.sh $MYCOBOT_PI` (cinq contrôles). Ensuite,
   **arrêter le `bridge_tour` qu'il laisse parfois tourner** :
   `pgrep -af bridge_tour`, puis `kill <PID>` (pas de `pkill -f`). Son
   avertissement « No pong » est une fausse alerte.
3. Sur la Pi, c'est **`scripts/gripper_bridge.py`** qui doit tourner, pas
   `bridge_pi_simple.py` (qui ignore `get_pro_gripper_status`).
4. **Tenir le bras** avant tout ordre qui relâche les servos (`stop`,
   `power_off`, coupure) : il tombe instantanément.
5. `Ctrl+C` **n'arrête pas** les servos : le bras garde la dernière pose
   commandée. Arrêt d'urgence = bouton de relâchement du dashboard, ou
   débrancher l'alimentation de la Pi.
6. J6 est limité à ±90° par le bridge pour protéger le câble de la pince : ne
   pas retirer ce garde-fou.
7. Ne jamais commander en `send_coords` (échoue en silence près d'un blocage
   de cardan) ; utiliser `send_angles`.

**Les premières séances se font accompagné.** Un remplacement du bridge sur la
Pi se fait en gardant l'ancien sous la main pour revenir en arrière.

Caméra ou périphérique USB qui s'ouvre sans jamais livrer de données, avec des
erreurs noyau `-71` : c'est le câble ou le port, pas le logiciel.

---

## 7. Git

- Branche de travail : **`feature/bridge-robustesse`**, créée depuis `main`.
- Commits : `feat(bridge): …`, `fix(bridge): …`, `docs(bridge): …`,
  `test(bridge): …`. Aucune ligne d'attribution.
- Jamais de commit sur `main`, jamais de `--force` sur une branche partagée,
  pas de `--no-verify` sans raison écrite dans le message.
- PR via `gh pr create` avec `## Summary` et `## Test plan`, ce dernier
  décrivant l'essai sur le bras.
- Ne jamais committer : `results/`, `*.bak*`, `scripts/tool_offset.json`, les
  extrinsèques `training/calibration/*_extrinsic_*.yaml`.

---

## 8. Contacts

Les stages de Nanterre sont terminés : l'encadrant du projet est le seul
interlocuteur au quotidien. L'historique des séances est dans
[`SESSION_RESUME.md`](SESSION_RESUME.md) (entrées datées, la plus récente en
haut).

Un assistant Claude Code est configuré pour ce dépôt (`.claude/`) : il connaît
ces règles et peut servir de premier niveau de réponse.
