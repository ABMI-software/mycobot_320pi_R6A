# Protocole — campagne KPI LOT 2.1 (100 cycles de pick-and-place réel)

*Rédigé le 03/12/2026 avant toute mesure. Les critères de sortie ci-dessous sont
fixés **maintenant** ; ils ne se recalent pas sur le résultat. Méthode :
[`.claude/skills/campagne-mesure`](../.claude/skills/campagne-mesure/SKILL.md),
modèle : [`PROTOCOLE_REEL.md`](PROTOCOLE_REEL.md).*

Statut : **projet, à valider par le pilote R5A** — trois points sont marqués
« à trancher » (§ 2).

---

## 1. Ce que la campagne doit établir

Le Gantt R5A (tâches 106-107, 09/12/2026 → 05/01/2027) fixe :

> Tests pick-and-place environnement contrôlé — 100 cycles, 5 objets différents,
> 3 positions cibles. Mesure taux de succès, temps de cycle, MTBF.
> Validation KPI LOT 2.1 : **> 85 % succès** et **> 90 % détection**.

**Système mesuré** : le pipeline de tri réel tel qu'il tourne aujourd'hui —
yolo26 (objets et bacs) → extrinsèques ArUco → IK différentielle → `pick_fsm`
→ bridge TCP → bras, lancé par `scripts/lancer_pick_dashboard_final.py`.

**Ce que la campagne ne mesure pas** : DREAM. La cible de préhension ne vient
pas de DREAM ([`ARTICLE_DREAM.md`](ARTICLE_DREAM.md) § « DREAM n'a pas fermé la
boucle ») ; DREAM peut être affiché et enregistré, ses chiffres sont rapportés à
part et ne comptent pas dans le KPI de succès.

---

## 2. Définitions — à valider avant le premier cycle

### Cycle

Un cycle = **une pièce**, de l'ordre « démarrer » à la pièce immobile dans un
bac (ou à l'abandon). Une scène de 4 pièces fait 4 cycles.

### Succès d'un cycle

Les trois conditions, toutes requises :

1. la pièce finit **dans le bac de sa classe**, immobile, constatée par
   l'opérateur et par une photo de la caméra arducam après le cycle ;
2. la prise a été **confirmée par `get_pro_gripper_status`** (un statut inconnu
   n'est pas une confirmation) ;
3. **aucune intervention humaine** pendant le cycle (pas de pièce replacée, pas
   de relance du bridge, pas de clic de reprise).

Tout le reste est un échec, avec sa cause (§ 5). **Un blocage du bridge, une
perte de caméra ou un timeout est un échec du système**, pas un essai invalide.

### Détection (KPI > 90 %) — **à trancher**

Le Gantt ne dit pas de quelle détection il s'agit. Proposition :

| | Définition | Pourquoi |
|---|---|---|
| **D1 — retenue comme KPI** | Fraction des cycles où yolo26 détecte la pièce **et la bonne classe** sur l'arducam avant la saisie, à la confiance du service (`yolo26_service.py`) | C'est la détection dont dépend la saisie |
| D2 — rapportée, hors KPI | Détection DREAM (≥ 4/7 keypoints) sur les images du cycle, par caméra | Le modèle réel ne tient que sur ses 2 caméras d'entraînement ; le dire avec le chiffre |

### Seuil de succès — **à trancher**

Sur 100 cycles, l'incertitude n'est pas négligeable (intervalle de Wilson à 95 %) :

| Succès observés | Intervalle à 95 % | « > 85 % » tenu ? |
|---|---|---|
| 85/100 | [76,7 ; 90,7] % | non démontré |
| 88/100 | [80,2 ; 93,0] % | estimation oui, démonstration non |
| 90/100 | [82,6 ; 94,5] % | estimation oui, démonstration non |
| **92/100** | **[85,0 ; 95,9] %** | **démontré** (borne basse ≥ 85 %) |

- **Option A** — KPI tenu si **≥ 86/100**, intervalle publié à côté.
- **Option B (recommandée)** — KPI **démontré** si **≥ 92/100** ; entre 86 et
  91, « estimé au-dessus, non démontré ».

Même règle pour la détection D1 : > 90 % démontré à partir de **95/100**
(borne basse 88,8 %, non suffisant) — en pratique, D1 se juge sur
l'**estimation** avec intervalle publié.

### Objets et positions — **à trancher**

Le Gantt demande 5 objets et 3 positions. Proposition sur le banc actuel :

- **5 objets** : les 4 pièces peintes du tri (cylindre vert, pavé jaune, cube
  bleu, cube rouge) + la balle (validée en saisie le 15/09) ;
- **3 positions de dépôt de pièce** sur la planche, marquées au feutre, toutes à
  **≤ 350 mm** de la base (allonge utile ≈ 390 mm, au-delà le trieur largue à
  côté) : P1 proche (~200 mm), P2 milieu (~280 mm), P3 loin (~340 mm), azimuts
  différents ;
- **bacs** à moins de 400 mm de la base, positions fixées pour toute la campagne.

5 objets × 3 positions = 15 configurations × **7 cycles = 105 cycles**, en ordre
tiré au sort (graine notée dans `run.yaml`). Les 5 de plus couvrent un essai
invalide sans déséquilibrer le plan.

---

## 3. Prérequis (bloquants)

| # | Prérequis | Vérification |
|---|---|---|
| 1 | Pi trouvée par TCP, pas par ping | `timeout 3 bash -c 'echo > /dev/tcp/$MYCOBOT_PI/5005'` |
| 2 | `scripts/gripper_bridge.py` sur la Pi, **un seul client** | `pgrep -af bridge_tour` vide sur le PC après le preflight |
| 3 | Preflight passé | `bash scripts/real_robot_preflight.sh $MYCOBOT_PI` |
| 4 | Fichiers locaux présents | `bash scripts/etat_session.sh` : `tool_offset.json`, extrinsèques, `cam_2.{npz,meta.json}` |
| 5 | **Extrinsèques recalibrées le jour même** contre `planche_actuelle.yaml` | leave-one-out arducam ≤ 3 mm, sans `--force` ; jamais « Relever la planche » |
| 6 | Code figé | commit noté, `git status` propre sur les fichiers du tri ; **aucune modification de code pendant la campagne** |
| 7 | Cœurs E pour les calculs lourds, garde thermique active | `scripts/garde_thermique.sh` |

Le bridge actuel peut se figer (mono-client, sans timeout). C'est le sujet de
la mission en cours ([`../ONBOARDING.md`](../ONBOARDING.md)). **Deux choix
possibles, à décider avant de commencer** : lancer la campagne sur le bridge
actuel (les blocages comptent comme échecs et le disent), ou attendre le bridge
fiabilisé et le **figer** pour toute la campagne. Ne jamais changer de bridge en
cours de campagne.

---

## 4. Étapes

### Étape 0 — Préparation de la séance

- **Objectif** : un banc identique d'une séance à l'autre.
- **Actions** : prérequis § 3 ; recalibration (prérequis 5) ; photo de la planche
  avec bacs et marques P1-P3 ; démarrage du journal :
  `.venv/bin/python scripts/essai_reel_csv.py --journal <archive>/journal_<date>`.
- **Consigner** : `run.yaml` (§ 6), leave-one-out de la calibration.
- **Critère de sortie** : calibration acceptée sans `--force`.
- **Ne pas faire** : réutiliser l'extrinsèque de la veille « parce qu'elle
  marchait ».

### Étape 1 — Séance pilote (5 cycles, hors comptage)

- **Objectif** : vérifier que l'enregistrement produit bien toutes les colonnes.
- **Actions** : 5 cycles sur 5 configurations différentes ; après le tri,
  `scripts/essai_reel_csv.py <session> --journal … --essai 0`.
- **Critère de sortie** : `essai.csv`, `yolo.csv`, `run.yaml` complets ; feuille
  opérateur remplie pour les 5 cycles.
- **Ne pas faire** : compter ces 5 cycles dans le KPI, quel qu'en soit le
  résultat.

### Étape 2 — Campagne (105 cycles)

- **Objectif** : mesurer succès, détection D1, temps de cycle, MTBF.
- **Actions** :
  ```bash
  conda deactivate
  MYCOBOT_PI=<adresse vérifiée> /usr/bin/python3 scripts/lancer_pick_dashboard_final.py --svpro-dream
  ```
  Configurations dans l'ordre tiré au sort. Une scène = 1 à 4 pièces placées aux
  positions demandées ; noter chaque cycle sur la feuille opérateur **avant** le
  suivant. Exporter les CSV après chaque scène (`--essai k`).
- **Consigner** (par cycle) : n°, date-heure, objet, position, bac attendu, bac
  atteint, statut pince, D1 (oui/non, classe, confiance), durée, intervention
  (oui/non, laquelle), cause d'échec, photo.
- **Critère de sortie** : 105 cycles valides, ou arrêt sur règle § 5.
- **Ne pas faire** :
  - **écarter un échec après coup** (« hors portée », « mauvaise disposition ») :
    un échec se classe, il ne se retire pas ;
  - corriger le code ou un paramètre entre deux cycles ;
  - rejouer un cycle échoué pour « voir s'il passe ».

### Étape 3 — Analyse

- **Objectif** : chiffres publiables, bruts d'abord.
- **Actions** : bloc 1 — tableau brut des 105 cycles ; bloc 2 — taux de succès
  et D1 avec intervalle de Wilson 95 %, par objet et par position (n = 21 par
  objet, 35 par position : intervalles larges, le dire) ; temps de cycle médian
  et p90 ; MTBF (§ 5) ; répartition des causes d'échec.
- **Critère de sortie** : relecture par l'agent `metrologue` avant toute mise à
  jour du Gantt, du README ou de CLAUDE.md.
- **Ne pas faire** : publier un taux sans n ni intervalle.

---

## 5. Échecs, essais invalides, arrêt

**Causes d'échec** (une par cycle, la première dans la chaîne) : détection
absente · mauvaise classe · position estimée fausse (pince à côté) · prise non
confirmée · pièce lâchée en transport · dépôt hors bac · blocage bridge /
communication · caméra perdue · IK sans solution · autre (décrire).

**Essai invalide** (rejoué en entier, compté à part) : seulement une faute de
protocole — pièce posée hors de sa marque, bac déplacé, mauvaise pièce placée,
coupure secteur. La liste est fermée.

**MTBF** : nombre moyen de cycles entre deux **interventions humaines**
nécessaires (relance du bridge, pièce replacée, reprise du dashboard).
0 intervention sur n cycles se rapporte comme « MTBF > n/3 cycles (95 %) », pas
comme infini.

**Arrêt de séance** : bras en butée ou en collision, comportement imprévu,
température > 95 °C. Tenir le bras avant tout `stop`. Un arrêt de sécurité est
un échec du cycle en cours.

---

## 6. Traçabilité

Un dossier par séance, **hors du dépôt** (`results/` est refusé par le hook) :
`~/campagne_kpi_lot21/<date>_seance<k>/`.

`run.yaml` minimum : commit + branche + `git status`, version de
`gripper_bridge.py` sur la Pi (md5), modèle yolo26 (chemin + date), extrinsèques
et `tool_offset.json` (chemin + date + md5), leave-one-out du jour, adresse de la
Pi, opérateur, éclairage, graine du tirage, liste des configurations jouées.

Plus : CSV de `essai_reel_csv.py`, feuille opérateur (CSV), photos post-cycle,
journal de température.

---

## 7. Ce que le résultat permettra de dire

- Succès et D1 du **pipeline YOLO + ArUco** sur **un banc, une planche, des
  objets connus, 3 positions** — pas sur une scène quelconque.
- Rien sur DREAM, ni sur une caméra déplacée sans recalibration, ni hors de la
  zone ≤ 350 mm.
- Le résultat de cette campagne **remplace** les chiffres de démonstration
  actuels (tri 4/4, « 3 essais sur 5 ») partout où ils sont cités.
