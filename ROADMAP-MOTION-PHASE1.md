# 🏭 Roadmap détaillée : phase 1, bouger comme un robot industriel

Détail de la phase 1 de [ROADMAP-MOTION.md](ROADMAP-MOTION.md) : les
étapes dans l'ordre, l'architecture logicielle, les fichiers touchés et
les tests. Une ligne par étape : cochez-la ou supprimez-la dans le commit
qui la réalise.

Le but de la phase : le bras fait des mouvements articulaires synchronisés
(MoveJ) et des lignes droites de l'outil (MoveL), sous limites de
vitesse, d'accélération et de jerk, sans à-coups, et il peut enchaîner
deux mouvements sans s'arrêter (blending). Effort total estimé : 2 à 3
semaines à temps partiel.

## 📍 Ce qui existe et ce qui gêne

| Code | Ce qu'il fait | Ce qui gêne pour la phase 1 |
|------|---------------|------------------------------|
| [Joints.hpp](include/RobotIK/Robot/Joints.hpp) `JointLimits` | Position, vitesse, effort, lus dans l'URDF par `RobotRuntime` | Pas d'accélération ni de jerk. L'URDF ne les donne pas. |
| [Joints.cpp](src/RobotIK/Robot/Joints.cpp) `JointSet::control` | En mode `Position`, la référence va vers la cible à `speed_ratio` × vitesse max, puis un PD | Ce limiteur déforme un profil déjà calculé : la référence est en retard sur le profil. Le PD n'a pas de vitesse anticipée (feedforward) : l'erreur de suivi grandit avec la vitesse. |
| [TrajectoryPlayer.cpp](src/RobotIK/Robot/TrajectoryPlayer.cpp) | Profil quintique, articulations synchronisées par la durée, ligne droite avec IK à chaque pas | Pas de limite d'accélération ni de jerk. En MoveL, l'IK tourne dans la boucle : le temps de calcul varie, et un échec arrive en plein mouvement, robot lancé. La durée d'une ligne droite ignore la vitesse des articulations. |
| [MotionSkills.cpp](src/RobotIK/Autonomy/Skills/MotionSkills.cpp) `MoveTCPSkill`, `MoveJointsSkill` | `moveTo` de la posture finale | Pas de trajectoire : rien à vérifier, aucun profil. |
| [PickPlaceSkills.cpp](demos/PickAndPlace/src/PickPlaceSkills.cpp) `ApproachSkill` | Construit un `MoveTCPSkill` | La descente sur le cube n'est pas droite. |

## 🧭 Principes de l'architecture

1. **Planifier avant de bouger.** Un mouvement est calculé en entier avant
   le premier pas : la géométrie, l'IK de chaque échantillon d'une ligne
   droite, la loi horaire. Un échec arrive robot à l'arrêt, avec sa
   raison. La boucle de commande lit seulement une table : pas d'IK, pas
   d'allocation, temps constant.
2. **Le chemin et la loi horaire sont deux choses séparées.** Le chemin dit
   où passe le robot, comme une fonction d'un paramètre `s` de 0 à 1. La
   loi horaire dit à quelle vitesse `s` avance. Les phases 4 (TOPP-RA) et
   5 (nouvelle cible en cours de mouvement) changent seulement la loi
   horaire.
3. **Une donnée simple pour le résultat.** Un mouvement planifié est une
   structure (`Motion`) que l'on peut copier, tracer, tester et exporter
   (phase 7 : programme d'une marque). Les calculs sont des fonctions
   libres, comme la règle du projet le demande pour les données.
4. **Ruckig dès le début, caché derrière notre API.** La loi horaire
   vient de Ruckig (MIT, version communautaire) : profil en double S sous
   vitesse, accélération et jerk, départ depuis n'importe quel état. Seul
   `src/RobotIK/Robot/Motion/Ruckig/` inclut Ruckig, comme Kairos pour le
   planificateur. Les en-têtes publics ne le nomment pas : ils parlent de
   `Motion`, `MotionLimits` et de l'interface privée `TimeLaw`. On pourra
   le remplacer ou s'en passer (`QuinticLaw` reste en secours).
5. **La commande articulaire suit le profil.** Un nouveau mode de
   `JointSet` reçoit position et vitesse de référence à chaque pas, sans
   limiteur, avec la vitesse en anticipation dans le PD.
6. **Les couches restent les mêmes.** Tout le calcul est dans `Robot/`
   (sous les skills), les skills dans `Autonomy/`, rien dans `Hal/` ni
   dans les backends. Un backend matériel reçoit déjà des consignes
   articulaires : il n'a rien à changer.

## 🏗 Vue d'ensemble

```mermaid
classDiagram
    direction LR
    class MotionLimits {
        <<struct>>
        velocity, acceleration, jerk (par articulation)
        tool_speed, tool_acceleration
        speed_scale
    }
    class Motion {
        <<struct>>
        kind : Joint | Linear
        duration : Seconds
        samples : table q, qd, qdd
        error : MotionError
    }
    class MotionState {
        <<struct>>
        q, qd, qdd
    }
    class MotionPlayer {
        start(Motion)
        update(Robot, dt) bool
        stop(Robot)
        isPlaying() / getTime()
    }
    class TrajectoryPlayer {
        play / goTo / update
    }
    class MoveJointsSkill
    class MoveTCPSkill
    class MoveLinearSkill
    class JointSet {
        follow(id, q, qd)
    }
    MoveJointsSkill --> MotionPlayer
    MoveTCPSkill --> MotionPlayer
    MoveLinearSkill --> MotionPlayer
    TrajectoryPlayer --> MotionPlayer
    MotionPlayer --> Motion : lit
    MotionPlayer --> JointSet : follow()
    Motion ..> MotionLimits : planifié sous
```

Les fonctions libres qui planifient (dans `Robot/Motion/`) :

```cpp
// Mouvement articulaire synchronisé, de l'état actuel à une posture.
Result<Motion> planJointMove(Robot const& robot,
                             MotionState const& from,
                             std::span<double const> goal,
                             MotionLimits const& limits);

// Ligne droite d'un repère de l'outil vers une pose (base du robot).
Result<Motion> planLinearMove(Robot const& robot,
                              MotionState const& from,
                              std::string const& frame,
                              Pose const& goal,
                              MotionLimits const& limits);

// Deux mouvements enchaînés sans arrêt dans une zone de rayon donné.
Result<std::vector<Motion>> blend(Robot const& robot,
                                  std::span<Motion const> motions,
                                  Length zone);
```

Écart à ce plan : `blend` n'existe pas. Une zone est donnée à la skill
(`setZone`), et le mouvement suivant part de l'état commandé
(`commandedState`) : voir 1.9.

Le chemin d'un pas de commande :

```mermaid
sequenceDiagram
    participant S as Skill (Autonomy)
    participant P as MotionPlayer (Robot)
    participant J as JointSet
    participant B as Backend (MuJoCo ou matériel)
    S->>P: start(planLinearMove(...)) une fois
    loop à chaque pas
        S->>P: update(robot, dt)
        P->>J: follow(id, q(t), qd(t)) pour chaque articulation
        J->>B: effort = kp (q - mesure) + kd (qd - vitesse mesurée)
    end
    P-->>S: false à la fin : SUCCESS
```

## 📁 Fichiers

```text
include/RobotIK/Robot/Motion/
    MotionLimits.hpp     limites d'un mouvement, valeurs par défaut, échelle de vitesse
    Motion.hpp           Motion, MotionState, MotionError ; sample(motion, t)
    MotionPlanning.hpp   planJointMove, planLinearMove, blend
    MotionPlayer.hpp     joue un Motion sur un Robot
src/RobotIK/Robot/Motion/
    Motion.cpp           échantillonnage (interpolation de Hermite cubique)
    JointMove.cpp        MoveJ
    LinearMove.cpp       MoveL : échantillons, IK, vérifications, loi horaire
    MotionPlayer.cpp
    TimeLaw.hpp          interface privée de la loi horaire
    Ruckig/RuckigLaw.cpp le seul fichier qui inclut Ruckig
    QuinticLaw.cpp       loi quintique actuelle, en secours
include/RobotIK/Autonomy/Skills/MotionSkills.hpp   MoveLinearSkill ; les autres sur MotionPlayer
tests/Robot/Motion/      TestJointMove.cpp, TestLinearMove.cpp, TestBlend.cpp, TestMotionPlayer.cpp, TestMotionMeter.cpp
doc/concepts/NN-joint-and-linear-moves.md
```

Le dossier `Robot/Motion/` est un nom proposé. Il garde ensemble tout ce
que les phases 2 à 5 vont agrandir.

## 🪜 Étapes

Chaque étape compile, passe `make check` et `make check-layers`, et peut
être commitée seule. Les étapes 1.1 à 1.3 ne changent aucun mouvement
visible : elles préparent le terrain sans risque.

### 1.1 Mesurer d'abord (1 jour)

La phase 0 de la roadmap générale, réduite à ce dont la phase 1 a besoin.

- [x] Le runtime calcule à chaque pas, par articulation, la vitesse,
      l'accélération et le jerk mesurés (différences finies filtrées), et
      l'écart entre la référence et la mesure
- [x] La mission publie les maxima comme métriques génériques
      (`motion.<robot>.max_jerk`, `max_acceleration`, `max_tracking_error`)
      et le temps de cycle (`time`, déjà publié). `MotionMeter`
      (Robot/Motion), mis à jour par `RobotRuntime::sense`, filtre de 20 ms
- [x] Les valeurs actuelles de `pick_and_place.scenario.yaml` sont
      notées, sans assertion encore. Mesurées après les étapes 1.2 à 1.9
      (la mesure arrive tard) : `time` 8,9 s, `max_acceleration` 7,17,
      `max_jerk` 25,1, `max_tracking_error` 0,042 rad. Expliqué :
      `max_acceleration` vient de joint6 au premier Approach (t = 0,45 s),
      un mouvement planifié, sous sa limite estimée (3 rad/s / 0,4 s =
      7,5 rad/s²). `max_jerk` (25) dépasse la limite estimée de joint5 et
      joint1 (≈ 17,5) à la fin des mouvements : la boucle Track (PD sans
      anticipation de l'accélération ni de la gravité) laisse joint1 en
      retard de 0,042 rad à 1,1 rad/s pendant Transit(box), puis le
      rattrapage à l'arrêt donne le pic. Corrigé : la boucle Track
      ajoute inertie × accélération de référence (`JointSet::getInertia`,
      diagonale de la matrice de masse écrite par MuJoCo à chaque sous-pas,
      `RobotIo::measureInertia`). Après : `time` 8,04 s (8,9 avant),
      `max_tracking_error` 0,0125 rad (0,042), `max_jerk` 20,3 (25,1),
      `max_acceleration` 7,05. Ensuite : matrice de masse complète
      (`RobotIo::measureMass`) et compensation de gravité et Coriolis
      déplacée de MuJoCo vers les boucles (`RobotIo::measureBias`, tous
      les modes, dans la limite d'effort). Après : `time` 8,03 s,
      `max_tracking_error` 0,011 rad, `max_jerk` 20,0, `max_acceleration`
      7,05. Le jerk reste un peu au-dessus de la limite estimée (≈ 18,75) :
      le pic (20,0) est sur joint6 à t = 1,83 s, fin de la décélération du
      premier Approach. Le plan y est exactement à la limite (la référence
      d'accélération baisse de 0,1875 par pas de 10 ms = 18,75 rad/s³) ;
      la mesure le dépasse de 6 % pendant 40 ms. Aucun autre joint ne
      change de phase à cet instant. Une assertion sur `max_jerk` doit donc
      garder une marge sur la limite, ou planifier à 90 % du jerk

Test : un mouvement à vitesse constante donne un jerk proche de zéro hors
des deux bouts.

### 1.2 Limites d'accélération et de jerk (1 jour)

- [x] `JointLimits` reçoit `acceleration` et `jerk`, typés comme les
      autres (`AccelerationOf<Position>`, `JerkOf<Position>` dans
      Common/Math.hpp si ces types n'existent pas encore) ; infini par
      défaut, comme la vitesse aujourd'hui
- [x] `JointSet::Bounds` les stocke (structure de tableaux, pas de nom
      dans la boucle)
- [x] Le fichier monde peut les donner par articulation :
      `joints: { joint1: { acceleration: 5.0, jerk: 50.0 } }` (aussi dans
      un fichier robot). Une clé inconnue, une valeur non positive ou une
      articulation inconnue est une erreur de chargement.
      `JointRateLimits` (données), `JointSet::setRateLimits`, appliqué par
      `RoboticCell::buildDevices`. Pas de gains dans le fichier monde
- [x] `MotionLimits` (struct) : les limites d'un mouvement, prises dans
      `JointLimits`, avec une échelle de vitesse de 0 à 1 (le « override »
      du pupitre d'un robot industriel) et, pour MoveL, une vitesse et une
      accélération de l'outil. Une fonction libre
      `limitsOf(robot, speed_scale)`
- [x] Une articulation sans accélération ni jerk reçoit des valeurs par
      défaut prudentes, tirées de sa vitesse (temps de montée de 0,4 s,
      `MotionLimits::estimated`), et le rapport de run le dit
      (`RunRecord::estimated_limits`, JSON `estimated_limits`, ligne
      `estimated acceleration and jerk:` dans la console) Ces valeurs se règlent plus
      tard sur les fiches techniques des robots

Test : un fichier monde avec les clés les lit ; une valeur négative est
refusée avec un message.

### 1.3 Mode de suivi dans JointSet (1 jour)

Sans cette étape, le limiteur de `JointSet::control` retarde la
référence, et le profil calculé n'est pas celui que le robot fait.

- [x] `JointMode::Track` et `JointSet::follow(id, position, velocity)` :
      la référence prend la position donnée sans limiteur, et la vitesse
      donnée entre dans le PD : `effort = kp (q_ref - q) + kd (qd_ref - qd)`
- [x] `moveTo` et le limiteur restent pour les autres usages (pupitre,
      tests, plugins)
- [x] `hasReached` marche aussi en mode `Track`
- [x] Les ressources et gardes de `JointSet` s'appliquent à `follow`
      comme à `moveTo`

Test : une rampe de vitesse suivie en `Track` a une erreur de suivi
bien plus petite qu'en `Position` sur le bras de PickAndPlace. Mesuré
(`Joints.TrackModeFollowsARampMuchBetterThanPositionMode`) : 0,0047 rad
contre 0,035 rad, 7,5 fois et non 10 ; le test demande 5 fois.

- [x] Une référence qui n'est plus donnée (un mouvement fini dans sa zone,
      un arbre qui s'arrête, une étape du planificateur qui attend) ne
      garde pas sa vitesse : plus vieille qu'un pas, elle freine jusqu'à
      vitesse nulle sous la limite d'accélération (`JointSet::follow`,
      `Joints.ATrackedJointWithoutNewReferenceBrakesUnderItsLimit`)
- [x] Une articulation relâchée (`Disabled`) ne reçoit plus la
      compensation de gravité : elle est libre

### 1.4 Le type Motion et le MotionPlayer, sur la loi actuelle (2 jours)

On change la structure sans changer le mouvement : le quintique actuel
devient la première loi horaire.

- [x] `MotionState { q, qd, qdd }` et `Motion` : type (articulaire ou
      linéaire), durée, table d'échantillons à pas fixe (par exemple
      4 ms), raison d'échec. `sample(motion, t)` interpole entre deux
      échantillons (Hermite cubique, avec la vitesse) : temps constant,
      pas d'allocation
- [x] Interface privée `TimeLaw` : à partir de l'état de départ, de
      l'état d'arrivée et des limites, donne la durée et l'état à un
      instant. `QuinticLaw` reprend le code de `TrajectoryPlayer`
- [x] `MotionPlayer` : `start(motion)`, `update(joints, dt)` appelle
      `follow` sur chaque articulation, `stop(robot)` immobilise le bras.
      Le joueur garde l'état commandé : le mouvement suivant part de cet
      état, vitesse comprise
- [x] `TrajectoryPlayer` délègue à `MotionPlayer`. Son API publique ne
      change pas : le pupitre, Painter et les tests marchent comme avant

Test : `make check` passe. Les positions ne sont plus celles de la
quintique (Ruckig) ; une durée de waypoint est maintenant une durée
minimale : plus longue si les limites l'exigent.

### 1.5 Ajouter Ruckig (1 jour)

- [x] Ruckig (MIT, version communautaire) dans `external/external.mk`,
      son commit dans `external/versions.lock`, sa licence dans les
      crédits
- [x] `RuckigLaw` : plusieurs articulations synchronisées en temps, sous
      vitesse, accélération et jerk, départ et arrivée avec une vitesse et
      une accélération quelconques. Ruckig donne directement l'état à un
      instant
- [ ] Le build web : vérifier qu'il compile avec Emscripten (pas de
      thread, en-têtes C++ simples). Sinon `QuinticLaw` y reste et la page
      le dit

Point à connaître : la version communautaire ne sait pas passer par des
points intermédiaires d'un seul coup (fonction de la version Pro). Le
blending (1.9) le fait donc par morceaux.

Test : pour 1000 couples de postures tirés avec une graine, les vitesses,
accélérations et jerks échantillonnés restent sous les limites (+0,1 %),
et toutes les articulations finissent au même instant.

### 1.6 MoveJ (2 jours)

- [x] `planJointMove` : vérifie la posture d'arrivée (limites de
      position), utilise `RuckigLaw`, remplit la table
- [x] Les articulations continues prennent le plus court chemin (modulo
      2π) sauf si l'appelant demande le tour exact
      (`ContinuousTurn::Exact`)
- [x] Un mouvement très court (moins d'un pas) donne un `Motion` d'un pas,
      pas une erreur
- [x] `MoveJointsSkill` et `HomeSkill` planifient un MoveJ au premier
      `tick` et le jouent. Un point de passage (vitesse d'arrivée infinie)
      réussit dès que les articulations sont proches de l'objectif, et le
      mouvement suivant part de la vitesse courante
- [ ] `cancel` arrête le mouvement par une décélération sous limites
      (Ruckig vers vitesse nulle). Aujourd'hui `cancel` fait `hold` : une
      skill annulée n'est plus appelée, il faut que le `MotionPlayer` continue
      ailleurs (dans le runtime ?) pour freiner en douceur. Le freinage
      d'une référence qui n'est plus donnée (1.3) existe déjà, sous la
      limite d'accélération mais pas de jerk : `cancel` pourrait s'en servir
      au lieu de `hold`
- [x] `MoveTCPSkill` commande seulement les articulations entre la base et
      le repère (`Robot::requireChainJoints`) : une pince garde la commande
      de sa skill
- [x] `MoveTCPSkill` : IK de la pose d'arrivée comme aujourd'hui, puis un
      MoveJ. Le nom de l'échec reste `no_ik_solution`

Test : sur le bras de démo, toutes les articulations arrivent ensemble à
un pas près ; le jerk mesuré (1.1) baisse par rapport aux chiffres de
départ.

### 1.7 MoveL (3 à 4 jours)

La ligne droite est l'étape la plus délicate : l'outil est droit, mais
les articulations peuvent devoir aller très vite près d'une posture
singulière, ou sauter d'une configuration à une autre.

- [x] Le chemin géométrique : position en ligne droite, orientation par
      slerp, paramètre `s` de 0 à 1
- [x] Échantillonnage du chemin en N points, avec un pas assez petit pour
      que l'outil bouge de moins de 1 mm et 0,5° entre deux points. IK
      à chaque point, initialisée par le point précédent (même
      configuration)
- [x] Refus, robot à l'arrêt, avec une raison :
      - `no_ik_solution` : un point n'a pas de solution ;
      - `configuration_change` : deux points voisins sont éloignés dans
        l'espace articulaire (au-delà d'un seuil) ;
      - `singular` : la manipulabilité `sqrt(det(J J^T))` passe sous un
        seuil (`MotionLimits::min_manipulability`, à régler par robot ; une
        base flottante du modèle ne compte pas) ;
      - `joint_limit` : un point sort des limites de position
- [x] La loi horaire sur `s` : Ruckig à une dimension, sous la vitesse et
      l'accélération de l'outil. Vitesse et accélération des articulations
      par la dérivation en chaîne (q' ṡ, q' s̈ + q'' ṡ²), q' et q'' tirés des
      points de la ligne ; le premier point (la posture commandée, pas une
      réponse de l'IK) ne compte pas dans q''. Avant, des différences finies
      sur des vitesses par morceaux : elles donnaient des pics faux, qui
      refusaient à tort un blend (`Blend.ALineAfterAFastJointMoveIsRefused`
      passait pour cette raison, pas pour la vitesse de l'outil). Puis vérification de la vitesse et de
      l'accélération de chaque articulation le long de la table ; si une
      limite est dépassée, la loi est ralentie dans le temps et recalculée
      (30 essais au plus)
- [ ] Le jerk des articulations sur une ligne n'est pas encore vérifié
      (seulement la vitesse et l'accélération) ; un départ en mouvement est
      refusé (une ligne part à l'arrêt)
- [x] La table de `Motion` contient les positions articulaires : la
      boucle de commande ne fait plus d'IK
- [x] `MoveLinearSkill(frame, pose, limits)` dans `Autonomy/Skills/`
- [x] `TrajectoryPlayer` en `Path::Linear` utilise `planLinearMove` : sa
      ligne droite ne peut plus échouer en plein mouvement

Tests : la distance de l'outil à la droite reste sous 0,1 mm ; une ligne
qui traverse une posture singulière (poignet aligné) est refusée avec
`singular` ; une ligne trop rapide pour une articulation est ralentie,
pas refusée.

### 1.8 PickAndPlace utilise MoveJ et MoveL (1 à 2 jours)

- [x] `Reach(o)` devient une ligne droite verticale depuis l'approche ; la
      remontée après la saisie aussi. Les autres mouvements (`Home`,
      `Approach`, `Transit`) sont des MoveJ
- [x] Un paramètre de la skill dans le plugin choisit le type de
      mouvement ; aucun détail du pick and place dans le cœur
- [x] Les scénarios avec planificateur PDDL, GRAFCET, fautes et RL passent
      toujours (le RL garde son action pas à pas)
- [x] Fait : `ApproachSkill::Path` (`Joint`, `Linear`, `Auto`) ; en `Auto`,
      une ligne droite quand la ventouse est déjà au-dessus ou au-dessous
      du but (moins de 1 cm à l'horizontale) : `Reach`, la remontée après
      la saisie, la descente dans la boîte. Les noms des skills ne changent
      pas (arbre, GRAFCET et domaine PDDL inchangés)
- [x] Temps de cycle : 8,04 s avant la phase 1 ; 9,29 s après MoveL
      (+15 %, les limites d'accélération estimées ralentissent les
      lignes) ; 8,03 s mesuré le 2026-12-10 avec toute la phase (blending,
      anticipation par la matrice de masse, compensation de gravité dans
      les boucles) : dans les 10 % visés. Métriques du même run :
      `max_jerk` 20,0, `max_acceleration` 7,05, `max_tracking_error`
      0,011 rad
- [ ] Les assertions de `pick_and_place.scenario.yaml` : jerk maximal et
      erreur de suivi sous les chiffres de 1.1, temps de cycle pas plus
      de 10 % au-dessus (des mouvements plus doux peuvent être un peu plus
      lents : on le mesure)
- [ ] Une expérience qui fait varier l'échelle de vitesse de 0,25 à 1 :
      temps de cycle et taux de succès

Test : `make check` ; les scénarios de PickAndPlace en headless donnent
le code de sortie 0.

### 1.9 Blending (3 jours)

Un robot industriel ne s'arrête pas à un point de passage quand le
programme lui donne une zone : il coupe le coin. Cela gagne du temps de
cycle, souvent 10 à 30 % sur un pick and place.

- [x] Zone d'un point de passage, en longueur (FANUC `CNT`, ABB `zone`,
      KUKA `C_DIS`) : `MoveTCPSkill::setZone`, `MoveLinearSkill::setZone` ;
      zéro veut dire arrêt exact, le comportement par défaut
- [x] MoveJ puis MoveJ : la skill réussit quand l'outil entre dans la
      zone ; le mouvement suivant part de l'état commandé (`commandedState` :
      position, vitesse et accélération de référence gardées par
      `JointSet`) et Ruckig coupe le coin. MoveL puis MoveJ marche de même
- [x] MoveL puis MoveL : la seconde ligne part de l'état commandé, sans
      arrêt. `planLinearMove` accepte un départ en mouvement : un arc
      tangent à la vitesse de l'outil (rayon = vitesse² / accélération de
      l'outil), puis la droite jusqu'au but ; la loi horaire part de la
      vitesse de l'outil. Écart au plan prévu : l'arc ne connaît pas le
      coin (la ligne d'avant), il part du point où l'outil entre dans la
      zone ; il n'est donc pas tangent à la seconde ligne, il rejoint le
      but en droite. Mesuré (zone 3 cm, coin de 10 cm × 10 cm) : 2,18 s →
      1,64 s (1,80 s avant le calcul des accélérations par dérivation en
      chaîne, 1.7), l'outil passe à 11 mm du coin et reste à moins de
      7,6 mm des deux lignes (`Blend.TwoLinesWithAZoneTurnByAnArc`)
- [x] Refus `moving_start`, avant de bouger : outil plus rapide que
      `tool_speed` (le cas d'un MoveJ avec zone, en général), but derrière
      l'outil ou trop près pour l'arc, joints incapables de suivre l'arc à
      cette vitesse (pas de ralentissement sous la vitesse de départ)
- [x] Le blending est vérifié comme le reste : le mouvement suivant est
      planifié en entier (Ruckig depuis l'état commandé, sous les limites)
      avant de bouger
- [x] Dans PickAndPlace, la remontée après la saisie (`Approach`, une
      ligne vers le haut) finit dans une zone de 3 cm et `Transit` coupe le
      coin : remontée 1,06 s → 0,67 s, cycle 9,29 s → 8,90 s à ce
      moment-là (8,03 s aujourd'hui, voir 1.8)

Test : le temps de cycle baisse ; l'outil reste à moins de la zone de
chaque point de passage ; aucune limite n'est dépassée.

### 1.10 Documentation (1 jour)

- [x] Une page concept : mouvement articulaire et linéaire, loi horaire,
      jerk, blending, pourquoi planifier avant de bouger
- [x] La référence des métriques de mouvement (scenario-file.md) et des
      clés du fichier monde (`acceleration`, `jerk`, world-file.md)
- [x] Le glossaire : MoveJ, MoveL, jerk, loi horaire, blending, posture
      singulière, manipulabilité
- [x] Les commentaires Doxygen des nouveaux en-têtes, avec un `@code`
      pris dans un test
- [ ] La case de la phase 1 cochée dans [ROADMAP-MOTION.md](ROADMAP-MOTION.md) :
      quand les cases restantes de la phase seront faites

## 🧹 Reste à faire après la revue du 2026-12-10

Les cases ouvertes plus haut restent valables : build web (1.5), `cancel`
en douceur (1.6), jerk des articulations sur une ligne et départ en
mouvement (1.7), assertions et expérience d'échelle de vitesse (1.8),
case de ROADMAP-MOTION.md (1.10). En plus :

- [ ] Le freinage d'une référence qui n'est plus donnée
      (`JointSet::brakeIfStale`) limite l'accélération, pas le jerk :
      un profil en double S (comme Ruckig) éviterait l'à-coup au début
- [ ] `cancel` et `MotionPlayer::stop` font un `hold` immédiat : les faire
      freiner par `brakeIfStale` (ou Ruckig) et adapter le test
      `RobotRuntime.MoveJointCanCancelAfterAnInvalidNewGoal`
- [ ] Mode `Track` contre `Position` sur une rampe : 7,5 fois mieux mesuré,
      10 fois visé (1.3). Chercher ce qui reste (frottements, retard d'un
      pas de la référence) ou corriger l'objectif
- [ ] Tester le backend MuJoCo avec un actionneur de réducteur différent
      de 1 (effort divisé par `actuator_gear`, compensation dans
      `qfrc_applied`) : aucun modèle des démos ne le fait
- [ ] Tester que `MoveTCPSkill` laisse une articulation de pince hors de
      la chaîne à la commande de sa skill (`Robot::requireChainJoints`)
- [ ] Régler `MotionLimits::min_manipulability` par robot (aujourd'hui la
      valeur par défaut `LINE_MANIPULABILITY` pour tous)
- [ ] Donner de vraies limites d'accélération et de jerk au bras de
      PickAndPlace dans son fichier monde : le rapport les dit encore
      estimées pour joint1 à joint6
- [ ] Relâcher une articulation (`Disabled`) ne la compense plus contre la
      gravité : vérifier qu'aucune démo ne comptait sur l'ancien
      comportement (les scénarios passent, mais aucun test ne le couvre)
- [ ] Commiter la phase 1 à part des autres travaux du diff (READMEs de
      FlyBrain et Reception, renumérotation de doc/concepts, diagrams.py,
      panneaux du simulateur)

## ✅ Tests à la fin de la phase

| Test | Ce qu'il prouve |
|------|-----------------|
| `TestJointMove` | Limites respectées, fin synchronisée, articulations continues |
| `TestLinearMove` | Ligne droite exacte, refus `singular`, `configuration_change`, ralentissement sous limites articulaires |
| `TestBlend` | Distance aux points de passage sous la zone, continuité de vitesse, gain de temps |
| `TestMotionPlayer` | `update` garde ses tableaux (aucune allocation), même résultat pour deux runs, freinage sous limites d'une référence qui n'est plus donnée, mode `Track` contre `Position` sur une rampe. `stop` n'est pas sous limites : c'est un `hold` (voir 1.6) |
| `TestMotionMeter` | Jerk nul à vitesse constante, mesures remises à zéro par `reset` |
| `TestTrajectoryPlayer` (existant) | Le pupitre et Painter ne changent pas |
| Scénarios PickAndPlace | Assertions de jerk, d'erreur de suivi et de temps de cycle |

## 🚧 Hors de cette phase

- Les collisions : un MoveJ ou un MoveL peut encore traverser un obstacle
  (phase 3). La descente droite sur le cube réduit déjà ce risque.
- Le choix de la configuration de l'IK (phase 2) : MoveL garde la
  configuration de départ, MoveJ celle que l'IK donne.
- Un changement de cible pendant un mouvement (phase 5) : l'architecture
  le prépare (le joueur garde l'état, Ruckig part de n'importe quel état),
  mais aucune skill ne l'utilise.
- Le temps minimal le long d'un chemin quelconque (TOPP-RA, phase 4).
