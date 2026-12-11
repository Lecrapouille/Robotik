# 🦾 Roadmap : un mouvement de bras de qualité industrielle

Ce qui manque pour que le bras d'une cellule bouge comme un robot
industriel. Il doit atteindre une pièce trouvée par la caméra, la suivre
si elle bouge, contourner les obstacles, et faire de même sur toutes les
marques de robots. Une ligne par étape : cochez-la ou supprimez-la dans le
commit qui la réalise. Le travail fait est dans l'historique git et dans
la documentation, pas ici.

Les étapes sont groupées en phases. Chaque phase se termine par une démo
visible dans le simulateur et par des assertions que la CI exécute. Les
efforts sont estimés pour une personne à temps partiel. Corrigez-les
quand une phase est terminée.

## 📏 Règles pour chaque étape

- Le cœur reste agnostique. La cinématique, les trajectoires, les
  collisions et la planification de chemin sont génériques : elles vont
  dans le cœur. Le cube, la boîte et les hauteurs du pick and place
  restent dans `demos/PickAndPlace/`.
- Une skill planifie à partir de ce que le robot connaît : son propre
  modèle, la géométrie fixe de la cellule donnée à la mission, et les
  croyances. Elle ne planifie jamais à partir de la vérité
  (`RoboticCell::requirePose`). La vérité sert seulement à mesurer le
  résultat : la vraie distance aux obstacles, la vraie position de la
  pièce.
- Un plan est déterministe. La même graine et les mêmes croyances donnent
  le même mouvement. Un planificateur qui tire des échantillons au hasard
  prend sa `Seed` dans la mission et a un budget de temps.
- Un mouvement qui ne peut pas être fait sans danger échoue avec une
  raison (`no_ik_solution`, `in_collision`, `singular`). Il ne va jamais
  « au point le plus proche ».
- Chaque nouveau comportement a un scénario avec des assertions avant
  d'être coché : le verdict est dans le YAML, le C++ publie seulement des
  métriques (`ScenarioLogic::measure`).
- Une nouvelle bibliothèque va dans `external/` avec sa licence et son
  commit dans `external/versions.lock`. Si elle ne compile pas pour la
  page web (Emscripten), la fonction y est désactivée et la page le dit.

## 📍 Point de départ (état au 2026-12-08)

La démo pick and place déplace le bras en quatre étages. Chaque étage a
une version simple qui marche dans la cellule de démo et échoue dans une
vraie usine.

| Étage | Aujourd'hui | Ce qui ne va pas pour une usine |
|-------|-------------|----------------------------------|
| Pose de saisie | [PickPlaceSkills.cpp](demos/PickAndPlace/src/PickPlaceSkills.cpp) : position de l'objet plus des hauteurs fixes, la ventouse pointe vers le bas, la rotation autour de z vaut `atan2(y, x)` | L'orientation de la pièce n'est pas utilisée. Une seule saisie. |
| Cinématique inverse (IK) | [Kinematics.cpp](src/RobotIK/Robot/Kinematics.cpp) `solveIK` : moindres carrés amortis depuis les articulations mesurées, amortissement fixe, limites articulaires écrêtées à chaque itération | Une seule solution, choisie au hasard de la posture de départ. Un bras 6 axes en a jusqu'à 8. Aucun test des postures singulières. |
| Mouvement | [MotionSkills.cpp](src/RobotIK/Autonomy/Skills/MotionSkills.cpp) `MoveTCPSkill` : une IK, puis `moveTo` de la posture finale | Pas de trajectoire : le chemin de l'outil n'est pas calculé, donc il ne peut pas être vérifié. |
| Commande articulaire | [Joints.cpp](src/RobotIK/Robot/Joints.cpp) `JointSet::control` : la référence va vers la cible à vitesse constante, chaque articulation seule, puis une boucle PD | Les articulations n'arrivent pas ensemble. L'accélération est infinie au départ. |

Il n'y a aucun modèle de collision. Le bras évite la boîte et la table
parce que le scénario donne des hauteurs sûres (`Approach`, `Transit`).
La cible est calculée une seule fois : si le cube bouge, le bras va à
l'ancienne place. [TrajectoryPlayer.cpp](src/RobotIK/Robot/TrajectoryPlayer.cpp)
a déjà des mouvements articulaires lisses (quintiques) et des mouvements
droits de l'outil, mais les skills du pick and place ne l'utilisent pas.

## 📊 Phase 0 : mesurer avant de changer (2 jours)

Un changement de mouvement n'est meilleur que si un chiffre le montre.
Ces métriques viennent d'abord, sur le code actuel, pour que chaque phase
se compare à elles.

- [ ] Métriques d'un mouvement, publiées par la cellule pour chaque
      robot : temps de cycle du scénario, longueur du chemin de l'outil,
      vitesse, accélération et jerk articulaires maximaux (le jerk est la
      variation de l'accélération, ressentie comme des à-coups), plus
      grand écart entre la référence articulaire et la mesure
- [ ] La vraie distance minimale entre le robot et les autres corps
      pendant le run (contacts et distances MuJoCo : vérité, pour le
      verdict seulement)
- [ ] Un compte des échecs d'IK et des mouvements refusés, par raison
- [ ] Les valeurs actuelles dans `pick_and_place.scenario.yaml` comme
      assertions avec une marge, pour qu'une phase qui les dégrade échoue
      en CI
- [ ] Une page de référence qui liste ces métriques et leurs unités

## 🏭 Phase 1 : bouger comme un robot industriel (1 à 2 semaines)

Détail des étapes et de l'architecture :
[ROADMAP-MOTION-PHASE1.md](ROADMAP-MOTION-PHASE1.md).

Un robot industriel a deux mouvements de base. Le mouvement articulaire
(MoveJ) déplace toutes les articulations ensemble : elles démarrent et
s'arrêtent en même temps. Le mouvement linéaire (MoveL) déplace l'outil
en ligne droite. Les deux respectent des limites de vitesse,
d'accélération et de jerk. Le contrôleur peut aussi arrondir un coin près
d'un point au lieu de s'y arrêter (blending).

- [ ] `JointLimits` reçoit `acceleration` et `jerk`, lus depuis une
      extension de l'URDF ou depuis le fichier monde ; valeurs par défaut
      quand ils manquent, avec un avertissement dans le rapport de run
- [ ] Loi horaire à jerk limité (profil en double S) avec **Ruckig**
      (MIT, C++), caché derrière l'API de RobotIK. Le chemin (où) et la loi horaire (quand)
      restent deux parties séparées
- [ ] MoveJ : toutes les articulations finissent ensemble ; la plus
      lente donne la durée. Test : les instants de fin diffèrent de moins
      d'un pas
- [ ] MoveL : ligne droite de l'outil et plus court chemin de son
      orientation (slerp), IK à chaque échantillon, initialisée par
      l'échantillon précédent. Refuser le mouvement si deux échantillons
      sont éloignés dans l'espace articulaire (changement de
      configuration en cours de route) ou si le bras approche d'une
      posture singulière
- [ ] `MoveTCPSkill` joue son mouvement avec `TrajectoryPlayer` au lieu
      d'un `moveTo` de la posture finale. Une `MoveLinearSkill` pour la
      descente et la remontée
- [ ] Blending entre deux mouvements avec un rayon de zone (FANUC `CNT`,
      ABB `zone`, KUKA `C_DIS`) : l'outil quitte le premier chemin dans la
      zone et rejoint le second
- [ ] PickAndPlace : `Reach` et la remontée au-dessus du cube utilisent
      MoveL, les autres mouvements MoveJ. Le temps de cycle et le jerk
      maximal sont comparés à la phase 0
- [ ] Une page concept : mouvements articulaires et linéaires, loi
      horaire, blending

Terminé quand le bras du pick and place bouge sans à-coups, que les
articulations de chaque mouvement finissent ensemble, et que la descente
sur le cube est droite.

## 🧮 Phase 2 : une cinématique inverse de qualité industrielle (1 à 2 semaines)

La plupart des bras industriels ont 6 articulations et un poignet
sphérique : les trois derniers axes se coupent en un point. Pour ces
bras, l'IK a une forme analytique qui donne toutes les solutions d'un
coup, en quelques microsecondes, toujours les mêmes. Les marques nomment
la solution avec des drapeaux : FANUC `CONFIG 'N U T'`, ABB `confdata`
(cf1, cf4, cf6, cfx), KUKA `Status` et `Turn`.

- [ ] IK analytique avec **OPW kinematics** (Apache 2.0) : sept
      paramètres décrivent le bras ; cela couvre FANUC, ABB, KUKA,
      Yaskawa et Comau. Les paramètres viennent du fichier robot. Les
      bras UR (sans poignet sphérique) ont leur propre forme analytique
- [ ] Une IK qui renvoie toutes les solutions, chacune avec sa
      configuration (épaule avant ou arrière, coude haut ou bas, poignet
      retourné ou non, le tour de chaque articulation)
- [ ] Le choix d'une solution par une règle donnée par l'appelant :
      garder la configuration actuelle (par défaut), la plus proche dans
      l'espace articulaire, la plus loin des limites et des postures
      singulières
- [ ] L'IK numérique reste pour les autres bras : amortissement qui
      augmente près d'une posture singulière (d'après la manipulabilité,
      `sqrt(det(J J^T))`), limites articulaires comme contraintes au lieu
      d'un écrêtage, plusieurs départs depuis des postures aléatoires
      tirées avec une graine quand le premier échoue
- [ ] `IkGoal::Position` et `Orientation` disent quand la réponse n'est
      pas exacte : l'appelant décide, pas de « point le plus proche »
      silencieux
- [ ] Tests sur les bras des démos : pour 1000 poses aléatoires avec
      graine, la cinématique directe de chaque solution redonne la pose
      (erreur inférieure à 1e-6 m), et la forme analytique et l'IK
      numérique sont d'accord
- [ ] Benchmark : temps d'une IK, analytique et numérique, écrit dans
      doc/architecture/13-fast-data.md

Terminé quand une pose donne toutes les solutions du bras avec leurs
drapeaux, et qu'un scénario peut demander « coude haut » et l'obtenir.

## 🧱 Phase 3 : un modèle de collision (2 semaines)

Un mouvement n'est sûr que si chaque posture le long du chemin garde le
bras loin de lui-même et de la cellule. Il faut des formes simples pour
chaque segment et chaque obstacle, et un calcul rapide de distance entre
elles.

- [ ] Compiler Pinocchio avec **coal** (ex-hpp-fcl, BSD) : une option de
      `external/external.mk` ; vérifier la compilation web ou y désactiver
      la fonction
- [ ] Les formes de collision du robot depuis les balises `<collision>`
      de l'URDF, en enveloppes convexes : jamais les maillages visuels
- [ ] La liste des paires de segments qui ne se touchent jamais (voisins,
      paires jamais en contact sur 10 000 postures aléatoires),
      enregistrée avec le robot comme un SRDF de MoveIt
- [ ] Une marge de sécurité par segment (padding), depuis le fichier
      robot
- [ ] La scène de planification de la mission : la géométrie fixe de la
      cellule (tables, murs, barrières, donnés à la mission comme formes
      connues) et les objets des croyances avec leur taille. Jamais la
      vérité
- [ ] L'objet tenu par la pince rejoint l'outil après la saisie et le
      quitte après le lâcher. Le contact de la ventouse avec la pièce est
      permis seulement pendant la saisie
- [ ] `isInCollision(posture)` et `getClearance(posture)` (plus petite
      distance et la paire de corps)
- [ ] Le test d'un chemin entier : des échantillons assez proches pour
      qu'aucun point du robot ne bouge de plus d'une longueur donnée entre
      deux échantillons (par exemple 5 mm), ou le test continu de coal
- [ ] Les phases 1 et 2 l'utilisent : un MoveJ ou un MoveL en collision
      échoue avec `in_collision` et le nom des deux corps
- [ ] PickAndPlace : un nouveau scénario avec un mur entre le cube et la
      boîte. Le robot refuse le mouvement direct. Assertion : aucun
      contact du bras avec le mur (vérité)
- [ ] Le simulateur affiche à la demande les formes de collision et la
      marge

Terminé quand la scène de planification est construite depuis les
croyances, qu'un mouvement en collision est refusé avec sa raison, et que
le test d'un chemin coûte moins d'une milliseconde sur le bras de démo.

## 🗺 Phase 4 : planification de chemin (2 semaines)

Quand le chemin direct est bloqué, un planificateur en trouve un autre.
En usine, la même pièce doit donner le même mouvement à chaque cycle, et
le planificateur a un temps fixe. Le planificateur essaie donc d'abord
les réponses peu coûteuses et stables.

- [ ] L'ordre des tentatives : le MoveJ direct, puis un chemin par des
      points de dégagement donnés par la cellule (au-dessus de la table,
      au-dessus de la boîte), puis un planificateur. Le rapport de run dit
      laquelle a servi
- [ ] RRT-Connect dans l'espace articulaire, écrit dans le cœur (environ
      300 lignes) : deux arbres poussent depuis le départ et depuis le but
      jusqu'à se rejoindre. Graine de la mission et budget de temps.
      **OMPL** (BSD) comme second planificateur pour comparer
- [ ] Raccourcissement du chemin trouvé (shortcutting) : supprimer les
      détours inutiles, puis lisser
- [ ] Loi horaire du chemin sous limites de vitesse et d'accélération :
      **TOPP-RA** (MIT) pour le temps minimal, ou Ruckig à travers les
      points de passage
- [ ] Un cache des plans par paire de lieux nommés de la cellule, vidé
      quand la scène de planification change : même mouvement à chaque
      cycle
- [ ] Une carte de la cellule construite une fois (PRM) quand la cellule
      est fixe : le planificateur relie alors seulement le départ et le
      but à cette carte
- [ ] Une contrainte cartésienne le long d'un chemin quand la tâche le
      demande : la pièce reste horizontale (un verre d'eau), l'outil
      reste dans un cône
- [ ] PickAndPlace : le scénario du mur passe maintenant. Assertions :
      succès, vraie distance au mur supérieure à 2 cm, temps de
      planification inférieur à 200 ms, même chemin pour la même graine
      sur deux runs
- [ ] Un fichier d'expérience qui déplace le mur et le cube sur 100
      graines : taux de succès, temps de planification, temps de cycle
- [ ] Une page concept : pourquoi planifier par échantillons, l'ordre
      des tentatives, ce que coûte le déterminisme

Terminé quand le robot contourne un obstacle inconnu à la conception,
avec le même mouvement à chaque run d'une graine.

## 🎯 Phase 5 : suivre une pièce qui bouge (3 à 4 semaines)

La caméra voit la pièce, le robot va vers elle, et la pièce bouge
encore. La boucle entre la caméra et le mouvement a un retard : l'image
est déjà ancienne quand elle arrive, et la commande agit plus tard. Une
bonne boucle mesure ce retard, prédit où la pièce est maintenant, et
modifie le mouvement pendant qu'il s'exécute.

- [ ] Un scénario où la pièce bouge : le cube sur un convoyeur (celui de
      FactoryLine), ou poussé par la story pendant l'approche
- [ ] Un retard et une fréquence de la caméra, donnés dans le fichier
      monde, pour que les croyances soient en retard sur la vérité comme
      avec une vraie caméra. Chaque détection garde l'instant de son image
- [ ] Un filtre de la pose crue de la pièce (Kalman, modèle à vitesse
      constante) qui prédit la pose à l'instant de la commande
- [ ] Une nouvelle cible pendant un mouvement : Ruckig calcule une
      nouvelle loi horaire depuis la position, la vitesse et
      l'accélération actuelles, sans arrêt
- [ ] Asservissement visuel sur la pose (PBVS) : l'écart entre l'outil
      et la pose de saisie donne une vitesse de l'outil, puis des vitesses
      articulaires. D'abord par pseudo-inverse amortie, puis par un petit
      programme quadratique (QP) avec les limites articulaires et la
      distance aux obstacles comme contraintes
- [ ] Les règles d'arrêt : pièce hors de portée, image trop ancienne,
      écart qui grandit. La skill échoue avec sa raison et immobilise le
      bras
- [ ] Une boucle déterministe : aucune allocation mémoire dans le pas,
      une fréquence fixe, le temps de l'horloge de la mission. Un test
      vérifie l'absence d'allocation dans la boucle
- [ ] Métriques : erreur de suivi, retard de l'image à la commande, taux
      de succès selon la vitesse du convoyeur
- [ ] Une expérience : vitesse du convoyeur et retard de la caméra en
      entrées ; assertions sur le taux de succès et l'erreur de suivi
- [ ] Une page concept : la boucle de la caméra au mouvement, le retard
      et sa compensation

Terminé quand le robot saisit un cube sur un convoyeur en mouvement avec
une caméra en retard de 100 ms, et que l'expérience donne la vitesse
limite du convoyeur.

## ✋ Phase 6 : saisir depuis la pose de la pièce (1 à 2 semaines)

Une pièce a une orientation. La saisie est un repère défini sur la pièce
(ici la ventouse, dans ce sens), pas une hauteur au-dessus d'elle. La
caméra donne la pose de la pièce, et une chaîne de repères donne la pose
de l'outil : base vers caméra, caméra vers pièce, pièce vers saisie.

- [ ] L'orientation des objets dans les croyances, depuis le détecteur
      ou depuis la vérité bruitée
- [ ] Des repères de saisie dans le repère de la pièce, lus dans un
      fichier du plugin ; plusieurs par pièce, et les symétries de la
      pièce
- [ ] Le choix de la saisie : candidats filtrés par l'IK (phase 2) et la
      collision (phase 3), triés par le coût du mouvement
- [ ] Une approche et un retrait le long de l'axe de saisie (MoveL)
- [ ] Calibrage main-œil en simulation : une caméra sur le bras dont la
      pose n'est pas connue exactement, une mire vue depuis plusieurs
      postures, la résolution de `AX = XB` (Tsai ou Park). L'erreur du
      calibrage comme métrique
- [ ] PickAndPlace : le cube tourné au hasard sur la table. Assertion :
      le cube est dans la boîte avec la bonne orientation

Terminé quand le robot saisit une pièce posée à n'importe quelle
position et orientation à sa portée, avec une caméra sur le bras
calibrée pendant le run.

## 🔌 Phase 7 : vers les robots des marques (ouverte)

Le même mouvement doit tourner sur plusieurs marques. Il y a deux
façons. Soit RobotIK calcule le mouvement et envoie un flux de positions
articulaires au contrôleur, soit RobotIK écrit un programme dans le
langage de la marque et le contrôleur le joue.

- [ ] Un backend Universal Robots avec RTDE (`ur_rtde`, MIT) dans
      `Backends/`, testé contre URSim (le simulateur d'UR, en Docker) :
      `servoj` à 500 Hz, `getHealth()` quand la liaison est perdue
- [ ] Une mesure de la vraie boucle : gigue de la période, retard,
      paquets perdus. Un chien de garde qui arrête le bras
- [ ] Un export d'un mouvement planifié en programme : MoveJ et MoveL
      avec leurs drapeaux de configuration et leurs zones de blending,
      d'abord en URScript, puis en KRL (KUKA), RAPID (ABB), TP (FANUC).
      Un test compare l'export à un fichier de référence
- [ ] Une note par marque sur son interface de streaming : KUKA RSI (4
      ou 12 ms), ABB EGM (4 ms), FANUC DPM et Stream Motion, Yaskawa
      MotoPlus. Ce que chacune permet et l'option du contrôleur qu'elle
      demande
- [ ] Le même scénario joué dans MuJoCo et sur URSim ; l'écart des
      chemins de l'outil comme métrique

## 📚 Bibliothèques

| Bibliothèque | Licence | Usage | Phase |
|--------------|---------|-------|-------|
| Ruckig | MIT | loi horaire à jerk limité, en ligne | 1, 5 |
| OPW kinematics | Apache 2.0 | IK analytique des bras 6 axes à poignet sphérique | 2 |
| coal (hpp-fcl) | BSD | collision et distance, via Pinocchio | 3 |
| OMPL | BSD | planificateurs par échantillons, pour comparer | 4 |
| TOPP-RA | MIT | temps minimal le long d'un chemin | 4 |
| ur_rtde | MIT | liaison avec les contrôleurs UR | 7 |

Revérifiez chaque licence à l'ajout de la bibliothèque, et inscrivez-la
dans les crédits.

## ⏱ Chemin court

Avec seulement quelques semaines, les phases 0, 1, 3 et 4 (environ cinq
semaines) donnent un robot qui bouge sans à-coups, refuse un mouvement en
collision, et contourne un obstacle avec le même mouvement à chaque run.
La phase 2 vient ensuite pour les bras industriels. La phase 5 est la
plus longue et la plus proche d'un produit à base de caméra.
