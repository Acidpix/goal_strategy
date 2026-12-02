# Recalage sur bordures

Avant le match, le robot peut corriger sa position en venant toucher les bordures de la table, dos
au mur. Sans recalage, il se croit à sa pose de départ. Avec un recalage : il exécute la
**séquence** de recalage, revient à sa pose de départ et attend la tirette.

- [1. Au match, sur l'IHM](#1-au-match-sur-lihm)
- [2. En simulation](#2-en-simulation)
- [3. Modifier le recalage, pas à pas](#3-modifier-le-recalage-pas-à-pas)
- [4. Écrire une séquence](#4-écrire-une-séquence)
- [5. Changer la pose de départ](#5-changer-la-pose-de-départ)
- [6. Paramètres](#6-paramètres)
- [7. À mesurer sur le vrai robot](#7-à-mesurer-sur-le-vrai-robot)
- [8. Dépannage](#8-dépannage)
- [9. Comment ça marche](#9-comment-ça-marche)

---

## 1. Au match, sur l'IHM

Le robot démarre **sans tirette** : la pile ROS est lancée une fois, au démarrage du Raspberry.
Insérer la tirette ne relance plus ROS.

### Déroulé

1. Allumer le robot. Le bandeau passe à **TIRETTE EN ATTENTE** (jaune, clignotant). Les menus
   restent utilisables.
2. Vérifier la couleur sur la page **Prépa** (« COULEUR LUE PAR LE ROBOT »). Si elle est fausse :
   changer l'interrupteur, puis **RESTART COLOR** (la couleur n'est lue qu'au lancement de ROS).
3. *(Facultatif)* Recalage, onglet **Recalage** :
   1. poser le robot dans le cercle vert de la carte, flèche = avant du robot. Quelques
      centimètres et quelques degrés d'écart suffisent : la séquence les corrige ;
   2. **LANCER LE RECALAGE**. Le robot bouge tout de suite, avec ou sans tirette ;
   3. à la fin, il est revenu à sa pose de départ et le bandeau indique « recalé ».
4. Insérer la tirette : **INITIALISATION…** (les pinces bougent), puis **ROBOT PRÊT** (vert).
5. Retirer la tirette : le match démarre.

Entre deux matchs : **RESTART COLOR** (pile neuve, chrono et recalage remis à zéro).

### Le bandeau

| Bandeau | Signification |
|---|---|
| ROBOT DÉMARRE… (gris) | Pas de nouvelles de `goal_strat` depuis 3 s : ROS démarre, ou est planté |
| TIRETTE EN ATTENTE (jaune clignotant) | Prêt à recevoir la tirette ; recalage possible |
| INITIALISATION… (bleu) | Tirette insérée, initialisation des pinces. **Ne pas retirer la tirette** : le match partirait à la fin de l'initialisation, chrono déjà lancé |
| RECALAGE EN COURS — étape (bleu) | Séquence en cours, étape affichée (ex. `2/3 wall Y_MIN 0.10`, la dernière étant toujours le retour au départ) |
| ROBOT PRÊT (vert) | Tirette insérée, initialisation faite, aucun diagnostic ROS en erreur |
| PAS PRÊT : cause (rouge) | Recalage échoué (cause complète sur l'onglet Recalage), ou diagnostic ROS en erreur. Le match reste possible |
| MATCH EN COURS | Tirette retirée. RESTART COLOR et recalage sont bloqués |
| MATCH TERMINÉ — RESTART COLOR | Relancer la pile avant le match suivant |

« recalé » s'ajoute après un recalage réussi. Un recalage **raté** reste affiché, même après
l'insertion de la tirette, jusqu'au prochain recalage réussi : le robot n'est peut-être plus à sa
pose de départ.

### RESTART COLOR

Même bouton qu'avant (page Prépa, en bas à droite), avec une confirmation. Il fait
`sudo systemctl restart krabi_color` : couleur relue, pose de départ, recalage et chrono remis à
zéro. Il est **bloqué pendant un match**, sauf si le robot ne répond plus.

Même effet avec le **bouton de relance** du robot (GPIO 12, broche 32), à tenir **2 s**. Ce bouton
ne sait pas si un match est en cours : l'appui long évite une relance accidentelle.

---

## 2. En simulation

Par défaut, le match démarre tout seul, comme avant : la tirette simulée est insérée à 9 s et
retirée à 14 s. Pour essayer le recalage, il faut piloter la tirette à la main avec
`auto_start:=False` : elle démarre alors **absente**, comme sur le robot.

```bash
krabiRunAndSimu gz_world:=table2026Full.world auto_start:=False   # alias du README de krabi
# Recalage :
ros2 service call /krabi_ns/start_recalage std_srvs/srv/Trigger
# Tirette :
ros2 service call /krabi_ns/insert_tirette std_srvs/srv/Trigger
ros2 service call /krabi_ns/start_match std_srvs/srv/Trigger
# État et pose où poser le robot (ce que lit l'IHM) :
ros2 topic echo /krabi_ns/pre_match_state
ros2 topic echo --qos-durability transient_local /krabi_ns/recalage_pose
```

- `recalage_file:=/chemin/vers/recalage.yaml` : essayer un autre fichier sans toucher au fichier
  livré.
- L'IHM marche aussi face à la simu : `python3 krabi_gui.py --simu` dans `krabi_gui/krabi_gui`.

---

## 3. Modifier le recalage, pas à pas

Le recalage est décrit dans [`config/recalage_2026.yaml`](../config/recalage_2026.yaml), lu au
démarrage de `goal_strat`. **Pas besoin de recompiler** si le workspace est compilé avec
`--symlink-install` ; sinon `colcon build --packages-select goal_strategy` (quelques secondes).
L'IHM reçoit du robot la pose à afficher : rien à changer côté IHM.

```yaml
settings:                 # facultatif : réglages (partie 6), valeur par défaut si absents
  push_timeout: 5.0
pose: launch              # où on pose le robot (facultatif, « launch » par défaut)
sequence:                 # côté BLEU
  - wall X_MIN 0.10
  - wall Y_MIN 0.10
sequence_yellow:          # facultatif : sinon, la symétrie de « sequence »
  - wall Y_MIN 0.10
  - wall X_MAX 0.10
```

1. **Choisir où poser le robot.** `pose: launch` = à sa pose de départ (§5). Sinon
   `pose: x y cap`, côté bleu. Repère `map` : origine au centre de la table, x de −1,5 (côté bleu)
   à +1,5, y de −1 à +1. Cap en degrés : 0 = vers +x, 90 = vers +y. Le robot doit pouvoir y être
   posé à la main en quelques secondes.
2. **Écrire la séquence** (§4) : en général deux murs. Le retour à la pose de départ est ajouté
   automatiquement à la fin.
3. **Le jaune est automatique** : symétrie x → −x, X_MIN ↔ X_MAX, cap θ → 180° − θ. Si la
   symétrie ne convient pas, écrire `pose_yellow:` et/ou `sequence_yellow:`, en coordonnées
   jaunes.
4. **Lancer `goal_strat` et lire ses logs** : le nombre d'étapes, ou la raison pour laquelle le
   recalage est indisponible. Cette raison est aussi la réponse au bouton de l'IHM.
5. **Essayer en simu, dans les deux couleurs** (§4, « Vérifier »).

Le fichier est lu strictement : champ ou réglage inconnu, réglage hors de ses bornes, étape
inconnue, coordonnée hors de la table (|x| > 1,40 ou |y| > 0,90), dégagement hors de 0–1 m ou
séquence sans mur → recalage indisponible. Le reste du robot fonctionne normalement.

---

## 4. Écrire une séquence

### Étapes

| Étape | Effet |
|---|---|
| `wall <MUR> <dégagement>` | S'oriente dos au mur, recule jusqu'au contact, corrige **le cap et une coordonnée** (x pour X_MIN/X_MAX, y pour Y_MIN/Y_MAX), puis s'écarte du mur de `dégagement` mètres (arrêt à 2 cm près : 0,10 donne 8 à 10 cm) |
| `wall <MUR> <dégagement> front` | Idem, mais face au mur : contact par l'avant (`contact_offset_front`) |
| `goto <x> <y>` | Va au point en ligne droite, en avant ou en arrière |
| `rotate <degrés>` | S'oriente (cap absolu), sur place |

MUR : `X_MIN` (x = −1,5, côté bleu), `X_MAX` (x = +1,5), `Y_MIN` (y = −1), `Y_MAX` (y = +1). Après
la dernière étape, le robot revient à sa pose de départ et s'oriente. Si une étape échoue, il
s'arrête sur place et n'exécute pas la suite.

### Règles

- **Il n'y a pas d'évitement automatique** : le robot va en ligne droite. Les éléments de jeu
  peuvent être retirés à la main pendant le temps de préparation : la séquence n'est pas obligée
  de les contourner.
- **Les obstacles du lidar s'appliquent**, y compris les éléments fixes du terrain déclarés dans
  `lidar_strategy`. Core freine puis s'arrête si l'un d'eux est **devant** le robot. Pendant la
  **poussée** contre le mur, les obstacles sont ignorés ; pendant les autres déplacements, une
  personne ou un objet près du robot l'arrête (sans danger : l'étape échoue).
- **Laisser de la place pour pivoter.** Le robot pivote avant chaque mur et en fin de trajet.
- **Deux murs perpendiculaires** pour corriger x, y et le cap. Un seul mur ne corrige qu'une
  coordonnée.
- **Moins de mouvements = moins de risques** : choisir l'ordre des murs selon le cap de départ
  (c'est pourquoi le fichier livré a une `sequence_yellow`).
- **Dégagement** : assez grand pour pivoter loin d'un coin ; plus si une étape suivante passe
  près du mur.

### Vérifier en simulation

```bash
krabiRunAndSimu gz_world:=table2026Full.world recalage_file:=$PWD/mon_recalage.yaml   # isBlue:=False pour le jaune
# Poser le robot (gz) à la pose de recalage, avec quelques cm d'écart, puis :
ros2 service call /krabi_ns/start_recalage std_srvs/srv/Trigger
ros2 topic echo /krabi_ns/pre_match_state
```

À regarder : bandeau / `pre_match_state` qui finit en `recalé`, robot revenu au départ. Tester
**bleu et jaune**. Voir §8 si le lidar simulé arrête le robot sans raison.

---

## 5. Changer la pose de départ

La pose de départ est celle où le robot est posé pour le match, et celle où le recalage le ramène.

- **Vrai robot** : `start_ros_color.py` (dépôt `krabi-startscripts`), variables `xPos`, `yPos`,
  `zRot` pour chaque couleur. Elle est passée au launch (`xRobotPos`, `yRobotPos`,
  `zRobotOrientation`) et sert à `map_odom_publisher` et à `goal_strat` (`start_pose.*`).
- **Simu** : mêmes arguments sur la ligne de commande (`xRobotPos:=…`).
- La pose donnée est celle du **centre de l'axe des roues** : elle dépend de la distance entre cet
  axe et la face du robot qui sert de référence pour le placer.
- Avec `pose: launch`, le recalage suit automatiquement la pose de départ.
- Changer de couleur ou de pose demande de relancer ROS (RESTART COLOR).

---

## 6. Paramètres

Réglages du recalage, dans la section `settings` du fichier (facultatifs, modifiables sans
recompiler) :

| Réglage | Défaut | Rôle |
|---|---|---|
| `contact_offset_back` | 0,104 m | Axe des roues → face arrière (contact, mesuré) |
| `contact_offset_front` | 0,1195 m | Axe des roues → face avant (contact `front`, pas remesuré) |
| `still_dist` | 0,002 m | Déplacement maximal pour « immobile » |
| `still_time` | 0,3 s | Durée d'immobilité = contact |
| `min_push_dist` | 0,02 m | Déplacement minimal avant d'accepter un contact (un robot qui ne démarre pas est immobile sans être au mur) |
| `settle_time` | 0,2 s | Poussée prolongée après le contact |
| `push_timeout` | 5 s | Durée maximale de poussée |
| `align_timeout` | 5 s | Durée maximale d'une rotation |
| `max_correction_dist` | 0,15 m | Correction refusée au-delà (mauvais mur, objet, robot mal posé) |
| `max_correction_angle` | 20° | Idem pour le cap (en degrés) |
| `service_timeout` | 1 s | Attente des services `correct_pose`, `enable_pre_match_motion` |

Paramètres ROS de `goal_strat` (namespace `krabi_ns`), passés par
[`launch/goal_strat_launch.py`](../launch/goal_strat_launch.py) :

| Paramètre | Défaut | Rôle |
|---|---|---|
| `recalage.file` | `config/recalage_2026.yaml` | Fichier du recalage (argument de launch `recalage_file`) |
| `recalage.use_lidar_loc` | `false` | Vrai : AMCL publie `map → odom`, recalage refusé |
| `start_pose.x / y / theta` | `xRobotPos`… | Pose de départ, où le recalage ramène le robot |

`main_strat` (Core) :

| Paramètre | Défaut | Rôle |
|---|---|---|
| `recalageCmdVel` | 0 (robot), 0,1 (simu) | Vitesse de poussée en simu. Sur le robot, la poussée est un PWM fixe à courant limité (`core.cpp`) |
| *(constante)* `PRE_MATCH_MOTION_TIMEOUT` | 1 s | Moteurs coupés si `goal_strat` ne commande plus rien avant le match |

---

## 7. À mesurer sur le vrai robot

Rien de tout ceci n'a été essayé sur le vrai robot. Avant le premier essai :

1. **Sens et force de poussée** : le robot recule-t-il bien vers le mur, à une vitesse sûre ?
   (Robot sur cales, puis contre un mur, main sur l'arrêt d'urgence.)
2. **Détection du contact** : l'odométrie s'arrête-t-elle nettement au contact (roues
   d'odométrie distinctes des roues motrices) ? Sinon, ajuster `still_dist` / `still_time` dans le fichier.
3. **Distance axe des roues → arrière** : 104 mm (`contact_offset_back`). Vérifier sur le robot
   complet, pare-chocs compris. Idem pour l'avant (`contact_offset_front`, 119,5 mm noté dans
   `start_ros_color.py`) avant d'utiliser un contact `front`.
4. **Place pour pivoter** : le robot pivote à chaque étape ; vérifier que rien ne touche une
   bordure, y compris avant l'initialisation (le recalage sans tirette ne la lance pas).
5. **Mètre ruban** : après un recalage, comparer la position réelle et la pose affichée (onglet
   Carte). En simu l'écart est de 1 à 2 mm.
6. **Pose de départ** (§5).

---

## 8. Dépannage

| Symptôme | Cause probable |
|---|---|
| `refusé :` suivi d'une erreur sur une étape, un réglage, un champ ou le fichier | Faute dans le YAML (aussi dans les logs de `goal_strat` au démarrage) |
| `refusé : initialisation en cours` / `uniquement avant le match` / `un recalage est déjà en cours` | Attendre la fin, ou RESTART COLOR après un match |
| `refusé : recalage désactivé avec use_lidar_loc` | Lancé avec la localisation lidar (AMCL) |
| `pas de contact avec le mur` | Le robot n'est pas allé jusqu'au mur en 5 s : trop loin, ou bloqué |
| `le robot n'a pas bougé en poussant` | Déjà contre le mur, roues bloquées, PWM trop faible, moteurs non activés |
| `correction refusée, trop grande (… mm, … deg)` | Mauvais mur, robot mal posé (> 15 cm / 20°), ou un objet a arrêté le robot avant le mur |
| `position (x, y) non atteinte (obstacle ?)` / `dégagement du mur impossible` | Obstacle lidar devant : personne, objet, élément fixe du terrain. Revoir le trajet (§4) |
| `rotation impossible` | Robot coincé |
| `odométrie perdue` | Plus de mesure d'odométrie (CAN, carte moteur) |
| `main_strat ne répond pas` / `service correct_pose indisponible` | Nœud planté ou pas encore démarré |
| Onglet Recalage : « Pose pas reçue du robot » | Fichier de recalage faux ou absent, `use_lidar_loc`, ou ROS pas lancé |
| Bandeau gris en permanence | `goal_strat` ne publie pas : ROS pas lancé (`systemctl status krabi_color`) |
| En simu, le robot s'arrête sans obstacle | Sur une machine à GPU virtuel, le lidar simulé renvoie des points fantômes à 20 cm, et Core croit voir un adversaire. Vérifier `ros2 topic echo /krabi_ns/scan_obstacles` robot immobile |
| La tirette simulée ne réagit pas à `insert_tirette` | `krabi_bringup` copie ses scripts : `colcon build --packages-select krabi_bringup` |

---

## 9. Comment ça marche

- **Correction** : plaqué contre un mur, le robot connaît son cap (perpendiculaire au mur) et une
  coordonnée (mur ± 104 mm). `goal_strat` appelle `correct_pose` (`map_odom_publisher`,
  main-strategy), qui ne modifie que `map → odom` : l'odométrie n'est jamais réinitialisée (REP 105).
- **Moteurs avant le match** : `goal_strat` les active par `enable_pre_match_motion` (Core),
  seulement pendant l'action. Core les coupe si `goal_strat` se tait plus d'une seconde.
- **Tirette** : le match ne démarre que sur insérée **puis** retirée (Core et `goal_strat`).
  `krabi_gpio` ne publie « insérée » qu'après 1 s de contact stable : un rebond à l'insertion ne
  lance pas le match. Tirette retirée pendant un recalage : la séquence s'arrête, le match part.
- **IHM** : `pre_match_state` (texte, répété chaque seconde) et `recalage_pose`
  (`geometry_msgs/PoseStamped`), publiés par `goal_strat` ; service `start_recalage`
  (`std_srvs/Trigger`).

| Fichier | Contenu |
|---|---|
| `goal_strategy/config/recalage_2026.yaml` | Réglages, pose et séquence |
| `goal_strategy/src/goal/recalage_sequence.cpp` | Lecture du YAML, symétrie (sans ROS, testé) |
| `goal_strategy/src/goal/recalage.cpp` | Exécution, services, état |
| `main-strategy/src/map_odom_publisher.cpp` | `map → odom`, service `correct_pose` |
| `main-strategy/src/core.cpp` | Mouvement avant match, poussée, coupure à 1 s |
| `krabi_gui` : `pre_match.py`, `banner.py`, `RecalagePage.qml` | Bandeau, onglet Recalage, RESTART COLOR |
| `krabi-startscripts/start_ros.py` | Lancement unique de ROS au démarrage |
| `krabi_bringup/src/tirette.py` | Tirette simulée |
