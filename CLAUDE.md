# MiniPock

Robot mobile R&D du CATIE : base sans ordinateur embarqué (STM32, micro-ROS en
Wi-Fi vers un PC hôte), deux cinématiques (différentielle et holonome), ROS 2
Jazzy, Gazebo Harmonic, Nav2, Cartographer. Ce dépôt contient toute la partie
ROS 2 côté PC hôte ; les firmwares vivent dans des dépôts séparés
(`catie-aq/minipock_zephyr-demo`, `catie-aq/minipock_mbed-rbdc`), les messages
dans le sous-module `minipock_msgs`.

## Paquets

| Paquet | Rôle |
|--------|------|
| `minipock` | Métapaquet pur (aucun fichier installé) |
| `minipock_description` | URDF/xacro des deux cinématiques |
| `minipock_gz` | Mondes Gazebo, lancement de la sim, ponts ROS-Gazebo |
| `minipock_bringup` | Launchs d'entrée `sim.launch.py` et `real.launch.py`, fichiers de flotte (`config/minipocks.yaml` par défaut en sim, `config/minipocks_real.yaml` pour le robot réel), chargement et validation de la config, rendu des paramètres Nav2, localisation de la flotte et empreintes des autres robots pour les costmaps (`fleet_footprints`) ; robot réel : agent micro-ROS, mise en forme odométrie et scan (`raw_data_transformer`) |
| `minipock_navigation/*` | Nav2 (`minipock_navigation2`), Cartographer, téléopération |
| `minipock_fleet_adapter` | Adaptateur Open-RMF (chantier séparé, ne pas toucher hors de ce chantier) |
| `minipock_firmware_updater` | Mise à jour du firmware par ROS ; logique sans ROS ni réseau (versions, découpage en blocs, CRC-8 du firmware) dans `firmware.py`, testée par `test/test_firmware.py` |

## Environnement

Tout se fait dans les images Docker du dépôt (`.devcontainer/Dockerfile`,
cibles `base`, `simulation`, `real`), publiées sur
`ghcr.io/catie-aq/minipock:<version>-<cible>`.

- `scripts/docker-run.sh [--gpu] [--gui] "<commande>"` lance une commande dans
  l'image `simulation` avec le dépôt monté sur `/workspaces/src/minipock` et un
  espace de travail colcon (`build/`, `install/`, `log/`) sur `/workspaces` :
  `$MINIPOCK_WS`, par défaut `../ws` à côté du dépôt (un `MINIPOCK_WS` par
  worktree). `--gpu` active le GPU NVIDIA, `--gui` l'affichage X11 (RViz,
  GUI de Gazebo). Avec les deux, le script pose les variables PRIME offload
  (`__NV_PRIME_RENDER_OFFLOAD`, `__GLX_VENDOR_LIBRARY_NAME`) : sur un portable
  hybride, l'écran est piloté par le GPU intégré et, sans elles, Gazebo GUI
  reste bloqué au démarrage (serveur muet, robots jamais créés).
  Image : `IMAGE`, par défaut `ghcr.io/catie-aq/minipock:<version>-simulation`
  (version de `minipock/package.xml`), `minipock:dev-simulation` après un build
  local. Chaque dépôt ou worktree reçoit son `ROS_DOMAIN_ID` et son
  `GZ_PARTITION`, découverte limitée à localhost. `scripts/gate.sh [<ref>]`
  rejoue la CI sur un commit (export propre, pre-commit sans sous-module,
  build, tests unitaires). Les scripts passent `shellcheck` (pre-commit).
- Compiler avec `--merge-install` : `minipock_gz/launch/world.launch.py` ajoute
  à `GZ_SIM_RESOURCE_PATH` le dossier `share` qui contient `minipock_description`,
  et les URI `model://minipock_gz/...` et `package://minipock_gz/...` des mondes
  supposent que `minipock_gz` y est aussi (un `install/share` unique). L'image ne
  pose pas `GZ_SIM_RESOURCE_PATH` : les mondes se chargent aussi hors du
  conteneur. Pas de chemin absolu dans un monde (`test_worlds.py`).
- Sans écran ni GPU (CI, conteneur sans `/dev/dri`) : `LIBGL_ALWAYS_SOFTWARE=1`
  et `gz sim -s --headless-rendering`. Le LiDAR simulé (`gpu_lidar`) tourne
  alors en rendu logiciel, plus lentement que le temps réel.
- `minipock_description/launch/description.launch.py` prend, en plus de
  `namespace`, `mode` et `use_sim_time`, l'argument propre à la sim
  `sim_index` (rang du robot dans la flotte, 0 à 17, unique par simulation).
  L'origine du `gpu_lidar` est dans le maillage du
  LD19 : son visuel porte le bit de visibilité Gazebo `1 << (2 + sim_index)`,
  que le masque du LiDAR du même robot exclut. Chaque LiDAR ignore ainsi son
  propre boîtier mais voit celui des autres robots ; deux robots au même
  `sim_index` ne voient pas leurs LD19 respectifs. Le launch d'entrée
  `sim.launch.py` fournit un `sim_index` unique par robot (son rang dans
  `robots` du fichier de flotte) et refuse une flotte de plus de 18 robots ;
  en réel, `sim_index` reste à son défaut, sans effet. Aucune pièce du châssis
  ne coupe le plan du LiDAR (`test_scan_plane_clear_of_robot_body`) : l'absence
  de filtre d'empreinte repose sur la hauteur de l'URDF, à confirmer sur le
  robot réel.
- Garde au sol (`minipock_description/test/test_urdf.py`) : bas des roues à
  0,0975 m sous `base_link` (plan de contact), collision du châssis 1 cm
  au-dessus. Le différentiel a deux patins sans frottement, avant et arrière,
  1,5 mm au-dessus du plan comme les patins PLA du robot réel : il penche de
  0,7° au plus et le châssis ne frotte jamais le sol. `minipock_gz` pose le
  robot 2,5 mm au-dessus du sol (`SPAWN_HEIGHT`, `test_spawn_height.py`) : plus
  bas, roues et châssis démarrent dans le maillage du sol et y restent
  enfoncés, et le frottement du châssis absorbe les petites consignes de
  `VelocityControl` (holonome à l'arrêt).
- Écart connu de la sim : l'odométrie holonome (`OdometryPublisher` de gz-sim)
  part de l'origine du monde, alors que le firmware part de zéro (les options de
  décalage n'existent qu'après gz-sim 8.11.0). Sans effet sur Nav2, qui corrige
  par `map -> odom`.
- `ROS_DOMAIN_ID` : 10 sur le réseau du robot. Pour un test local, prendre un
  autre domaine et `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` pour ne pas
  parler aux robots réels.

```bash
colcon build --symlink-install --merge-install
```

Simulation de la flotte (monde, robots, localisation, Nav2, RViz) :

```bash
ros2 launch minipock_bringup sim.launch.py [config:=<fichier>] [headless:=true] [rviz:=false] [slam:=true]
```

Flotte réelle (agent micro-ROS, mise en forme des données, localisation, Nav2) :

```bash
ros2 launch minipock_bringup real.launch.py [config:=<fichier>] [rviz:=true] [slam:=true]
```

- `config:=` : chemin, ou nom d'un fichier de `minipock_bringup/config`
  (défaut `minipocks.yaml` en sim, `minipocks_real.yaml` en réel). Le fichier
  est lu une fois par le launch d'entrée, qui inclut pour chaque robot
  `minipock_description/launch/description.launch.py`, puis
  `minipock_gz/launch/robot.launch.py` (sim) ou
  `minipock_bringup/launch/robot.launch.py` (réel), puis
  `minipock_navigation2/launch/robot.launch.py`.
- Fast DDS : les deux launchs donnent à tous les nœuds le profil
  `minipock_bringup/config/fastdds.xml` (`launch_args.fastdds_profile`, variable
  `FASTRTPS_DEFAULT_PROFILES_FILE`, gardée si elle est déjà posée). Il rend
  dynamique le nombre de tampons d'envoi : fixe par défaut, il provoque un
  interblocage dans les conteneurs Nav2 sous charge CPU, et le robot garde sa
  dernière consigne (mesures dans
  `docs/superpowers/specs/2026-11-25-nav2-tuning.md`, « Gel de Nav2 »). Un
  lancement hors de ces deux launchs doit poser la variable lui-même.
- `use_sim_time` n'est pas dans le fichier de flotte : le launch d'entrée le
  fixe (`true` en sim, `false` en réel) par `SetParameter` pour tous les nœuds,
  et le passe aussi aux launchs par robot.
- RViz : `minipock_navigation2/rviz/<rviz>.rviz`, `<rviz>` étant le champ du
  fichier de flotte (`fleet` dans les deux fichiers livrés).
- `slam:=true` (sim et réel) : Cartographer construit la carte à la place du
  `map_server` et des AMCL (voir « Navigation ») ; le champ `map` du fichier de
  flotte est alors ignoré. Un seul robot dans la flotte, sinon le launch
  s'arrête sur une erreur qui le dit.

Nav2 d'un robot (localisation lancée à part, voir « Navigation ») :

```bash
ros2 launch minipock_navigation2 robot.launch.py namespace:=minipock_0 params_file:=<fichier rendu> use_sim_time:=true
```

Cartographer pour un robot (carte sur `/minipock_0/map`, ou sur le topic de
`map_topic:=`) :

```bash
ros2 launch minipock_cartographer cartographer.launch.py namespace:=minipock_0 use_sim_time:=true
```

## Mondes de simulation

- Mondes dans `minipock_gz/worlds/` (argument `world` de `world.launch.py`, sans
  `.sdf`, défaut `office`) : `office` (défaut de `minipocks.yaml`, bureaux
  meublés tirés de `husarion_office` de Husarion), `empty_room_world`,
  `minipock_world`. Cartes Nav2 dans
  `minipock_navigation/minipock_navigation2/map/` : `office` pour `office`,
  `empty_room_map` pour `empty_room_world`, `catie` (locaux, robot réel) ;
  `minipock_world` n'a pas de carte. `load_config` vérifie que le monde, la
  carte et la config RViz du fichier de flotte existent et, sinon, lève une
  `ConfigError` qui liste les noms installés.
- Le monde `office` ne charge rien par le réseau : ses modèles sont copiés dans
  `minipock_gz/models/` (ajouté à `GZ_SIM_RESOURCE_PATH` par `world.launch.py`).
  Origine et licence de chaque modèle dans `minipock_gz/worlds/ATTRIBUTION.md`,
  vérifiées par `minipock_gz/test/test_office_world.py` : tout modèle ajouté
  doit y figurer. Pas d'URI `https://fuel...` dans `office` ni `empty_room_world`
  (`test_worlds.py`). `minipock_world` est l'ancien monde : il charge ses
  modèles depuis Fuel (réseau requis) et n'est plus le défaut.
- `office` diffère de `husarion_office` par quelques meubles déplacés (aucun
  ajouté ni retiré) pour qu'un robot de 0,34 m passe avec de la marge : cuisine
  de la salle nord-est 0,55 m plus au nord, îlot de bureaux de la salle sud-est
  devenu un bureau contre le mur sud, chaises rentrées. Passage le plus étroit
  de la carte : une porte de 0,65 m.
- Les collisions des meubles ne suivent pas leur visuel : une chaise de bureau
  (`DeskChair`) a pour collision un cylindre de 0,33 m de rayon, dans la carte,
  alors que le LiDAR (à 0,1475 m du sol) ne voit que ses pieds à moins de
  0,18 m du centre ; les roulettes vont jusqu'à 0,34 m au sol.
- Positions de départ de `minipocks.yaml` : dans l'open space, cellules libres
  dans un rayon de 0,25 m (testé sur la carte).
- `world_to_map.py` : la cellule i de la carte couvre
  `[origin + i·res, origin + (i+1)·res)` et une cellule est occupée dès qu'un
  obstacle la touche (les vitres de 1 cm restent dans la carte). Pas de
  décalage d'une demi-cellule (`test_world_to_map.py`) : avec, chaque obstacle
  glissait vers -x et -y et l'AMCL se recalait à plusieurs centimètres de la
  position réelle.
- Après toute modification du monde, régénérer la carte (sur l'hôte, depuis la
  racine du dépôt) ; `--z-max` = hauteur du LiDAR au-dessus du sol (0,1475 m :
  `lidar_link` à 0,05 m au-dessus de `base_link`, bas des roues à 0,0975 m en
  dessous, d'après l'URDF) + 0,05 m :

```bash
uv run minipock_gz/scripts/world_to_map.py --world minipock_gz/worlds/office.sdf \
  --models minipock_gz/models --z-min 0.02 --z-max 0.1975 --resolution 0.05 \
  --out minipock_navigation/minipock_navigation2/map/office
```

## Conventions ROS

- Un robot = un namespace `minipock_<id>` (`<id>` = clé de `fleet` dans la config).
- Toutes les frames d'un robot sont préfixées par son namespace
  (`minipock_0/base_footprint`, `minipock_0/odom`, `minipock_0/lidar_link`) et
  publiées sur le `/tf` global ; la frame `map` est commune à la flotte. Ce choix
  garde un seul arbre TF pour RViz, Open-RMF et la cartographie multi-robot.
- Arbre par robot : `map → minipock_<id>/odom → minipock_<id>/base_footprint →
  minipock_<id>/base_link → …`, avec un seul publieur par transformation.
- Topics relatifs au namespace : `cmd_vel`, `odom`, `scan`, `joint_states`.
- QoS : `scan` et `odom` sont publiés en profil capteur (`SENSOR_DATA` :
  best effort, volatile, profondeur 5) en sim comme en réel. En sim, le pont
  `ros_gz_bridge` d'un robot est configuré par un fichier YAML généré au
  lancement (`minipock_gz.bridges.write_config`, champ `qos_profile`), les
  arguments en ligne de commande ne portant pas de QoS (`test_bridges.py`). Tout
  abonné de `scan` et `odom` doit accepter un publieur best effort : vérifié en
  sim avec `ros2 topic info -v` pour AMCL, les deux costmaps,
  `collision_monitor`, `controller_server`, `bt_navigator` et
  `cartographer_node`, tous abonnés en best effort.
- Sim et réel exposent les mêmes topics et frames : un nœud ne doit pas savoir
  s'il tourne en simulation, hors `use_sim_time`.

## Navigation

- Une seule carte pour la flotte : un `map_server` global publie `/map` (frame
  `map`) ; chaque robot a son AMCL (`/<ns>/amcl`, `map_topic: /map`). Ces
  actions viennent de `minipock_bringup.localization.localization_actions`.
- Mode SLAM (`slam:=true`, `minipock_bringup.localization.slam_actions`) : pour
  l'unique robot, `cartographer.launch.py` avec `map_topic:=/map` ; ni
  `map_server` ni AMCL. Cartographer publie `/map` (fiable, transient local,
  compatible avec la couche statique du costmap global) et
  `map → <ns>/odom` ; Nav2 navigue sur cette carte, qui grandit. Le repère `map`
  part de la pose de départ du robot, pas de l'origine du monde : les buts se
  donnent dans ce repère. Plusieurs robots : refus (`ValueError`), la
  cartographie collective est un autre chantier. `test_slam_launch.py` vérifie
  les actions générées par les deux launchs d'entrée ; vérifié en sim (un
  robot, `empty_room_world`, but atteint à 2 m sur la carte en construction).
- Un gestionnaire de cycle de vie par namespace, bond actif :
  `lifecycle_manager_map` (racine) pour `map_server`,
  `<ns>/lifecycle_manager_localization` pour l'AMCL du robot. Un gestionnaire
  ne crée de bond qu'avec les serveurs de son namespace (le serveur publie sur
  `<ns>/bond` sous son nom court).
- Le reste de Nav2 vient de `nav2_bringup/launch/navigation_launch.py`, inclus
  par `minipock_navigation2/launch/robot.launch.py` sous le namespace du robot.
  `SetRemap('/tf', '/tf')` et `SetRemap('/tf_static', '/tf_static')` avant
  l'include annulent ses remaps vers `tf` : tout reste sur le `/tf` global.
  Même chose pour AMCL et Cartographer.
- Paramètres Nav2 en couches, fusionnés au lancement par
  `minipock_bringup.nav2_params.render_params_file` :
  `minipock_navigation2/param/common.yaml`, puis la surcouche de la cinématique
  (`differential.yaml` ou `holonomic.yaml`), puis, sur le robot réel seulement,
  le profil prudent `real_<mode>.yaml` (argument `profile` de
  `render_params_file`, couche fixe de `real.launch.py`, jamais appliquée par
  `sim.launch.py`), puis le champ optionnel `nav2_params` du robot dans le
  fichier de flotte (chemin, ou nom d'un fichier de
  `minipock_navigation2/param`). `load_config` résout un chemin relatif
  depuis le dossier du fichier de flotte, non depuis le dossier de lancement ;
  un nom sans `/` désigne le fichier voisin du fichier de flotte s'il existe,
  sinon un fichier de `param`. Les dictionnaires sont fusionnés, une liste
  de la surcouche remplace celle du dessous. Marqueurs remplacés :
  `<robot_namespace>`, `<x>`, `<y>`, `<yaw>` (pose initiale AMCL).
- Clés racine sans namespace (`amcl:`, `controller_server:`…) : le launch les
  range sous le namespace du robot. Topics relatifs (`scan`, `odom`), sauf ceux
  des costmaps, absolus (`/<robot_namespace>/scan`), et la carte `/map`.
- Aucune vitesse ni accélération de Nav2 ne dépasse les limites du firmware
  (2 m/s, 0,7 m/s², décélération 3,4 m/s², 3π rad/s, π rad/s²) ; les tests de
  `minipock_bringup` le vérifient. MPPI, velocity smoother et behavior server
  partagent les mêmes limites.
- MPPI : `ax_min = -ax_max` et `ay_min = -ay_max`
  (`test_mppi_acceleration_symmetric`). MPPI borne chaque commande tirée à
  `[v + ax_min·dt, v + ax_max·dt]` autour de la vitesse mesurée `v` ; avec une
  décélération plus forte que l'accélération, la moyenne retombe sous `v` à
  chaque cycle et le robot reste à l'arrêt (« Failed to make progress »).
- Velocity smoother en boucle ouverte (`test_velocity_smoother_open_loop`) :
  en boucle fermée, sa sortie est la vitesse mesurée plus une variation
  bornée, jamais ramenée sous `max_velocity`. L'`OdometryPublisher` de gz-sim
  8.11 (holonome) publie environ 62 rad/s pendant 0,1 s chaque fois que le cap
  passe -2π/3 (changement de signe du quaternion de la physique) : en boucle
  fermée le robot recevait jusqu'à 50 rad/s.
- AMCL (`test_amcl_localization_settings`) : `alpha4` (bruit de translation
  par radian de rotation, appliqué en long et en travers par le modèle omni) à
  0,02 au lieu de 0,2, et les 132 points du scan (`max_beams`). En simulation
  seulement (odométrie exacte, LiDAR à 0,01 m de bruit) : modèle
  `likelihood_field_prob`, `sigma_hit` 0,1, mise à jour tous les 0,1 m ou
  0,1 rad, autres bruits d'odométrie à 0,05. Le modèle `likelihood_field`
  additionne les pz³ des faisceaux au lieu de les multiplier : un décalage qui
  enfonce les points du scan dans les meubles pleins de la carte ne coûte presque
  rien, et l'estimation dérivait jusqu'à 1,0 m dans le bureau (couloir ouest).
  Erreur mesurée par le banc après réglage : 0,07 m au plus, dont un décalage
  constant d'environ (-0,03 ; -0,04) m (nav2_amcl arrondit un point au coin de
  cellule le plus proche). Tolérance de but `xy_goal_tolerance` 0,15 m, au-dessus
  de cette erreur. Le profil réel garde les valeurs prudentes (voir « Robot
  réel »).
- Holonome (`holonomic.yaml`, `test_holonomic_critics_without_heading_preference`) :
  MPPI sans `PreferForwardCritic` ni `PathAngleCritic`, avec `TwirlingCritic` ;
  il se déplace de côté ou en arrière sans tourner (dérive de cap 0,08 rad sur
  1 m latéral, 0,65 rad avant). Plus rapide que le différentiel : 0,75 m/s en x
  et en y, 2,0 rad/s, `vx_std` et `vy_std` 0,3 (avec 0,2, MPPI ne commandait
  jamais plus de 0,53 m/s, quel que soit `vx_max`), costmap local de 7 m. Le
  différentiel reste à 0,5 m/s : plus lent et plus de recoveries à 0,75 m/s.
  Distance d'arrêt à la vitesse max (0,35 s de réaction, freinage à `ax_min`)
  sous la portée où les 132 rayons du LD19 sont à moins de 5 cm (1,05 m) et
  sous la demi-largeur du costmap local (`test_stopping_distance_within_lidar_reach`).
- Costmap local et horizon de MPPI (`test_mppi_horizon_within_local_costmap`,
  profils de simulation et réel) : `CostCritic` compte comme une collision un
  point de trajectoire hors du costmap local, qui ne suit pas l'inconnu. La
  demi-largeur couvre l'horizon (`time_steps` × `model_dt` = 2,8 s) à la
  vitesse max en x et en y à la fois, plus la distance parcourue entre deux
  mises à jour (5 Hz) et une cellule : 4 m pour le différentiel (1,4 m à
  0,5 m/s), 7 m pour l'holonome (2,97 m à 0,75 m/s en x et en y ; avec 4 m, les
  trajectoires à pleine vitesse sortaient du costmap et étaient écartées).
- Banc de réglage `nav_benchmark` (`minipock_bringup`) : lance une suite de
  buts par robot et écrit un tableau Markdown (succès, durée simulée, chemin
  parcouru rapporté à la distance couverte, dégagement minimal tiré du scan,
  changements de signe de `wz` à moins de 0,5 m du but, dérive de cap des
  buts `keep_yaw`, erreur finale). Il sort en erreur si `/clock` n'arrive pas
  en 30 s, si la pose vraie d'un robot n'arrive pas en 30 s (vérité terrain
  demandée, voir plus bas ; erreurs de `gz topic` affichées), si un serveur
  d'action manque ou si une ligne manque. Buts et flotte
  dans `minipock_bringup/test/data/benchmark_goals.yaml` et `benchmark_fleet.yaml`
  (monde `empty_room_world`), et `benchmark_office_goals.yaml` et
  `benchmark_office_fleet.yaml` (monde `office` : portes de 0,65 à 0,95 m, salles
  nord, nord-est, nord-ouest, est et sud-est, parcours de démo) ; mesures et
  raisons des réglages dans `docs/superpowers/specs/2026-11-25-nav2-tuning.md`.
- En simulation, `-p ground_truth_topic:=/world/<monde>/dynamic_pose/info
  -p map_yaml:=<carte>.yaml` ajoute la vérité terrain (`ground_truth.py`, poses
  lues par `gz topic -e --json-output`, `ros_gz_bridge` perdant les noms des
  modèles) : recoveries, dégagement vrai (disque de 0,17 m à la pose Gazebo
  contre les cellules occupées de la carte, voit les contacts sous le plan du
  LiDAR), distance aux autres robots, erreur de localisation (pose TF comparée
  à la pose vraie au même instant ; « - » si aucune pose vraie n'est tombée à
  moins de 0,05 s d'une pose localisée). `-p trace_file:=<csv>` écrit tous
  les 0,1 s la pose vraie, ses dégagements et la pose localisée.

```bash
ros2 launch minipock_bringup sim.launch.py headless:=true rviz:=false \
  config:=<src>/minipock_bringup/test/data/benchmark_fleet.yaml
ros2 run minipock_bringup nav_benchmark --ros-args -p use_sim_time:=true \
  -p "robots:=[minipock_0, minipock_1]" \
  -p goals_file:=<src>/minipock_bringup/test/data/benchmark_goals.yaml -p repeat:=3
```

- Empreintes des autres robots : le LiDAR d'un robot ne voit d'un autre
  MiniPock que le boîtier du LD19 (environ 8 cm), le châssis étant sous le
  plan du scan. Chaque robot lance `fleet_footprints` (`minipock_bringup`,
  ajouté par `sim.launch.py` et `real.launch.py` avec la liste des namespaces
  de la flotte, `launch_args.fleet_footprints_node`). Le nœud lit sur le `/tf`
  global la pose (`map`) de chaque autre robot et publie à 10 Hz, dans le
  repère `<ns>/base_footprint` : `<ns>/fleet_footprints` (`PointCloud2`,
  disques pleins de 0,25 m de rayon, 0,17 m plus 0,08 m de marge, à la position
  de chaque autre robot et le long de son trajet sur 1 s, paramètre
  `lookahead`) et `<ns>/fleet_clearing` (`LaserScan`, un tour complet de 3600
  rayons de 22 m). Le trajet prolonge la vitesse lue sur l'odométrie (TF
  `<ns>/odom -> <ns>/base_footprint`, écart sur 0,2 s) et s'arrête à 0,5 m du
  robot qui évite, sinon MPPI n'a plus de trajectoire libre. Quand ce trajet
  bouche un passage, le plan global échoue une fois (une recovery) et le robot
  attend que l'autre passe. Les points sont à 0,1 m de hauteur
  (`CLOUD_HEIGHT`) et non à 0 : `ObstacleLayer` jette les points sous
  `min_obstacle_height` (0 par défaut), et la pose de l'holonome est environ
  1 µm sous la carte. La couche `fleet_layer` des deux costmaps (`ObstacleLayer`, avant
  l'inflation) marque les disques jusqu'à 20 m et efface par ces rayons
  (21,5 m, raytrace seul) : couche à part, pour que ses rayons n'effacent pas
  ce que le scan a marqué. Un disque marqué à une mise à jour est effacé à la
  suivante, le robot ayant parcouru moins de 1,5 m entre les deux
  (`test_costmaps_see_the_other_robots`). Un robot dont la pose a plus de 1 s
  d'écart avec celle du robot est ignoré, avec un avertissement dans les logs.
  Banc de croisement :
  `benchmark_crossing_goals.yaml` et `benchmark_crossing_fleet.yaml` (salle
  vide, les deux robots échangent leurs places face à face, puis reviennent).
  Mesures dans `docs/superpowers/specs/2026-11-25-nav2-tuning.md`.
- `docking_server` (géré par `navigation_launch.py`) a un plugin
  `SimpleNonChargingDock` et aucun dock : il s'active sans servir.
- `minipock_navigation2/rviz/fleet.rviz` montre `minipock_0` et `minipock_1`
  (un groupe d'affichages par robot) : à compléter pour une flotte plus grande.
- Cartographer : `cartographer.launch.py namespace:=<ns>` génère le lua (et la
  config RViz) avec le namespace à la place de `__NS__` ; il ne publie que
  `map → <ns>/odom`.

## Robot réel

- Le firmware publie `odom_raw` (`PoseStamped`) et `scan_raw` (`LaserScan`) en
  micro-ROS (un seul agent UDP, port 8888, lancé par `real.launch.py`).
  `raw_data_transformer` (`minipock_bringup/launch/robot.launch.py`, un par
  namespace) les remet en forme : `odom` (`Odometry`, vitesse calculée dans le
  repère du robot à partir de deux poses successives ; un message dont
  l'horodatage n'avance pas est jeté, avec un avertissement limité à un toutes
  les 5 s : horloge du firmware non synchronisée, et Cartographer s'arrête sur
  deux odométries au même instant ; covariances diagonales modestes et non
  nulles, `POSE_VARIANCES` et `TWIST_VARIANCES` de `odometry.py`, à affiner sur
  le robot), `scan` (horodatage du firmware gardé, frame
  remplacée par le paramètre `scan_frame_id`, défaut `<ns>/lidar_link`, car le
  firmware envoie encore `lds_01_link` ; secteurs assemblés en tours de 360°,
  voir plus bas ; scans vides, `range_max <= range_min`
  ou `angle_max <= angle_min` jetés, Cartographer s'arrêtant sur les premiers ;
  points du robot lui-même mis à 0, voir plus bas) et le seul TF
  `<ns>/odom → <ns>/base_footprint`. `odom` et `scan` sont publiés en QoS
  capteur (`qos_profile_sensor_data`, best effort). Le même launch lance
  `joint_state_publisher` : le firmware ne publie pas l'état des roues.
- L'image `real` compile l'agent micro-ROS (`micro_ros_setup`, `build_agent.sh
  --merge-install`) dans `/workspaces/install` : `micro_ros_agent` n'a pas de
  clé rosdep, d'où `--skip-keys micro_ros_agent` en CI et dans l'image de base.
  Un espace de travail monté sur `/workspaces` masque cette installation : le
  compiler à nouveau dans ce cas.
- Topics, frames et types échangés avec le firmware forment un contrat :
  un changement ici qui le touche demande la modification correspondante dans
  le dépôt firmware, sinon le robot réel casse sans que la CI le voie.
- Rien ne se teste sur le robot réel sans sonde de programmation à portée.
- Profil prudent du robot réel (`param/real_differential.yaml`,
  `real_holonomic.yaml`) : `real.launch.py` l'applique à chaque robot, entre la
  surcouche de la cinématique et le `nav2_params` du fichier de flotte, qui
  reste disponible pour un réglage par robot ; un fichier de flotte réelle sans
  `nav2_params` a donc le profil prudent, et `sim.launch.py` ne l'applique
  jamais (`test_real_*` de `test_nav2_params.py`, `test_real_launch_*` et
  `test_sim_launch_never_applies_the_real_profile` de `test_slam_launch.py`). Le firmware garde la dernière consigne quand les
  commandes cessent (perte du Wi-Fi, PC planté), d'où 1,0 rad/s et 0,5 m/s² ;
  aucune borne, marche arrière comprise, ne dépasse celle de la simulation.
  `robot_radius` 0,20 m dans les deux costmaps (0,17 en simulation : la pose sur
  la carte Cartographer et l'odométrie se trompent de quelques cm) et collision
  monitor à 1,2 s comme en simulation (à 2 s, il freinait près de chaque mur). L'AMCL y garde les valeurs
  d'avant le réglage en simulation, qui reposent sur une odométrie exacte et un
  LiDAR peu bruité : `likelihood_field`, `sigma_hit` 0,2, `alpha1`, `alpha2`,
  `alpha3`, `alpha5` à 0,2, mise à jour tous les 0,25 m ou 0,2 rad. Valeurs à
  régler sur le robot (glissement des roues, bruit du LD19, carte Cartographer
  moins propre).
- Robots réels : Regulated Pure Pursuit à la place de MPPI, mêmes réglages
  pour les deux cinématiques (`real_differential.yaml`, `real_holonomic.yaml`,
  `test_real_robots_use_regulated_pure_pursuit`), 0,5 m/s, sans marche arrière
  ni vitesse latérale. Sur le différentiel, MPPI n'a jamais commandé
  plus de 0,10 m/s et zigzaguait autour d'un plan droit. Le robot met environ
  0,6 s à inverser sa rotation (accélération angulaire du firmware) : avec une
  visée de 0,25 m, la commande de rotation saturait à ±1 rad/s et le robot
  zigzaguait, d'où une visée d'au moins 0,5 m, une rotation sur place à
  0,6 rad/s au-delà de 1,2 rad d'écart de cap seulement, et 1,5 rad/s² dans le
  velocity smoother. Les clés MPPI de `common.yaml` restent dans `FollowPath`,
  ignorées par RPP. Mesuré le 15/12 sur le différentiel : trajets de 2 à 6 m
  réussis à 0,5 m/s ; reste un trajet de 4,5 m sur lequel il n'a pas progressé
  assez (« Failed to make progress »).
- Holonome réel : MPPI y commandait 0,15 m/s au plus et dépassait ses buts de
  0,4 à 0,7 m, jusqu'au mur. MPPI prédit le robot à partir de la vitesse
  mesurée et suppose qu'il suit chaque commande tout de suite ; le robot
  atteint une vitesse commandée 0,3 à 0,5 s plus tard et met jusqu'à 1 s à
  s'arrêter. Avec `ax_max` à 2,0 m/s², MPPI roulait à 0,3 m/s mais dépassait
  encore de 0,4 m. En RPP (15/12) : 0,5 m/s, arrêt à moins de 5 cm du but, un
  trajet de 4,1 m en 20 s ; un départ à 80° du plan a échoué une fois
  (« Failed to make progress », rotation lente à démarrer). MPPI et le
  déplacement latéral pourront revenir quand le firmware répondra plus vite.
- LiDAR du firmware : le LD19 est publié par secteurs de 132 points sur environ
  94° à 38 Hz (360° à 10 Hz en simulation), `angle_max` pouvant dépasser 2π.
  `raw_data_transformer` (`TurnAssembler`, `test_scan_turns.py`) les range par
  angle dans un tour de 360° (une case par incrément, le point le plus récent
  gagne) et publie `scan` à chaque tour complet (environ 500 points à 9 Hz,
  `angle_min` 0, stamp du dernier secteur) ; un trou de plus de 0,5 s jette le
  tour en cours. Sur un secteur de 94°, Cartographer faisait tourner la pose
  d'environ 20° robot immobile, et le collision monitor ne voyait qu'un quart
  du tour à chaque cycle (« approach » puis « continue » toutes les 40 à 60 ms).
  Le LiDAR voit une partie du robot à 0,14 m entre 70 et 90° (repère
  `lidar_link`) : `robot.launch.py` passe à `raw_data_transformer` un masque
  angulaire (`self_mask_min_angle`, `self_mask_max_angle`, `self_mask_range` :
  65 à 95°, moins de 0,20 m) qui met ces points à 0 sans toucher le reste du
  scan ; une portée nulle désactive le masque (défaut). Un `range_min` global
  cacherait aussi les obstacles au contact. Masque mesuré sur l'holonome, à
  vérifier sur chaque robot.
- Odométrie du firmware : 20 Hz (`MAIN_THREAD_RATE` de la carte moteur, 6,7 Hz
  avant le 15/12), 2 à 10 ms d'âge avec la synchronisation périodique de
  l'horloge, déplacement surestimé d'environ 3,5 % en ligne droite. À 50 Hz,
  des trames aberrantes (y à 0) et des figeages jusqu'à 31 s. Le collision
  monitor garde `base_shift_correction` (défaut) : une odométrie figée fait
  échouer sa recherche TF et arrête le robot. `xy_goal_tolerance` 0,10 m en
  holonome. Sans synchronisation périodique, l'horloge du firmware dérivait
  d'environ 75 ppm (30 ms de retard au bout d'une heure de session).
- Défauts du firmware vus le 15/12, à corriger côté Zephyr : une pose
  exactement nulle (robot qui vient de démarrer et n'a pas bougé) donne une
  trame UART plus courte (proto3 n'encode pas les champs à 0) que Zephyr jette,
  donc aucune odométrie tant que le robot n'a pas été poussé ; des messages
  mélangés entre threads (un scan publié sur `odom_raw`) arrêtent l'agent
  micro-ROS (`fastcdr::BadParamException`) et ont fait tomber Cartographer.
- Obstacles sous le plan du LiDAR (0,1475 m) : invisibles au scan, donc au
  costmap local et au collision monitor. Seuls ceux de la carte sont évités, par
  le plan global ; une chaise déplacée, un pied de table ou un câble au sol ne le
  sont pas. En simulation, le robot a touché le cylindre de collision d'une
  chaise de bureau quand l'AMCL dérivait de 0,3 m ; en réel, il s'est coincé
  dans le piètement d'une chaise dont le LiDAR ne voyait que le pied central.
- Réglé ou constaté en simulation seulement, à reprendre sur le robot réel :
  `alpha4` de l'AMCL (voir « Navigation ») ; le pic de
  vitesse angulaire de l'`OdometryPublisher` de gz-sim 8.11, à corriger à la
  source (gz-sim), d'ici là velocity smoother en boucle ouverte ; les
  empreintes des autres robots dans les costmaps (`fleet_footprints`, voir
  « Navigation ») : la marge de 0,08 m couvre l'erreur de localisation des
  deux robots, plus grande en réel. Le collision monitor ne les voit pas.

## Tests

- Tests unitaires de tous les paquets, sans la simulation (`scripts/gate.sh` fait de même sur
  la liste de paquets de la CI). `minipock_fleet_adapter` n'a pas de test : pytest y sort en
  code 5, il est donc écarté :

```bash
colcon test --merge-install --packages-skip minipock_fleet_adapter --pytest-args -m "not integration" && colcon test-result --verbose
```

- Test d'intégration `minipock_bringup/test/test_sim_nav2.py` (marqueur pytest
  `integration`, `launch_testing`) : lance `sim.launch.py` sans interface avec
  `minipock_bringup/test/data/two_robots.yaml` (monde `office`, `minipock_0`
  holonome, `minipock_1` différentiel), vérifie `scan` et `odom`, l'arbre TF
  (`map -> <ns>/odom` publié par chaque AMCL), le `map_server` unique,
  l'empreinte de l'autre robot dans les deux costmaps de chacun, puis
  envoie en parallèle un but `NavigateToPose` par robot (constantes `GOALS`,
  choisies sur `office.pgm`), attendu `SUCCEEDED` sous 300 s simulées. Les
  attentes comptent en temps simulé (`/clock`), avec un garde-fou en temps
  réel de 20 fois l'attente. Le marqueur est posé sur
  `generate_test_description` : le plugin pytest de `launch_testing` recopie
  les marqueurs de cette fonction, pas un `pytestmark` de module. Le test est
  opt-in (`minipock_bringup/test/conftest.py`) : un `colcon test` ou un
  `pytest` sans `-m` le saute ; il tourne avec `-m integration` (ce que fait le
  job d'intégration de la CI) ou, en local, avec la variable
  `MINIPOCK_INTEGRATION=1`, que la CI ne pose pas : `container-env` vaut pour
  le job unitaire comme pour le job d'intégration.
- Transport DDS du test d'intégration : UDPv4 seul
  (`FASTDDS_BUILTIN_TRANSPORTS=UDPv4`, posé par `generate_test_description`
  pour la simulation et le nœud de test, sauf si la variable existe déjà).
  La mémoire partagée de Fast DDS dépend de `/dev/shm`, partagé avec l'hôte
  (`--ipc=host`) ; des segments laissés par des lancements tués ont empêché
  `/clock` d'atteindre le nœud de test, qui attendait alors jusqu'au garde-fou
  de 20 fois chaque attente. UDPv4 ne dépend pas de cet état, pour un débit
  négligeable avec deux robots ; nettoyer avec `fastdds shm clean` resterait
  à refaire avant chaque lancement. Le test échoue aussi en 30 s (temps réel)
  si `/clock` n'arrive pas après les topics des robots, avec un message qui
  cite la mémoire partagée.
- Lancer le test d'intégration en local, dans le conteneur de simulation
  (workspace compilé). Avec GPU, le conteneur reçoit `--gpus all
  -e NVIDIA_DRIVER_CAPABILITIES=all --device /dev/dri` (rendu matériel, temps
  réel, 1 à 3 min) ; sans GPU, `-e LIBGL_ALWAYS_SOFTWARE=1` (rendu logiciel du
  LiDAR, simulation bien plus lente que le temps réel, attentes inchangées en
  temps simulé). La commande est la même dans les deux cas ; `-s` dans
  `--pytest-args` affiche les logs de la simulation et le temps mis par chaque
  robot pour atteindre son but :

```bash
colcon test --merge-install --packages-select minipock_bringup \
  --pytest-args -m integration --event-handlers console_direct+
colcon test-result --verbose
```

## Skills

Les gestes répétitifs ont un skill de projet dans `.claude/skills/` :

- `minipock-test` : compiler et tester dans le conteneur (unitaires,
  `-m integration`, gate complet), lire `colcon test-result`, pièges connus
  (liens symboliques obsolètes après suppression d'un fichier, `--merge-install`,
  pre-commit sans le sous-module).
- `minipock-sim` : lancer la simulation (sans écran, GPU ou rendu logiciel, GUI),
  sonder topics, TF et états de cycle de vie, envoyer un `NavigateToPose`,
  arrêter proprement le groupe de processus.
- `minipock-release` : figer une version (versions des paquets, CHANGELOG, PR en
  rebase, tag posé par `ros-tag`, dossier de version dans
  `minipock_documentation`).

## Qualité et livraison

- Code, commentaires et docstrings en anglais ; doc utilisateur en français.
- Commits Conventional Commits en anglais (`type(scope): subject`), branches
  `type/short-description`.
- `pre-commit run --all-files` avant de pousser.
- CI, deux workflows par PR :
  - `.github/workflows/pipeline.yml` (`pipeline-ros-ci@v1` de
    `catie-aq/workflows`) : pre-commit, lint des paquets, compilation et tests
    unitaires sur Jazzy. Il n'extrait pas les sous-modules : `minipock_msgs`
    (privé) vient de `deps.repos`, avec le secret `CI_ROS_RO`.
  - `.github/workflows/ros2-build-test.yaml` (`ros2-ci.yml@v2.0.0` de
    `catie-aq/ros_workflows`) : compilation, tests unitaires, puis le test
    d'intégration `minipock_bringup` (`-m integration`, valeur par défaut du
    workflow) sur le runner GPU `sonu-github-arc-gpu`. Le sous-module passe par
    le secret `PAT`. Pour changer de version, modifier `@vX.Y.Z` et
    `toolkit-ref` ensemble.
- Mise à jour de `minipock_msgs` : changer le sous-module et la révision de
  `deps.repos` dans le même commit. Le hook `same-msgs-revision` échoue si
  elles diffèrent.
- Rolling tourne chaque semaine dans `ros2-rolling.yaml` (alerte précoce, ne
  bloque aucune PR).
- Livraison : branche, PR vers `main`, merge en rebase (seule méthode permise
  par le ruleset, historique linéaire) dès que la CI est verte, sans relecture
  obligatoire. Les dépôts firmware (`minipock_zephyr-demo`,
  `minipock_mbed-rbdc`) suivent une autre règle : toute modification passe par
  une PR relue par un collègue avant merge.
- Les versions suivent `minipock/package.xml` ; un push sur `main` crée le tag
  (`ros2-tag.yaml`). Ce tag, poussé avec `GITHUB_TOKEN`, ne déclenche aucun
  workflow : le job `docker-images` de `ros2-tag.yaml` lance donc `docker.yaml`
  en `workflow_dispatch` sur le tag, qui publie les images
  `<version>-<cible>` attendues par `scripts/docker-run.sh`.
