# Pizibot — TODO / idées

Notes issues de la session du 2026-12-13 (reprise du projet après une longue pause,
tests du LCD, du web UI et de la navigation réelle).

## 🔴 Bloquant

- **Le LIDAR ne publie plus `/scan`.** `rplidar_composition` tourne mais ne détient
  jamais `/dev/ttyUSB0` (vérifié via `fuser`), n'a aucun service `start_motor`/
  `stop_motor`, et n'avertit aucun topic `/scan`. Conséquence : AMCL reçoit bien la
  pose initiale mais ne localise jamais (aucun scan à traiter), donc Nav2 ne peut
  pas activer son costmap global (`transform from base_footprint to map` jamais
  disponible). Cause encore inconnue — regarder la sortie de `rplidar_composition`
  au démarrage dans le terminal du `launch_real_robot.launch.py` (recherche :
  `RPLIDAR`, `S/N`, `Error`, `Cannot bind`, `health_status`). Piste : câble/alim du
  lidar débranché après 6 mois sans l'utiliser, plutôt qu'un bug logiciel.

## 🟠 Dette technique / fragilité

- **venv sans PyYAML** : le `.venv` à la racine du workspace est isolé
  (`include-system-site-packages = false`) mais `rclpy` y est quand même visible via
  le `PYTHONPATH` injecté par `source /opt/ros/jazzy/setup.bash`. `PyYAML` (apt,
  `/usr/lib/python3/dist-packages`) n'est lui jamais injecté, donc `rosbridge_websocket`
  plantait avec `ModuleNotFoundError: No module named 'yaml'`. Corrigé *pour cette
  session* avec `pip install pyyaml` dans le venv — mais ça reviendra sur un venv
  frais. Idée : ajouter un `requirements.txt` au venv (pyyaml + tout ce dont
  `pizibot_voice` a besoin), ou ne plus activer ce venv avant de lancer des commandes
  `ros2`.
- **UI web jamais buildée** : `pizibot_remote_ui/web/dist/` n'existait ni dans les
  sources ni dans l'installation (d'où un 404 sur `http://<pi>:3000`). Corrigé avec
  `npm install && npm run build`, mais ce n'est documenté nulle part. Idée : ajouter
  une étape de build (script, hook colcon, ou au minimum une note claire dans le
  README) pour que ça ne re-surprenne pas après la prochaine pause.
- **12 vulnérabilités npm** (1 modérée, 11 élevées) signalées par `npm install` dans
  `pizibot_remote_ui/web`. Pas urgent pour un usage local, mais un `npm audit` à
  prévoir si l'UI est un jour exposée au-delà du Wi-Fi local.
- **`joy`/`teleop_twist_joy` non déclarés comme dépendances** : package `joy`
  manquant, a fait planter `full_localization.launch.py` avec une erreur peu
  explicite (`package 'joy' not found`). Installé via apt (`ros-jazzy-joy`,
  `ros-jazzy-teleop-twist-joy`), mais `pizibot_teleop/package.xml` ne les déclare
  probablement pas en `<exec_depend>` — à vérifier, sinon `rosdep install` ne les
  installera jamais automatiquement sur une machine propre.
- **`full_localization.launch.py` / `full_mapping.launch.py` pensés pour un PC
  portable** : ils lancent inconditionnellement `keyboard_teleop` (via `xterm`,
  absent en headless) et `rviz2` (nécessite un écran). Sur le Pi du robot en SSH,
  il faut contourner en lançant `localization_launch.py` / `navigation_launch.py`
  séparément. Idée : ajouter des arguments `launch_rviz:=false` /
  `launch_keyboard_teleop:=false` (défaut `true`) pour pouvoir utiliser le launch
  file "tout-en-un" même en headless.
- **Processus orphelins après un launch qui plante** : une tentative de
  `full_localization.launch.py` qui échoue sur `xterm` manquant laisse quand même
  tourner `joy_node`/`teleop_node` en arrière-plan (`ros2 launch` ne les tue pas
  proprement). Rencontré plusieurs fois avec jusqu'à 4 `joy_node` dupliqués en
  parallèle. Pas un bug de code à proprement parler, mais un piège opérationnel à
  garder en tête : vérifier `ps aux | grep ros` après un launch qui a planté.
- **`auto_standby: True` dans `rplidar.launch.py` est un no-op** : le binaire
  `ros-jazzy-rplidar-ros` 2.1.0 installé ne référence pas du tout ce paramètre
  (vérifié avec `strings` sur l'exécutable). Retiré du commit pour l'instant.
  L'idée de base (couper le moteur du lidar en l'absence d'abonné, pour économiser
  l'énergie) reste valable, mais nécessiterait soit une version plus récente de
  `rplidar_ros`, soit une implémentation maison (service `start_motor`/`stop_motor`
  piloté par le nombre d'abonnés à `/scan`).

## 🟢 Idées de fonctionnalités

- **Widget LCD virtuel dans l'UI web** : `robot_status_node` a été conçu exprès pour
  que son texte formaté (`lcd/text`) puisse être repris par un autre consommateur
  que le LCD physique, via rosbridge. Idée naturelle : afficher le même statut
  (batterie / vitesse / navigation) dans l'interface Vue (`pizibot_remote_ui`).
- **Launch "bringup" unique pour le robot réel** : au lieu de jongler entre 4+
  terminaux (hardware, localization, navigation, initial pose), un launch file
  englobant qui orchestre tout dans le bon ordre (avec délais) et expose des
  arguments `headless`/`enable_camera`/`enable_lcd`/`map` simplifierait beaucoup
  les futurs tests après une pause.
- **Test caméra + UI web bout en bout** : la caméra est maintenant câblée derrière
  `enable_camera` (défaut `false`) mais jamais testée en conditions réelles avec le
  flux vidéo affiché dans l'UI web pendant cette session.
- **Test LCD pendant une vraie navigation** : on n'a pas encore pu vérifier que le
  LCD affiche bien `Accepted` → `Moving` → `Reached`/`Failed` pendant un vrai trajet
  Nav2 — bloqué par le souci LIDAR ci-dessus. À refaire une fois le lidar réparé.

## ✅ Déjà corrigé et commité cette session

- Bruit IMU recalibré depuis une capture réelle du MPU6050.
- Bug de log dans `initial_pose_publisher` (affichait toujours `0.00, 0.00, 0.00`).
- Portée laser SLAM réduite à 8 m (cohérente avec le RPLidar A1).
- Nouvel afficheur LCD I2C (`lcd_display_node` + `robot_status_node`).
- Lancement caméra optionnel (`enable_camera`).
