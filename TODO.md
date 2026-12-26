# Pizibot — TODO / idées

Notes issues de la session du 2026-12-13 (reprise du projet après une longue pause,
tests du LCD, du web UI et de la navigation réelle).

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
- **Moteur du lidar toujours en marche** : `lidar_motor_node` le fait tourner tant
  qu'il vit. Pour économiser l'énergie, il pourrait le couper quand `/scan` n'a
  aucun abonné (le service `~/set_motor` permet déjà de le faire à la main). Le
  paramètre `auto_standby` n'existe pas dans `ros-jazzy-rplidar-ros` 2.1.0.
- **Orientation du `/scan` à confirmer** : poser un objet devant puis à gauche du
  robot et comparer avec `laser_frame` (tourné de 90° dans `lidar.xacro`), avant
  de se fier à la carte SLAM.
- **Caméra** : image sombre et teintée de violet au test en intérieur (à revoir en
  plein jour), et pas de calibration (`camera_info_url` vide).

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
  Nav2 — à faire maintenant que le lidar fonctionne.

## ✅ Déjà corrigé et commité cette session

- Bruit IMU recalibré depuis une capture réelle du MPU6050.
- Bug de log dans `initial_pose_publisher` (affichait toujours `0.00, 0.00, 0.00`).
- Portée laser SLAM réduite à 8 m (cohérente avec le RPLidar A1).
- Nouvel afficheur LCD I2C (`lcd_display_node` + `robot_status_node`).
- Lancement caméra optionnel (`enable_camera`).

## ✅ Corrigé le 2026-12-26

- `/scan` publie de nouveau (environ 10 Hz) : l'adaptateur USB du lidar est HS, le
  RPLidar est désormais câblé sur l'UART de la Pi (voir
  `pizibot_hardware/README.md`).
- Paramètres caméra désormais appliqués (`camera.yaml`).
- Adresse IP affichée sur le LCD.
