# RealSense-Kamera + Lidar: Einbau, Training, Fahren

Im Gehege stehen **0–3 Zylinder (20 cm Durchmesser)** und liegen immer **3 Holzwürfel (3 × 3 cm) in verschiedenen Farben**.
Der Lidar sieht 360°, aber nur in **einer Ebene, 13,5 cm hoch**: die Zylinder ja, die Würfel nie. Die RealSense D455f sieht nur **±43° nach vorn** und erst ab etwa **30 cm vor der
Kamera**. Für die Würfel gibt es zwei Wege:

- **Voller Kamera-Scan:** alles zwischen 2 und 40 cm Höhe. Von einem 3-cm-Würfel bleibt über dem
  2-cm-Bodenschnitt nur 1 cm übrig, und das Tiefenrauschen ist ab ~1 m größer als der Würfel. Für
  Würfel ist er also unzuverlässig, für größere Hindernisse gut.
- **Würfel-Detektor deiner Freunde** (über die Farbe): zuverlässig, aber nur bis **~1,5 m**. Er
  braucht mindestens 150 Pixel Fläche (`MIN_AREA_PX`), und die hat ein 3-cm-Würfel bei
  1280x720 Farbauflösung nur bis ~1,5 m (bei 640x360 nur bis ~0,8 m).
  Der Detektor erkennt nur **farbige** Würfel (`COLOR_RANGES` in `pc_cube_detector.py`: rot,
  grün, blau, gelb). Unbemaltes Holz erkennt er nicht zuverlässig. Dann die Holzfarbe mit
  `color_sampler.py` messen und als eigene Farbe eintragen.

Kamera-Werte (Position, Neigung, Mindestabstand) und der Würfel-Detektor stammen vom Team:
`SLAM_and_Navigation` (master, `robot.yaml`, `claude_control/cube_depth_findings.md`) und
`perception-and-navigation` (`cube_vision/pc_cube_detector.py`).

## Was wo passiert

```text
JETSON (robot.launch.py)
  sllidar_node ──> /scan_raw ──> scan_restamper ──> /scan ──────────────────────────────┐
  realsense2_camera (640x360x30, Farbe + ausgerichtete Tiefe + Punktwolke)               │
     ├── /camera/camera/depth/color/points ──> camera_to_scan ──> /camera_scan ─────────┤
     │       alles zwischen 2 und 40 cm Höhe, pro Richtung der nächste Punkt             │
     └── Farbe 1280x720 + Tiefe ──> pc_cube_detector.py (perception-and-navigation)      │
             ──> /cube_positions/local_cloud ──> cubes_to_scan ──> /cube_scan ──────────┤
                 nur die erkannten Würfel                                                ▼
PC (navigation.launch.py)
  Nav2-Costmaps:   obstacle_layer (/scan) + camera_layer (/camera_scan) + cube_layer (/cube_scan)
  rl_controller:   pro Sektor das Minimum aus Lidar, Kamera-Gedächtnis und Würfel-Gedächtnis
```

Die Punktwolke hat ~25.000 Punkte und ist zu groß fürs WLAN. `pointcloud_to_laserscan` macht
daraus auf dem Jetson einen „Scan“ mit ~120 Zahlen, gerechnet in `base_link`. Neigung (22°) und
Kopfüber-Montage (roll 180°) stecken in der TF und sind damit schon herausgerechnet.

**Kamera-Gedächtnis** (`core.CameraMemory`): Was die Kamera gesehen hat, bleibt 5 s gespeichert
(im `odom`-Frame). Sonst würde ein Würfel „verschwinden“, sobald der Roboter sich wegdreht oder
näher als 30 cm herankommt. Es gibt **zwei getrennte Gedächtnisse**, eines für den vollen Scan
und eines für die Würfel. Jedes wird nur von seiner eigenen Quelle geleert. Der volle Scan sieht
über einen flachen Würfel hinweg und darf ihn nicht löschen. Würfel löscht nur der Detektor, und
nur innerhalb seiner 1,5 m. Genauso trennt Nav2 `camera_layer` und `cube_layer`. Dieser Code läuft
**im Simulator und auf dem Roboter**.

## Schritt 1: Software auf dem Jetson (einmal)

```bash
sudo apt update
sudo apt install ros-humble-realsense2-camera ros-humble-pointcloud-to-laserscan
cd ~ && git clone https://github.com/IDML-Team2/perception-and-navigation.git   # Würfel-Detektor
```

Die Kamera muss an **USB 3**. Liefert `lsusb | grep 8086` nichts, ist sie nicht verbunden.

Liegt der Detektor woanders, den Pfad in `robot.yaml` unter `camera: cube_detector:` eintragen.
Ein leerer Eintrag oder `cube_detector:=false` beim Start heißt: kein Detektor. Die Kamera
funktioniert dann trotzdem als Hindernissensor.

## Schritt 2: Kamera-Position prüfen

In `config/robot.yaml` (`camera:`) stehen die Werte des Teams: x = 13 cm, y = −4,75 cm,
z = 12 cm, pitch = 22°, roll = 180°. Damit sitzt die Kamera **innerhalb** des runden Körpers. Es
gibt also keinen extra Footprint und keine extra Sicherheitsregel.

Wird die Kamera umgebaut:

| Wert | `robot.yaml` (`camera:`) | `imdl_rl_nav/core.py` |
| --- | --- | --- |
| vor (+) der Robotermitte | `x_cm` | `CAM_X` (m) |
| links (+) / rechts (−) | `y_cm` | `CAM_Y` (m) |
| Höhe, Neigung, Roll | `z_cm`, `pitch_deg`, `roll_deg` | – |
| Sichtfeld | `hfov_deg` | `CAM_FOV` |
| Vorderkante des Gehäuses | – | `CAM_FRONT` |

`x`, `y` und das Sichtfeld stehen **zweimal** (ROS + Training). Ändert sich eins, das andere
mitändern und **neu trainieren**. `rl_controller` warnt beim Start, wenn die TF mehr als 3 cm von
`core.py` abweicht. Ragt `CAM_FRONT` aus dem Körper, behandelt der Simulator die Kamera als
Kollisionskörper und eine zusätzliche Sicherheitsregel geradeaus wird aktiv. Dann auch
`footprint_cm` in `robot.yaml` setzen.

## Schritt 3: Starten und prüfen

```bash
# Jetson (startet Lidar, Kamera, Würfel-Detektor)
ros2 launch imdl_nav robot.launch.py
# PC
ros2 launch imdl_nav rviz.launch.py
```

Läuft auf dem Jetson schon ein eigener `rs_launch.py` oder Detektor (wie im README von
`SLAM_and_Navigation`), diese vorher beenden. Zwei Treiber gleichzeitig gehen nicht.

Prüfliste:

1. `ros2 topic hz /camera_scan` zeigt etwa 30 Hz, `ros2 topic hz /cube_scan` etwa 10 Hz.
   `ros2 param get /camera/camera rgb_camera.color_profile` gibt `1280x720x30` aus.
2. `ros2 run tf2_ros tf2_echo base_link camera_color_optical_frame` liefert eine Transformation.
3. RViz: **Blau** (`Camera scan`) liegt auf denselben Wänden wie **Rot** (`Laser scan`). Ein
   Würfel vor der Kamera erscheint **gelb** (`Cube scan`).
4. **Freier Boden davor:** keine blauen Punkte auf dem Boden. Wenn doch, stimmen
   `z_cm`/`pitch_deg` nicht, oder `min_height_cm` auf 4–6 erhöhen.
5. **3-cm-Würfel in 1 m Entfernung:** Rot sieht nichts, Gelb sieht ihn, und er erscheint in der
   Local Costmap. Den Würfel langsam weiter weg schieben: Ab wann verschwindet Gelb? Dieser Wert
   gehört nach `CUBE_MAX_RANGE` in `core.py` (gerechnet ab der Kamera). Danach neu trainieren.
6. **Würfel näher als 40 cm:** Laut den Messungen des Teams liefert die Tiefe bei 848x480 unter
   ~35 cm falsche Werte (zu weit weg). Wir nutzen 640x360 (`camera_profile`). Prüfen, ob der Würfel
   bei 30 cm noch richtig sitzt. Im Notfall `CAM_MIN_RANGE` in `core.py` erhöhen und neu trainieren.

## Schritt 4: Neu trainieren (mit Kamera)

Die alte `policy.npz` läuft weiter (mit Warnung im Log), hat aber nie gelernt, dass manche
Hindernisse nur vorn und nur für die Kamera sichtbar sind. Im Simulator (Gehege, 200 Fahrten):

| Alte Policy (200 Fahrten) | Ziel | Kollision |
| --- | --- | --- |
| nur Lidar, 0–3 Zylinder | 98,5 % | 1,5 % |
| mit Kamera, 0–3 Zylinder + 3 Würfel | 70,5 % | 28,5 % |

Der Simulator rechnet dafür mit 1-cm-Zellen (`resolution: 0.01`), sonst fällt ein 3-cm-Würfel
zwischen die Zellen.

```bash
rl_cd
python -m pytest tests
python train.py --config configs/gehege.yaml     # Zylinder: n_obstacles, Würfel: n_cubes
rl_watch runs/gehege_ppo_seed0 --follow          # Kamera-Kegel, gemerkte Punkte (cyan),
                                                 # schraffiert = niedrige Objekte
python eval.py runs/gehege_ppo_seed0/policy.npz --config configs/gehege.yaml --plot eval.png
cp runs/gehege_ppo_seed0/policy.npz ../imdl_nav_ws/src/imdl_rl_nav/policies/policy.npz && nav_build
```

Nur Lidar wie früher: `core.USE_CAMERA = False`.

## Schritt 5: Fahren

Wie immer (`docs/BEDIENUNG.md`). `navigation.launch.py` merkt selbst, ob `robot.yaml` einen
`camera:`-Abschnitt hat. Ohne ihn läuft alles wie früher nur mit Lidar.

Log von `rl_controller`:

- `Camera: /camera_scan, /cube_scan`: Kamera ist aktiv.
- `No camera data (...)`: Auf dem Jetson läuft keine Kamera. Der Roboter fährt dann nur mit
  Lidar weiter.

## „Auf echten Werten trainieren“

Die Policy lernt durch Ausprobieren, also durch Millionen Fahrten mit Tausenden Kollisionen. Das
geht nur im Simulator. Damit sie trotzdem auf das Echte vorbereitet ist, ist der Simulator so nah
wie möglich an den echten Sensoren:

1. **Gleiche Vorverarbeitung:** Lidar-Sektoren, Kamera-Punkte, Gedächtnis, Sicherheitsregel kommen
   aus `core.py`, im Simulator und auf dem Roboter.
2. **Echte Karte:** `maps/gehege.yaml` ist die SLAM-Karte des Geheges.
3. **Echte Kamera:** Position, Sichtfeld und Mindestabstand stammen aus den Messungen des Teams.
4. **Sensor-Rauschen abgleichen:** Roboter still vor eine Wand und einen Würfel stellen,

   ```bash
   ros2 bag record /scan /camera_scan /cube_scan -d 20
   ```

   Dann vergleichen: Wie stark schwankt der Abstand (→ `scan_noise_std`, `cam_noise_std` in
   `env.py`)? Wie oft fehlt ein Wert (→ `scan_dropout`, `cam_dropout`)? Werte eintragen und neu
   trainieren.
5. **Echte Objekte:** Anzahl Würfel (`n_cubes`), Würfelgröße (`cube_size`), große Objekte
   (`n_obstacles`, `obstacle_radius`) in `configs/gehege.yaml` wie im echten Gehege einstellen,
   die Erkennungsreichweite (`CUBE_MAX_RANGE`) wie in Schritt 3 gemessen.
