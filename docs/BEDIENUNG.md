# Bedienung: Create3 im Gehege

Die vier Bodenmarkierungen heißen **A, B, C, D**, die Mitte heißt **M**:

```text
   D (-5/+5) ---------- A (+5/+5)
       |                    |
       |        M  ───▶ +x  |
       |                    |
   C (-5/-5) ---------- B (+5/-5)
```

Terminals:

- **Jetson:** `ssh jetson@10.23.64.142`
- **PC:** `cd ~/rl_navigation/docker && ./run.sh`, dann auf `root@...` warten. Das gilt für jedes PC-Terminal.

## Täglich fahren

**1. Roboter auf eine Markierung stellen**, zum Beispiel A, mit der **Nase zur Mitte des Geheges**.

**2. Jetson:**

```bash
ros2 launch imdl_nav robot.launch.py
```

**3. PC, Terminal 1** (startet Navigation und RViz):

```bash
gehege_start A
```

Warten, bis `Managed nodes are active` im Log steht. In RViz müssen die Lidar-Punkte auf den Wänden liegen.

**4. PC, Terminal 2** (fahren):

```bash
fahre B          # zu Markierung B
fahre B C D A    # eine Runde
fahre M          # in die Mitte
```

**Notaus:** Ctrl+C in Terminal 1.

Zum Vergleich mit dem klassischen Nav2-Regler: `gehege_start A rpp`.

## Fahren mit der Weboberfläche

Statt `fahre` kannst du den Roboter im Browser überall hinschicken. `gehege_start` muss dafür laufen.

**PC, Terminal 2:**

```bash
gehege_gui
```

Dann im Browser auf dem PC **http://127.0.0.1:8080** öffnen.

1. Auf die Karte klicken oder eine Marke wählen. Ziehen legt die Blickrichtung am Ziel fest.
2. **Losfahren** drücken.
3. **STOPP** oder die Leertaste hält den Roboter an.

Rot getönte Bereiche liegen zu nah an der Wand und können nicht als Ziel gewählt werden.

### Würfel finden

Rechts unter **Find cube** gibt es einen Knopf pro Farbe (rot, grün, blau, gelb). Voraussetzung:
Auf dem Jetson läuft `robot.launch.py` mit Kamera und Würfel-Detektor. Oben muss der Chip
**Cube detector active** grün sein (Einrichtung: [KAMERA.md](KAMERA.md)).

1. Farbe drücken.
2. Ist der Würfel schon bekannt (Knopf zeigt „found“), fährt der Roboter direkt hin. Sonst sucht
   er: erst in der Mitte einmal im Kreis drehen, dann die Marken abfahren, bis der Detektor die
   Farbe sieht.
3. Er hält **45 cm** vor dem Würfel (Robotermitte bis Würfel, also ~27 cm Luft vor dem Bumper)
   und dreht sich am Ende fein nach, bis er **auf 2° genau gerade** auf den Würfel zeigt. Der
   Status zeigt danach Abstand und Restwinkel.

Bekannte Würfel erscheinen als farbige Quadrate auf der Karte. Nach dem Umstellen der Würfel
**Forget** drücken. Findet der Roboter einen Würfel nicht mehr an der alten Stelle, sucht er
ohnehin neu. Der Abstand steht als `CUBE_STOP_DIST` in `imdl_nav/cube_hunt.py`.

## Einmalig: Karte erstellen

Nur beim ersten Mal nötig, oder wenn die Wände verschoben wurden. Hindernisse dabei aus dem Gehege nehmen.

**1. Roboter in die Mitte stellen.** Die Nase zeigt genau zwischen **A und B**: A liegt vorne links, B vorne rechts.

**2. Jetson** (`robot.launch.py` vorher beenden):

```bash
ros2 launch imdl_nav mapping.launch.py
```

**3. PC, Terminal 1:**

```bash
ros2 launch imdl_nav rviz.launch.py
```

**4. PC, Terminal 2:** Roboter langsam einmal durchs Gehege steuern, bis alle Wände in RViz geschlossen sind.

```bash
gehege_steuern
```

**5. PC, Terminal 3:** Karte speichern, solange das Mapping noch läuft.

```bash
gehege_karte_speichern
```

Der Befehl misst auch gleich, wo das Gehege in der Karte liegt, und zeigt für jede Markierung den Abstand zur Wand. Der Roboter muss beim Mapping also nicht zentimetergenau in der Mitte stehen.

Danach das Mapping auf dem Jetson mit Ctrl+C beenden.

## Wenn etwas nicht klappt

| Problem | Lösung |
|---|---|
| `Map ... not found` | Karte erstellen (siehe oben) |
| `package 'imdl_nav' not found` auf dem Jetson | `source ~/imdl_nav_ws/install/setup.bash` |
| `gehege_start` oder `fahre` nicht gefunden | Im Container `nav_build` ausführen, neues Terminal öffnen |
| Lidar-Punkte liegen neben den Wänden | In RViz mit **2D Pose Estimate** die echte Position setzen |
| `ABORTED`, `failed to create plan` | Ein Hindernis versperrt den Weg oder steht zu nah am Ziel |
| Markierungen liegen anders als ±50 cm | Echte Werte in `imdl_nav_ws/src/imdl_nav/config/marks.yaml` eintragen |
