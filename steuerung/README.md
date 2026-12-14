# Steuerung der PV-Drohne in Gazebo

Hier startest du die simulierte `x500_pv` mit beiden Häusern in einer Welt, wählst das Dach in RViz aus, fliegst die Route und beendest die Simulation. Alle Befehle laufen in der **grafischen Ubuntu-24.04-Sitzung**.

| Datei | Aufgabe |
| --- | --- |
| [pv-hauswelt-start.sh](pv-hauswelt-start.sh) | Startet PX4 SITL, Gazebo, RViz, ROS-Knoten und Live-Anzeigen. |
| [pv-dachflug-start.sh](pv-dachflug-start.sh) | Sendet den Flugauftrag für die bestätigte Dachroute. |
| [pv-simulation-stop.sh](pv-simulation-stop.sh) | Beendet die Prozesse des zugehörigen Simulationsstarts. |
| [pv-ros-topics.py](pv-ros-topics.py) | Zeigt Navigation und Sensordaten in den Fenstern 10 und 11. Wird vom Startskript aufgerufen. |
| [hauspaar.py](hauspaar.py) | Erzeugt die gemeinsame Welt und platziert die Hotspots. |
| [testflaeche.sh](testflaeche.sh) | Bestätigt eine kleine, vordefinierte Dachfläche für den Kurztest. |
| [rviz/hausansicht.rviz](rviz/hausansicht.rviz) | Gemeinsame RViz-Ansicht mit Haus, Drohnenachsen, Flugspur, LiDAR-Punktwolken, RGB- und Wärmebild sowie bestätigten PV-Modulen. |

## 1. Ubuntu vorbereiten

Folge der [Installation](../docs/INSTALLATION.md). Die Befehle setzen den Klon unter `~/ros2-pv-inspection` und die gebauten Pakete unter `~/pv_inspection_ws` voraus. Bei einem Neustart für die Zeitsynchronisation dieselben Optionen wie beim ersten Start verwenden, z. B. `--seed 42 --hotspots 2`.

## 2. Simulation starten

Für Hotspots und PDF-Berichte werden `python3-yaml` und `python3-matplotlib` benötigt.
Fehlende Pakete mit `sudo apt install python3-yaml python3-matplotlib` installieren.
Der Standardstart lädt beide Häuser. Die Drohne steht am Ursprung, Haus 1 bei
x = 10 m und Haus 2 bei x = −18 m. Wähle pro Flug ein Dach aus. Für den nächsten
Flug nach der Landung in Fenster 08 **L** drücken. Das löscht die Auswahl,
die Bahnplanung und die orange Flugspur in RViz. Die nächste Flugspur entsteht
beim nächsten Flugstart.
Die Navigation bestimmt die Hauskennung aus der Lage der bestätigten Bahn.

`--hotspots N` gilt pro Haus (Standard 1, gemeinsam 0 bis 10). Mit `--seed 42`
sind die Positionen reproduzierbar. Die Einzelwelten bleiben mit `--house house_01`
oder `--house house_02` verfügbar. In der Einzelwelt steht Haus 2 weiterhin bei
x = 18 m und erlaubt bis zu 12 Hotspots. Das Startterminal zeigt die gewählten
Positionen an. Vor einem Wechsel der Optionen oder nach einem fehlgeschlagenen Start
zuerst `bash steuerung/pv-simulation-stop.sh` ausführen. Ein erneuter Start mit denselben
Optionen in der laufenden Welt erzeugt keine weiteren Hotspots.

Beim ersten Start oder nach einem Git-Update die ROS-Pakete neu bauen und dann die Simulation starten:

```bash
cd ~/ros2-pv-inspection
bash steuerung/pv-hauswelt-start.sh --build
```

Bei weiteren Starts mit bereits gebautem Workspace:

```bash
cd ~/ros2-pv-inspection
bash steuerung/pv-hauswelt-start.sh
```

Warte auf **„ROS-Simulation mit x500_pv bereit“**. In Fenster **03** sollte in Gazebo genau eine Drohne stehen. In Fenster **02** siehst du die PX4-Meldungen zur `x500_pv_0`. Die Drohne bleibt am Boden, bis du den Flugauftrag in Schritt 4 auslöst.

Fenster **07** zeigt beide Modelle in RViz. Der Start erzeugt die gemeinsame
Welt und die passende RViz-Ansicht im Laufzeitordner aus den Einzelwelten.
Änderungen an dieser temporären Ansicht werden beim nächsten Start überschrieben.

### PX4 und ROS auf dieselbe Simulationszeit einstellen

Prüfe diese Einstellung vor dem ersten Flug in **jeder neuen oder zurückgesetzten PX4-Installation**. PX4 speichert seine Parameter in der lokalen SITL-Installation unter `~/pv_platform/PX4-Autopilot`. Ein Klon von `ros2-pv-inspection` übernimmt diese Parameter nicht.

1. Gib in **Fenster 02** an der PX4-Konsole (`pxh>`) den folgenden Befehl ein:

   ```text
   param show UXRCE_DDS_SYNCT
   ```

2. Lautet der Wert `1`, setze ihn für dieses Gazebo-SITL-Setup auf `0` und speichere ihn:

   ```text
   param set UXRCE_DDS_SYNCT 0
   param save
   ```

3. Nach einer Änderung die Simulation aus einem **freien Ubuntu-Terminal** vollständig stoppen und neu starten. Bei bereits gespeichertem Wert `0` kannst du direkt prüfen.

   ```bash
   cd ~/ros2-pv-inspection
   bash steuerung/pv-simulation-stop.sh
   bash steuerung/pv-hauswelt-start.sh
   ```

Das Startskript aktiviert für den PX4-Adapter die ROS-Simulationszeit. Mit `UXRCE_DDS_SYNCT=0` bleibt Gazebo auch für die von PX4 übertragenen Messzeitstempel die gemeinsame Uhr. Der Adapter kann so die Odometrie und `map → base_link` mit dem ursprünglichen PX4-Messzeitpunkt stempeln. [PX4-Anleitung zur Zeitsynchronisation](https://docs.px4.io/v1.16/en/ros2/user_guide#ros-gazebo-and-px4-time-synchronization)

Vergleiche bei laufender Simulation in einem [Terminal mit aktivierter ROS-Umgebung](../docs/INSTALLATION.md#ros-im-terminal) die Zeitstempel von Odometrie und Wärmebild:

```bash
ros2 topic echo /pv/drone/odometry --once \
  --qos-reliability best_effort --field header.stamp
ros2 topic echo /pv/camera/thermal/image_raw --once \
  --qos-reliability best_effort --field header.stamp
```

Beide Werte sollen der aktuellen Simulationslaufzeit entsprechen. Die nacheinander ausgeführten Abfragen liefern unterschiedliche Zeitpunkte. Steht ein Zeitstempel stattdessen in Unix-Zeit, prüfe `UXRCE_DDS_SYNCT` und ob `ros2 param get /px4_adapter use_sim_time` den Wert `True` liefert.

Für den Funktionstest rufe die Diagnose zweimal mit einigen Sekunden Abstand ab. Der Zähler `rgb_images_with_tf` soll steigen, sobald die Wahrnehmung RGB-Bilder räumlich zuordnet.

```bash
ros2 topic echo /diagnostics --once \
  --filter "any(s.name == 'pv_perception: module_detector' for s in m.status)" |
  grep -A 1 -E 'key: (rgb_images|rgb_images_with_tf|rgb_images_dropped_no_tf)$'
```

## 3. Dachroute in RViz auswählen

1. Wechsle zu **07 · RViz – Flächenauswahl** und wähle **Publish Point**.
2. Klicke mindestens drei Punkte der gewünschten Dachfläche der Reihe nach am Umriss entlang. Die Kanten sollen sich nicht kreuzen.
3. Wechsle zu **08 · Fläche bestätigen / löschen** und drücke **Enter**.
4. Prüfe in RViz die blaue Flugvorschau. Sie sollte die Dachbahnen, den direkten Rückweg auf Flughöhe und den Abstieg zur Startposition zeigen. Mit **L** in Fenster 08 löschst du die Auswahl und kannst sie neu setzen.

### Reproduzierbarer Kurztest mit beiden Häusern

Starte eine frische Simulation mit `bash steuerung/pv-hauswelt-start.sh --build --seed 42`.
Warte auf die Bereitschaftsmeldung. Bei leerer Auswahl ersetzt
`bash steuerung/testflaeche.sh house_01` oder `bash steuerung/testflaeche.sh house_02`
die vier RViz-Klicks und die Bestätigung. Ohne Argument wird in der gemeinsamen
Welt Haus 1 ausgewählt. Die Skripte starten keinen Flug.
Die Testfläche umfasst bei Haus 1 beide Module der oberen Reihe und bei Haus 2 die beiden mittleren Module dieser Reihe. Prüfe die blaue Vorschau
und starte den Flug separat wie in Schritt 4. Bei Seed 42 und einem Hotspot pro Haus liegt dieser auf Haus 1 auf Panel [1,2] und auf Haus 2 auf [3,3]. Für einen Hotspot auf beiden Testflächen verwende beim Start `--seed 42 --hotspots 2`. Nach der Landung sollte Fenster 13 den PDF-Pfad ausgeben.
Die Modul-IDs entstehen bei der Erkennung und können je nach Anflug variieren.

Bei manueller Auswahl die Punkte **auf dem Dach** und innerhalb der Dachkante setzen.
Die Vorschau rückt die Enden jeder Ost-West-Bahn um 60 cm nach innen, bei kurzen Bahnen um höchstens ein Viertel der Bahnlänge je Ende. Der markierte Umriss bleibt erhalten. Bei Dachversätzen den Umriss entlang der Dachfläche setzen und die Verbindungen in der Vorschau prüfen.
Punkte am Boden liefern keine gültige Dachhöhe. Liegt die Bahn zu nah am Rand, kann
die Abwärtsmessung den Boden treffen und einen vorzeitigen Rückflug auslösen.
Nach einem Abbruch gibt es keinen automatischen Abschlussbericht.

## 4. Dachflug auslösen und beobachten

Öffne nach der bestätigten Vorschau ein **freies Ubuntu-Terminal** und starte den Flug:

```bash
cd ~/ros2-pv-inspection
bash steuerung/pv-dachflug-start.sh
```

Das Skript lädt die ROS-Umgebung und ruft diesen Dienst auf:

```bash
ros2 service call /pv/navigation/start_sitl_survey_flight std_srvs/srv/Trigger '{}'
```

`success=True` heißt, dass der Flugauftrag angenommen wurde. **Fenster 09** zeigt den Flugfortschritt und **Fenster 07** die orange Flugspur. Die Drohne fliegt die Dachbahnen ab, kehrt auf Flughöhe zur Startposition zurück und landet dort. In **Fenster 10** sollte nach der Landung wieder `Disarmed` stehen. Bei `success=False` steht der Grund im Feld `message`. Prüfe dann die Vorschau und die Meldungen in den Fenstern 08 und 09.

## 5. Sensordaten und Auswertung ansehen

| Fenster | Was du siehst |
| --- | --- |
| **04 · RGB, Thermal, LiDAR und Sensor-TF** | Logs der Gazebo-Sensorbrücke und des Thermal-Konverters. |
| **10 · Live-Topics – Navigation** | Position, Geschwindigkeit, GNSS, PX4-Modus und Armierungszustand. |
| **11 · Live-Topics – Sensoren** | Bildraten, Temperaturspanne im Wärmebild, LiDAR-Punkte pro Scan und Thermal-Diagnose. |
| **12 · Wahrnehmung und Thermal-Auswertung** | Logs von `pv_perception`, etwa den Status der Modulkarte und der Thermal-Auswertung. |
| **13 · PDF-Inspektionsbericht** | Speichert nach erfolgreicher Inspektion einmal pro Mission `~/pv_berichte/pv_<UUID>.pdf`. |

Die Kartierung beginnt erst am ersten Dachwegpunkt, damit beim Anflug überflogene Module außerhalb der Auswahl nicht bereits in die Karte gelangen. Der Dachflug erkundet die Fläche, friert die Modulkarte ein und wechselt für die Messungen zu `INSPECTION`. Fenster 13 wartet auf `FINISHED`, eine nicht leere eingefrorene Karte und einen Thermalbericht derselben Mission und Kartenrevision. Prüfe im PDF auch die Anzahl nicht gemessener Module. Die ROS-Nachricht lässt sich in einem [Terminal mit aktivierter ROS-Umgebung](../docs/INSTALLATION.md#ros-im-terminal) anzeigen:

```bash
ros2 topic echo /pv/thermal/report --qos-durability transient_local
```

## 6. Simulation beenden

Warte bei einem normalen Test auf Landung und `Disarmed`. Führe dann in einem freien Ubuntu-Terminal aus:

```bash
cd ~/ros2-pv-inspection
bash steuerung/pv-simulation-stop.sh
```

Das Stoppskript beendet die Prozesse des zugehörigen Starts in deinem Benutzerkonto. Läuft das Startskript noch, brich es zuerst im Startterminal mit **Strg+C** ab und führe danach den Stoppbefehl aus.

## Wenn etwas fehlt

| Symptom | Was du prüfst |
| --- | --- |
| Build schlägt fehl oder ein ROS-Paket fehlt | Prüfe die letzte Fehlermeldung im Startterminal und folge [der Build-Anleitung](../docs/INSTALLATION.md#vorhandene-plattform). |
| Keine Sensorwerte in Fenster 11 | Prüfe die Logs in Fenster 04. Der [Integrationstest](../simulation_integration/pv_simulation/scripts/verify_integration.py) prüft in einem Terminal mit ROS-Umgebung die Sensor-Topics, Frames und Simulationszeit. |
| RGB-Bilder kommen an, aber `rgb_images_with_tf` bleibt bei null | Prüfe die [gemeinsame Simulationszeit](#px4-und-ros-auf-dieselbe-simulationszeit-einstellen) von Odometrie und Kameras. |
| LiDAR-Punktwolke liegt in RViz versetzt oder verdreht | Prüfe den statischen TF `base_link → lidar_link` und die Pose im [Drohnenmodell](../simulation_integration/pv_simulation/models/x500_pv/model.sdf). |
| Flugservice antwortet nicht | Prüfe, ob der Komplettstart fertig ist und der Flugknoten in Fenster 09 läuft. Wenn der Aufruf wegen Zeitüberschreitung endet, prüfe vor einem erneuten Aufruf in Fenster 09 und 10, ob der Auftrag bereits ausgeführt wird. |
