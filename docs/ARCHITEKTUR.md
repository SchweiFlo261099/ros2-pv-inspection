# Architektur und ROS-Schnittstellen

[Übersicht](../README.md) · [Installation](INSTALLATION.md) · [Testplan](TESTPLAN.md)

## Vom Dach zum Bericht

```mermaid
flowchart TD
    G[Gazebo mit x500_pv] -->|Bilder und Punktwolken| B[ROS-Gazebo-Bridge und Thermalkonverter]
    G <-->|Simulation| X[PX4 SITL]
    X <-->|Micro XRCE-DDS| N[Navigation und PX4-Adapter]
    R[RViz und Flächenauswahl] -->|Bestätigte Bahn| N
    B -->|LiDAR| N
    B -->|RGB, LiDAR und Temperatur| P[Wahrnehmung]
    N -->|Pose und Missionsphase| P
    P -->|Modulkarte und Messungen| N
    P -->|Karte und Thermalbericht| D[PDF-Erstellung]
    N -->|Missionsabschluss| D
```

[steuerung](../steuerung/README.md) koordiniert Prozesse und Anzeigen. Die [Simulation](../simulation_integration/README.md) liefert Messwerte. Nur die [Navigation](../navigation_mission/README.md) sendet Flugvorgaben an PX4. Die [Wahrnehmung](../wahrnehmung_auswertung/README.md) bestimmt Modulpositionen aus den Sensoren. Die Hotspot-Liste dient dem Vergleich nach dem Flug.

## Koordinaten und Zeit

- ROS verwendet `map` mit x nach Osten, y nach Norden, z nach oben (ENU, Meter). Die Drohne trägt `base_link` mit x nach vorne, y nach links, z nach oben (FLU).
- [px4_adapter.py](../navigation_mission/pv_navigation/pv_navigation/px4_adapter.py) übersetzt PX4-NED und Körperachsen FRD in ROS-Konventionen. Aus Nord, Ost, Abwärts wird Ost, Nord, minus Abwärts. Die dynamische Transformation verbindet `map` und `base_link`. Statische Transformationen beschreiben die Sensoren. In optischen Kameraframes zeigt z nach vorne, x nach rechts und y nach unten.
- Der lokale GNSS-Bezug steht in `MissionContext.map_origin`. Breite und Länge werden in Grad angegeben. Bei der Missions-Action beziehen sich die Vorschauhöhe auf den Startplatz und der Inspektionsabstand auf die Dachoberfläche.
- Gazebo liefert `/clock`. ROS verwendet `use_sim_time`. Für diese SITL-Konfiguration gilt [UXRCE_DDS_SYNCT = 0](../steuerung/README.md#px4-und-ros-auf-dieselbe-simulationszeit-einstellen). Die Auswertung ordnet einem Bild die Pose zum Messzeitpunkt zu. Die Konfiguration erlaubt 50 ms Synchronisationsfehler und jeweils 1 s maximales Alter für Sensoren und Pose.

## ROS-Datenfluss

Die Tabelle kürzt Standardtypen auf den Typnamen ab. Die vollständigen Felder der projektspezifischen Typen liegen in [pv_interfaces](../simulation_integration/pv_interfaces/).

| Topic | Typ | Quelle und Verwendung |
| --- | --- | --- |
| `/clock` | Clock | Gazebo liefert die Simulationszeit |
| `/fmu/out/vehicle_odometry` | VehicleOdometry | PX4 liefert die lokale Bewegung an den Adapter |
| `/pv/drone/odometry`, `/pv/gnss/fix` | Odometry, NavSatFix | Navigation veröffentlicht Pose und geografische Position |
| `/tf`, `/tf_static` | TFMessage | Navigation und Simulation verbinden Karte, Drohne und Sensoren |
| `/pv/camera/rgb/image_raw` | Image | RGB-Bild zur Erkennung |
| `/pv/camera/thermal/image_raw_gz` | Image | Rohdaten für die Temperaturkonvertierung |
| `/pv/camera/thermal/image_raw` | Image | Temperatur in °C, `32FC1`, ungültige Werte als `NaN` |
| `/pv/camera/rgb/camera_info`, `/pv/camera/thermal/camera_info` | CameraInfo | Intrinsische Parameter zur Projektion |
| `/pv/lidar/points`, `/pv/lidar/up/points`, `/pv/lidar/down/points` | PointCloud2 | Hindernisse, Steigweg, Dachhöhe und Lokalisierung |
| `/clicked_point` | PointStamped | RViz übergibt die Ecken der Fläche |
| `/pv/navigation/survey_path`, `/pv/mission/path` | Path | Geplante Dachbahnen und aktueller Sollpfad |
| `/pv/mission/context` | MissionContext | Navigation veröffentlicht UUID, Haus, Ursprung, Aktivität und Phase |
| `/pv/modules/map`, `/pv/modules/markers` | ModuleMap, MarkerArray | Wahrnehmung liefert bestätigte Module an Navigation, Bericht und RViz |
| `/pv/thermal/report` | ThermalReport | Messungen der eingefrorenen Karte |
| `/diagnostics` | DiagnosticArray | Zustände und Fehler der beteiligten Knoten |

Sensordaten verwenden das ROS-Sensorprofil. Karte, Modulmarker und Thermalbericht sind zuverlässig mit `transient_local` verfügbar. Damit kann ein später gestarteter Leser den letzten Zustand eines aktiven Publishers erhalten. Karte und Bericht erscheinen mit höchstens 2 Hz. Bei der Diagnose die UUID prüfen, da die letzte Nachricht zum vorherigen Durchlauf gehören kann.

## Aufträge und Zustandswechsel

| Schnittstelle | Typ | Wirkung |
| --- | --- | --- |
| `/pv/navigation/confirm_survey_area` | std_srvs/srv/Trigger | Prüft die Auswahl und bestätigt die Bahn |
| `/pv/navigation/clear_survey_area` | std_srvs/srv/Trigger | Entfernt die Auswahl, die Bahnplanung und die orange Flugspur |
| `/pv/navigation/start_sitl_survey_flight` | std_srvs/srv/Trigger | Fordert einen Dachflug mit Thermalprüfung an |
| `/pv/mission/inspect_house` | [InspectHouse](../simulation_integration/pv_interfaces/action/InspectHouse.action) | Alternativer Start mit Ziel, Ausdehnung, Höhen, Thermaloption, Feedback und Ergebnis |
| `/pv/modules/freeze` | [FreezeModuleMap](../simulation_integration/pv_interfaces/srv/FreezeModuleMap.srv) | Fordert für die laufende UUID eine unveränderliche Momentaufnahme an |

1. **SURVEY** — Die bestätigte Vorschau bestimmt die Route. Die Kartierung beginnt am ersten Dachwegpunkt. Der Detektor sucht farblich und geometrisch passende Kandidaten. LiDAR und Pose liefern die räumliche Lage. Wiederholte Sichtungen werden zusammengeführt.
2. **PLANNING** — Die Navigation fordert die Karte an. `mission_id` und `revision` identifizieren den eingefrorenen Stand. Bei deaktivierter Thermaloption folgt der Rückflug.
3. **INSPECTION** — Die Gegenrichtung ermöglicht die Messung der zuvor kartierten Module. Der Thermalbericht verweist über `mission_id` und `module_map_revision` auf die Karte. `module_id` verbindet eine Messung mit genau einem Modul dieser Karte.
4. **RETURNING** — Die Navigation prüft den Rückweg und fordert die Landung an. Auch nach fehlender Dachmessung kann die Drohne zum Start zurückkehren.
5. **FINISHED oder FAILED** — Landung und Disarm allein belegen keine vollständige Inspektion. Das [PDF-Skript](../wahrnehmung_auswertung/pv_perception/scripts/pv_report.py) wartet auf FINISHED, eine nicht leere eingefrorene Karte und den zugehörigen Thermalbericht. Ein Abbruch erzeugt keinen automatischen Abschlussbericht.

## Messwerte beurteilen

[ModuleMeasurement](../simulation_integration/pv_interfaces/msg/ModuleMeasurement.msg) enthält Sensorzeit, Mittelwert, Maximum, Pixelzahl und Begründung. Die [Parameterdatei](../wahrnehmung_auswertung/pv_perception/config/perception.yaml) legt unter anderem mindestens 30 gültige Innenpixel, 10 % Randabzug pro Seite, maximal 60° Blickwinkel, höchstens 5 % Verdeckung und 10 K Hotspot-Schwelle zwischen Maximum und Mittelwert fest.

| Code | Zustand | Konsequenz |
| ---: | --- | --- |
| 0 | UNOBSERVED | Noch keine Beobachtung |
| 1 | REJECTED | Grund in `reason` prüfen |
| 2 | VALID_NORMAL | Gültige Messung ohne Hotspot |
| 3 | VALID_HOTSPOT | Gültige Messung mit Hotspot |

## Live-Diagnose

Nach [Aktivierung der ROS-Umgebung](INSTALLATION.md#ros-im-terminal) bei laufender Simulation einzeln ausführen. Daueranzeigen mit Strg+C beenden.

```bash
ros2 topic info -v /pv/lidar/down/points
ros2 run tf2_ros tf2_echo map base_link
ros2 topic echo /diagnostics --once
ros2 action info /pv/mission/inspect_house
ros2 interface show pv_interfaces/action/InspectHouse
ros2 topic echo /pv/modules/map --qos-durability transient_local --once
ros2 topic echo /pv/thermal/report --qos-durability transient_local --once
```
