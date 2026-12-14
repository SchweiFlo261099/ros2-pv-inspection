# Navigation und Mission

[pv_navigation](pv_navigation/pv_navigation/) verbindet die in RViz gewählte Dachfläche mit PX4 SITL. [Datenfluss und ROS-Typen](../docs/ARCHITEKTUR.md) · [Testplan](../docs/TESTPLAN.md)

| Einstieg im Python-Paket | Verantwortung |
| --- | --- |
| `px4_adapter.py`, `gnss*.py`, `map_origin.py` | Telemetrie, lokale Kartenkoordinaten, GNSS und TF |
| `survey_area.py`, `survey_geometry.py`, `survey_route.py` | Polygon aus Klicks, Geometrie, Fields2Cover und Sortierung der Bahnen |
| `survey_flight_preview.py` | Vorschau für die Kontrolle vor dem Flug |
| `sitl_follow_survey.py`, `mission_action.py` | Startauftrag, Phasen, Feedback, Messpunkte, Rückflug und Landung |
| `lidar_flight.py` | Abstand zur Dachoberkante und Hindernisprüfung |
| `sitl_takeoff_hold_land.py` | Separater SITL-Test für Start, Halten und Landung |

Die Bahnen enden bis zu 60 cm innerhalb der markierten Fläche. Pro Ende wird höchstens ein Viertel der Bahnlänge abgezogen. So bleibt bei kurzen Bahnen ein nutzbarer Abschnitt. Die Vorschau zeigt, wo der Mittelstrahl über dem Dach bleiben muss. Bei einer L-Form auch die Verbindungen zwischen den Bahnen kontrollieren.

## Dachflug in Gazebo testen

Starte die [Hauswelt](../steuerung/README.md) mit `--build`. Bestätige die Fläche
in RViz oder verwende bei leerer Auswahl `bash steuerung/testflaeche.sh`.
Prüfe die blaue Vorschau. Die Auswahl und der Start des Knotens lösen keinen Flug aus.

Wähle für denselben Flug genau einen Startweg.

- **Start per Skript** mit `bash steuerung/pv-dachflug-start.sh`. Die Mission
  umfasst die thermische Inspektion.
- **Action** über `/pv/mission/inspect_house`. Fenster 09 gibt den vollständigen
  Befehl für die aktuelle Vorschau aus. Kopiere ihn in ein Terminal mit aktivierter
  [ROS-Umgebung](../docs/INSTALLATION.md#ros-im-terminal). Der Aufruf startet die Mission.
  Mit `thermal_enabled` auf `false` endet die Erkundung nach dem Einfrieren
  der Karte mit dem Rückflug. Der Thermalbericht bleibt leer.

Die Action verwendet die bestätigten Bahnen. Ziel ist die geografische Mitte
ihres achsenparallelen Begrenzungsrechtecks mit 25 cm Rand je Seite. Haus,
Ziel, Abmessungen, Vorschauhöhe über dem Startplatz (3 bis 16 m) und 4 m
Dachabstand müssen passen. Freie GNSS-Ziele ohne bestätigte Dachroute werden
abgelehnt. Beide Startwege steigen am Startplatz auf die Vorschauhöhe. Der Aufwärts-LiDAR
prüft den Steigweg. Hindernisse entlang der Strecke werden während des Flugs geprüft.
`/pv/mission/path` zeigt den jeweiligen geometrischen Sollpfad. Die tatsächliche
Höhenregelung hält rund 4 m Abstand zur lokalen Oberkante. Im Umkreis von 1,65 m
zählen für eine höhere Fläche mindestens drei Messpunkte innerhalb eines
Höhenbands von 8 cm. Bei der X500 in Gazebo treffen einige Randstrahlen
dauerhaft auf nahe Flächen. Nur bei der Suche nach der Oberkante werden in den
äußersten sechs Spalten beider Seiten Vorwärtstiefen unter 18 cm ausgeblendet.
Der Mittelstrahl prüft weiterhin, ob die Drohne über dem Dach ist. Bei fehlendem Mittelstrahl müssen alle vier direkten
Nachbarn gültig sein und ihre Höhen innerhalb von 15 cm liegen.

### Was ihr beim gemeinsamen Test prüfen könnt

1. Mit Haus 1 und danach Haus 2 die [Kurztests](../steuerung/README.md) mit Seed 42
   vorbereiten. Für die Action den Befehl aus Fenster 09 verwenden.
2. Fortschritt und UUID verfolgen. Nach SURVEY und PLANNING müssen bei aktiviertem
   Thermalmodus INSPECTION und RETURNING folgen. Der Bericht muss zur eingefrorenen
   Revision passen. Ein Hotspot zählt als gültige Messung.
3. FINISHED und Erfolg erst nach Landung und Disarm erwarten. Fehlende Messungen
   müssen das Ergebnis unvollständig machen. Den PDF-Bericht bei aktivem Thermalmodus
   mit den tatsächlich bestätigten Modulen vergleichen.
4. Abbruch separat in Gazebo testen. Ein Action-Cancel fordert die PX4-Landung
   an der aktuellen Position an. Erst die bestätigte Landung mit Disarm beendet
   den laufenden Flug als abgebrochen. Bei fehlender Bestätigung Fehlertext,
   PX4-Zustand und `/diagnostics` prüfen.

Offline-Prüfung vom Repository-Stamm mit
`python3 navigation_mission/pv_navigation/test/check_sitl_navigation.py -v`.
Sie ersetzt ROS und PX4 durch Testobjekte und startet keine Simulation.

Nur dieser Bereich sendet Flugvorgaben an PX4. Das Paket verwendet die gemeinsamen Typen aus `pv_interfaces`.
