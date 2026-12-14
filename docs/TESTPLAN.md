# Abnahme der PV-Inspektion

[Installation](INSTALLATION.md) · [Fenster und Bedienung](../steuerung/README.md) · [Messwerte und Fehlerzustände](ARCHITEKTUR.md)

Dieses Protokoll trennt Softwareprüfung, Sensorprüfung und Flug. Für die Abnahme den Git-Stand, die verwendete Plattform, die Startoptionen und das Ergebnis jedes Dachs festhalten. Die Kurzflächen decken jeweils nur einen Teil des Dachs ab.

## A. Ohne Simulation

Auf einer neuen Ubuntu-Installation zuerst [die Plattform einrichten](INSTALLATION.md). Für den Test eines frischen Klons bei vorhandener Plattform im Projektordner beginnen.

```bash
cd ~/ros2-pv-inspection
git rev-parse HEAD
git status --short
bash setup/build.sh && bash setup/check.sh
```

Erwartet werden vier fertig gebaute ROS-Pakete und die OK-Meldung. Bei einem Fehler hier anhalten. Für die Einzeltests anschließend die Umgebung laden.

```bash
source /opt/ros/jazzy/setup.bash
source ~/pv_platform/vendor_ws/install/setup.bash
source ~/pv_inspection_ws/install/setup.bash
python3 navigation_mission/pv_navigation/test/check_sitl_navigation.py -v
python3 -m pytest -q simulation_integration/pv_simulation/test/test_hotspots.py
cd ~/pv_inspection_ws
colcon test --packages-select pv_perception --ctest-args -R 'test_'
colcon test-result --verbose
```

Die Navigation arbeitet hier mit Testobjekten. Die Hotspot-Tests prüfen die Platzierungslogik. Die C++-Tests decken Erkennung, räumliche Lokalisierung, Zuordnung und Thermalauswertung ab. Erwartet werden `OK`, bestandene pytest-Fälle und null Fehler in colcon.

## B. Laufende Simulation am Boden

In einem frischen Terminal starten und die im Terminal ausgegebenen Hotspot-Positionen für beide Häuser aufbewahren.

```bash
cd ~/ros2-pv-inspection
bash steuerung/pv-hauswelt-start.sh --seed 42 --hotspots 2
```

- [ ] Eine x500_pv steht zwischen beiden Häusern. Fenster 07 zeigt beide Gebäude.
- [ ] [PX4-Zeit](../steuerung/README.md#px4-und-ros-auf-dieselbe-simulationszeit-einstellen) geprüft. Nach einer Änderung mit demselben Seed und derselben Anzahl neu gestartet.
- [ ] Nach der Bereitschaftsmeldung zeigen Fenster 10 und 11 aktuelle Positions- und Sensordaten.

In einem zweiten Terminal [ROS laden](INSTALLATION.md#ros-im-terminal), dann den Integrationstest ausführen.

```bash
cd ~/ros2-pv-inspection
python3 simulation_integration/pv_simulation/scripts/verify_integration.py
```

Das Skript beobachtet etwa sechs Sekunden lang die laufenden Daten. Bei `FAIL` zuerst die genannten Topics, Frames und Diagnosen in Fenster 04 und 11 prüfen. Erst nach bestandener Sensorprüfung fortfahren.

## C. Zwei reproduzierbare Kurzflüge

1. Bei leerer Auswahl im Projektordner `bash steuerung/testflaeche.sh house_01` ausführen. Die blaue Bahn muss über der oberen Modulreihe von Haus 1 liegen.
2. Mit `bash steuerung/pv-dachflug-start.sh` **einmal** starten. `success=True` bestätigt die Annahme. Während des Anflugs die orange Spur beobachten.
3. Fenster 09 und 12 prüfen. Am Dach sollen Module kartiert werden. Nach dem Einfrieren der Karte folgt die Inspektion in Gegenrichtung. Beim Übergang zwischen Moduloberkante und Dach auf wiederholtes Auf- und Absteigen achten.
4. Rückflug, Landung, Disarm und Hold abwarten. Die Abschlussmeldung und den neuen PDF-Pfad aus Fenster 13 festhalten. Bei einem vorzeitigen Rückflug wegen fehlender Dachmessung den Versuch als unvollständig protokollieren.
5. In Fenster 08 **L** und **Enter** drücken. Auswahl, blaue Bahn und orange Flugspur müssen verschwinden. Vor dem nächsten Flug darf die alte Spur nicht wieder erscheinen.
6. `bash steuerung/testflaeche.sh house_02` ausführen. Die Vorschau muss nun auf dem Haus westlich des Ursprungs liegen. Schritte 2 bis 5 wiederholen. Die zweite Mission benötigt eine eigene UUID und eine eigene Datei.

## D. Vollständige Dächer und PDF

Pro Mission in RViz mit **Publish Point** das jeweilige Dach umlaufend innerhalb der Kanten markieren. Bei Haus 1 der L-Form folgen. Fenster 08 mit Enter bestätigen. Alle Bahnen und Verbindungen vor dem Start prüfen. Für Haus 2 in der gemeinsamen Welt gilt der [Versatz von −36 m](../simulation_integration/README.md) gegenüber der Einzelwelt.

| Prüfung | Haus 1 | Haus 2 |
| --- | ---: | ---: |
| Vorhandene Module bei vollständiger Abdeckung | 10 | 12 |
| Platzierte Hotspots bei `--hotspots 2` | 2 | 2 |
| Erwartete ungemessene Module bei vollständigem Erfolg | 0 | 0 |

- [ ] Modulpositionen mit den sichtbaren Panels vergleichen. Dachflächen ohne Modul dürfen keine zusätzliche Erkennung liefern. Auch fehlende und doppelte Module zählen.
- [ ] Für jedes Modul die Messung der passenden Kartenrevision prüfen. Zustände 2 und 3 sind gültig. Positionen der roten Module mit den protokollierten Hotspots vergleichen. Die laufende Modul-ID ist unabhängig von der Panelnummer der Simulation.
- [ ] Das neue PDF aus Fenster 13 öffnen. Auf Seite 1 Dachansicht, Markierungen und Maximaltemperaturen, auf Seite 2 Zuordnung, Mittelwert, Maximum und Bewertung prüfen. Eine ältere Datei ist kein Nachweis für die aktuelle Mission.
- [ ] Nach der letzten Landung im Projektordner `bash steuerung/pv-simulation-stop.sh` ausführen.

Optional einen Vergleichslauf mit `--seed 42 --hotspots 0` durchführen. Bei vollständiger Erkennung und gültigen Messungen sollte kein Modul als Hotspot erscheinen.

## Protokoll zum Kopieren

| Feld | Eintrag |
| --- | --- |
| Datum, Prüfer, Git-SHA | |
| Ubuntu, Architektur, VM oder nativ | |
| Neuinstallation oder vorhandene Plattform | |
| Build, Offline-Tests, Sensorprüfung | |
| Haus, Auswahl, Seed, Hotspots | |
| UUID, Kartenrevision, PDF-Datei | |
| Module erwartet / erkannt / gültig gemessen | |
| Hotspots erwartet / erkannt / Positionen korrekt | |
| Höhenverlauf, Rückflug, Landung, Spur gelöscht | |
| Ergebnis, erste Fehlermeldung und Fenster | |
