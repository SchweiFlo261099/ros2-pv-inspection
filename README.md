# PV-Inspektion mit einer simulierten Drohne

Eine Dachfläche in RViz markieren, Solarmodule aus RGB- und LiDAR-Daten kartieren und auffällige Temperaturen im PDF nachvollziehen. Das Projekt verbindet **ROS 2 Jazzy**, **PX4 SITL** und **Gazebo Harmonic** auf **Ubuntu 24.04 Desktop**.

[Installation](docs/INSTALLATION.md) · [Fluganleitung](steuerung/README.md) · [Architektur und ROS-Schnittstellen](docs/ARCHITEKTUR.md) · [Troubleshooting](#troubleshooting) · [Testprotokoll zum Ausfüllen](docs/TESTPLAN.md)

> **Nur Simulation.** Die Steuerung ist auf eine lokale PX4-SITL-Instanz und die mitgelieferten Gazebo-Modelle ausgelegt. Keine reale Drohne anschließen. Für einen Durchlauf genau ein Dach wählen.

## Erster Start

In einer grafischen Ubuntu-Sitzung mit Internet und sudo. Plane für eine frische Installation mindestens 60 GB freien Speicher ein. Wer bereits `~/pv_platform` hat, folgt stattdessen der [Anleitung zur Wiederverwendung](docs/INSTALLATION.md#vorhandene-plattform).

```bash
sudo apt update
sudo apt install -y git
git clone https://github.com/SchweiFlo261099/ros2-pv-inspection.git ~/ros2-pv-inspection
cd ~/ros2-pv-inspection
bash setup/install.sh
```

Der Installer richtet Paketquellen und Abhängigkeiten ein, baut PX4 sowie die ROS-Pakete und prüft die Installation. Er startet keinen Flug. Nach einem gegebenenfalls angeforderten Neustart in einem neuen Ubuntu-Terminal fortfahren.

```bash
cd ~/ros2-pv-inspection
bash steuerung/pv-hauswelt-start.sh --seed 42 --hotspots 2
```

1. **Zeitbasis prüfen.** In Fenster 02 am Prompt `pxh>` den Befehl `param show UXRCE_DDS_SYNCT` eingeben. Für dieses Setup ist `0` erforderlich. Bei `1` [Parameter speichern und neu starten](steuerung/README.md#px4-und-ros-auf-dieselbe-simulationszeit-einstellen). Dieselben Startoptionen wiederverwenden.
2. **Fläche wählen.** Auf „ROS-Simulation mit x500_pv bereit“ warten. In Fenster 07 über **Publish Point** die Dachecken der Reihe nach setzen und in Fenster 08 mit **Enter** bestätigen. Für den ersten kurzen Versuch alternativ bei leerer Auswahl `bash steuerung/testflaeche.sh house_01` im Projektordner ausführen.
3. **Vorschau prüfen.** Die blaue Bahn muss über dem gewählten Dach verlaufen. Erst dann in einem freien Terminal den Flug starten.

```bash
cd ~/ros2-pv-inspection
bash steuerung/pv-dachflug-start.sh
```

4. **Ergebnis prüfen.** Fenster 09 zeigt den Flugverlauf, Fenster 10 den PX4-Zustand und Fenster 13 den PDF-Pfad unter `~/pv_berichte/`. Ein angenommener Startauftrag bestätigt nur den Start. Für die vollständige Mission auf Messungen, Rückflug, Landung und Abschlussmeldung warten.
5. **Wiederholen oder beenden.** Nach der Landung und Hold in Fenster 08 **L** und **Enter** drücken, um Auswahl, Planung und orange Flugspur zu löschen. Für Haus 2 eine neue Fläche wählen. Zum Beenden nach der Landung im Projektordner `bash steuerung/pv-simulation-stop.sh` ausführen.

## Was während des Flugs passiert

| Phase | Aufgabe | Ergebnis |
| --- | --- | --- |
| Anflug und Erkundung | Die Navigation plant Ost-West-Bahnen und aktiviert die Kartierung am ersten Dachwegpunkt. | Bestätigte Module mit ID und räumlicher Lage |
| Planung | Die Wahrnehmung friert die Modulkarte ein. | Konstante Kartenrevision für alle weiteren Messungen |
| Inspektion | Die Drohne folgt den erkundeten Bahnen in Gegenrichtung und besucht die Messpunkte. | Temperaturwerte und Bewertung pro Modul |
| Rückflug und Abschluss | Die Drohne kehrt bei freiem Korridor direkt zum Startplatz zurück und landet. | Bei erfolgreicher Thermalmission ein PDF pro Missions-ID |

Die wesentlichsten Grenzen sind die in der Simulation verwendeten Modulfarben, die Sichtbarkeit aus der Kamera und die Dachgeometrie. Ein Messausfall kann zum vorzeitigen Rückflug führen. Die Auswertung dient der Demonstration.

## Troubleshooting

Die Fensternummern beziehen sich auf den Komplettstart mit `pv-hauswelt-start.sh`. Bei `success=False` zuerst das Feld `message` lesen. **Fenster 09** zeigt den Ablauf der Mission, **Fenster 10** den aktuellen PX4-Status.

### PX4 meldet „PX4 muss am Boden, disarmed und startbereit sein.“

Diese Meldung fasst mehrere Prüfungen zusammen. `Disarmed` bedeutet, dass die Motoren gesperrt sind. Zusätzlich muss PX4 unter anderem die Landung und einen erfolgreichen Preflight-Check melden.

1. **Fenster 10 zeigt `Armed`.** Keinen zweiten Flug starten. In Gazebo prüfen, ob die Simulation läuft. Bei einer Pause die Simulation fortsetzen und Rückflug, Landung und automatisches Disarm abwarten. Kein Disarm erzwingen.
2. **Die Drohne steht am Boden, bleibt aber `Armed`.** In Fenster 09 nach der Landebestätigung und in der PX4-Konsole (02) nach Warnungen suchen. Bleibt der Zustand bei laufender Simulationszeit unverändert, die erste Warnung sichern und die [lokale Simulation neu starten](#simulation-neu-starten).
3. **Fenster 10 zeigt schon `Disarmed`.** Auf `Failsafe aktiv` achten und die Preflight-Meldungen in Fenster 02 prüfen. Nach einem Flug wartet die Navigation bis zu zehn Sekunden Simulationszeit auf Hold und einen erfolgreichen Preflight-Check. Bei einem Zeitlimit zuerst die gemeldete Ursache beheben.
4. **Vor dem nächsten Flug** in Fenster 09 auf „Hold aktiv. PX4 startbereit für den nächsten Dachflug.“ achten. In Fenster 08 mit **L** und **Enter** die alte Auswahl löschen, das Dach neu wählen und die blaue Vorschau prüfen.

### Start, Sensoren und Auswertung

| Symptom | Was hilft |
| --- | --- |
| Der Flugservice antwortet nicht oder der Aufruf läuft in ein Zeitlimit | In 09 und 10 prüfen, ob der Flug bereits läuft. Den Auftrag erst erneut senden, wenn kein Flug aktiv ist, der Flugknoten in 09 läuft und die Simulation bereit ist. |
| PX4-Status, Position oder Landemeldung fehlen | Gazebo fortsetzen, falls pausiert. In 10 auf aktuelle Positionsdaten und einen gültigen GNSS-Fix warten. Bei der Meldung zur SITL-Instanz prüfen, ob genau eine lokale Simulation läuft. |
| In RViz fehlt die blaue Bahn oder die alte Flugspur ist noch sichtbar | Nach der Landung und Hold in 08 **L** und **Enter** drücken. In 07 mit **Publish Point** die Ecken eines einzelnen Dachs der Reihe nach setzen und in 08 mit **Enter** bestätigen. |
| In Fenster 11 fehlen Sensorwerte | In 04 die Bridge-Meldungen prüfen. In einem zweiten Terminal [ROS laden](docs/INSTALLATION.md#ros-im-terminal) und im Projektordner `python3 simulation_integration/pv_simulation/scripts/verify_integration.py` ausführen. Die bei `FAIL` genannten Topics und Koordinatensysteme prüfen. |
| RGB-Bilder kommen an, aber `rgb_images_with_tf` bleibt bei null | In 02 am Prompt `pxh>` mit `param show UXRCE_DDS_SYNCT` den Wert prüfen. Bei `1` nach der [Anleitung zur Simulationszeit](steuerung/README.md#px4-und-ros-auf-dieselbe-simulationszeit-einstellen) auf `0` umstellen, speichern und neu starten. Danach prüfen, ob der Zähler steigt. |
| „Dachmessung fehlt oder ist ungültig“ und die Drohne kehrt früh zurück | Rückflug abwarten. In 11 den LiDAR nach unten prüfen. Liegt ein Wendepunkt am Dachrand, die Auswahl weiter ins Dachinnere ziehen und die Vorschau erneut kontrollieren. |
| Die Drohne ist gelandet, aber das PDF fehlt | In 09 nach `FINISHED` oder `FAILED` suchen. Bei `FAILED` die erste Fehlermeldung im Flugverlauf prüfen. Bei `FINISHED` in 12 prüfen, ob die eingefrorene Karte Module enthält und der Thermalbericht zu Missions-ID und Kartenrevision passt. Fenster 13 meldet den Pfad unter `~/pv_berichte/`. |

### Simulation neu starten

Nur für die lokale Gazebo-Simulation am Boden. Falls das Startskript noch läuft, zuerst im Startterminal **Strg+C** drücken. In einem freien Ubuntu-Terminal den bisherigen Lauf beenden und mit denselben Optionen neu starten. Das Beispiel verwendet die Werte aus dem ersten Start.

```bash
cd ~/ros2-pv-inspection
bash steuerung/pv-simulation-stop.sh
bash steuerung/pv-hauswelt-start.sh --seed 42 --hotspots 2
```

Auf „ROS-Simulation mit x500_pv bereit“ warten, die Zeitbasis prüfen und die Dachfläche neu auswählen. Bei fehlenden Paketen, Build-Fehlern oder einem schwarzen Gazebo-Fenster hilft die [Installationsdiagnose](docs/INSTALLATION.md#aktualisieren-und-fehler-eingrenzen).

## Wegweiser durch das Repository

| Verzeichnis | Inhalt |
| --- | --- |
| [setup](setup/) | Installation, feste Git-Versionen, Build und Systemprüfung |
| [steuerung](steuerung/README.md) | Gesamtstart, Dachauswahl, RViz, Überwachung und Stopp |
| [simulation_integration](simulation_integration/README.md) | Hausmodelle, x500-Sensoren, Gazebo-Bridge und gemeinsame Nachrichtentypen |
| [navigation_mission](navigation_mission/README.md) | GNSS, Bahnplanung, LiDAR-Regelung, Missionsablauf und PX4 |
| [wahrnehmung_auswertung](wahrnehmung_auswertung/README.md) | C++-Bildverarbeitung, Modulkarte, Thermalprüfung und PDF. Technische Detailseite auf Englisch. |
| [docs](docs/) | Einrichtung, Datenfluss, Diagnose und Abnahmekriterien |

Projektrollen: Paul Purkart (Simulation und Integration), Florian (Navigation und Steuerung), Marcus Reinold (Wahrnehmung und Auswertung). Die ROS-Pakete führen [Apache-2.0](LICENSE) als Lizenz. Die externen Abhängigkeiten werden separat aus ihren eigenen Quellen bezogen.
