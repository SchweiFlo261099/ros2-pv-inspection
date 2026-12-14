# PV-Inspektion mit einer simulierten Drohne

Eine Dachfläche in RViz markieren, Solarmodule aus RGB- und LiDAR-Daten kartieren und auffällige Temperaturen im PDF nachvollziehen. Das Projekt verbindet **ROS 2 Jazzy**, **PX4 SITL** und **Gazebo Harmonic** auf **Ubuntu 24.04 Desktop**.

[Installation](docs/INSTALLATION.md) · [Fluganleitung](steuerung/README.md) · [Architektur und ROS-Schnittstellen](docs/ARCHITEKTUR.md) · [Testprotokoll zum Ausfüllen](docs/TESTPLAN.md)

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
