# Ubuntu 24.04 Desktop einrichten

[Projektübersicht](../README.md) · [Bedienung](../steuerung/README.md) · [Tests](TESTPLAN.md)

## 1. System vorbereiten

Verwende Ubuntu 24.04 Desktop mit Bash, grafischer Sitzung, Internetzugang und einem normalen Benutzer mit sudo-Rechten. Native Installation oder VM mit 3D-Beschleunigung sind möglich. Zielarchitekturen sind amd64 und arm64. Als Richtwert für eine VM empfehlen sich mindestens vier CPU-Kerne, 8 GB RAM und 60 GB **freier** Plattenplatz. Gazebo und RViz profitieren von mehr RAM und einer beschleunigten OpenGL-Ausgabe.

```bash
. /etc/os-release
echo "$PRETTY_NAME"
dpkg --print-architecture
df -h "$HOME"
free -h
echo "$DISPLAY $WAYLAND_DISPLAY"
```

Öffne ein frisches Terminal ohne Conda, venv oder automatisch geladene ROS-Arbeitsordner. Verwende einen Pfad ohne Leerzeichen auf dem Linux-Dateisystem. Geteilte VM-Ordner unterstützen symbolische Links und Ausführungsrechte teils nur eingeschränkt.

## 2. Quellcode holen

```bash
sudo apt update
sudo apt install -y git
git clone https://github.com/SchweiFlo261099/ros2-pv-inspection.git ~/ros2-pv-inspection
cd ~/ros2-pv-inspection
git rev-parse HEAD
```

Der Starter liest die Revision der Simulationsmodelle aus Git. Deshalb ist ein Klon erforderlich. Wenn der Ordner schon existiert, prüfe mit `git status -sb` und `git remote -v`, ob er zum Projekt gehört.

## 3. Plattform installieren

Bei bestehendem `~/pv_platform` direkt zu [Vorhandene Plattform](#vorhandene-plattform) springen. Auf einem neuen System im Projektordner ausführen.

```bash
bash setup/install.sh
```

Das [Installationsskript](../setup/install.sh) fordert für Systemänderungen sudo an. Starte das Skript selbst als normaler Benutzer. Es lädt externe Quellen und führt das Ubuntu-Setup von PX4 aus. Dieses installiert auch Python-Abhängigkeiten und kann Benutzergruppen ändern. Verwende für eine isolierte Installation eine eigene Ubuntu-VM.

| Schritt | Was passiert | Wo nachsehen |
| --- | --- | --- |
| 1 | Universe, bei Bedarf ROS-Paketquelle, ROS 2 Jazzy Desktop, RViz, ROS-Gazebo-Bridge, Fields2Cover, OpenCV, PCL, Eigen, Matplotlib und Build-Werkzeuge installieren | `/opt/ros/jazzy` |
| 2 | PX4 mit Submodulen, Micro XRCE-DDS Agent, px4_msgs und PX4 ROS 2 Interface Library auschecken | [Vier feste Git-Revisionen](../setup/versions.lock) |
| 3 | PX4-Werkzeuge ohne NuttX sowie Gazebo Harmonic installieren und das SITL-Ziel bauen | `~/pv_platform/PX4-Autopilot/build/px4_sitl_default` |
| 4 | ROS-Abhängigkeiten mit rosdep auflösen und die Fremdpakete mit colcon bauen | `~/pv_platform/vendor_ws` |
| 5 | Projekt verknüpfen, bauen und lokal prüfen | `~/pv_inspection_ws` |

Die vier Git-Revisionen sind festgelegt. Ubuntu-Pakete, die Einrichtung der ROS-Quelle und transitive Downloads folgen den verfügbaren Paketständen. Nach einer Aufforderung zum Neustart Ubuntu vor der ersten Mission neu starten.

**Abbruch während der Installation** — Ursache in der ersten Fehlermeldung suchen. Bei knappem RAM oder unterbrochenem Download nach der Korrektur in einem frischen Terminal fortsetzen.

```bash
cd ~/ros2-pv-inspection
CMAKE_BUILD_PARALLEL_LEVEL=1 bash setup/install.sh --resume
```

Das Skript prüft die Markierung `~/pv_platform/.pv-install-started`, die Quellen und vorhandenen Git-Stände. Es führt die Schritte erneut aus. Ein erfolgreicher Abschluss entfernt die Markierung.

## Vorhandene Plattform

Wenn PX4 und der Vendor-Workspace bereits passend unter `~/pv_platform` installiert sind, genügen nach dem Klonen diese Befehle in einem frischen Terminal.

```bash
cd ~/ros2-pv-inspection
bash setup/build.sh
bash setup/check.sh
```

[build.sh](../setup/build.sh) verlinkt die drei Quellverzeichnisse nach `~/pv_inspection_ws/src`. colcon baut die vier Projektpakete in Abhängigkeitsreihenfolge. Ein anderer Checkout am gleichen Linkziel führt zum Abbruch. Prüfe mit `ls -l ~/pv_inspection_ws/src` die Ziele. Sichere bei einem Wechsel den bisherigen Arbeitsordner unter einem freien Namen und baue in einem neuen Arbeitsordner. Die PX4-Parameter bleiben bei gemeinsam genutzter Plattform erhalten.

[check.sh](../setup/check.sh) überprüft Programme, Git-Versionen, Paketpfade, Python-Importe, beide GLB-Modelle und die Hotspot-Konfiguration. Der letzte Schritt meldet `OK: Plattform, Pakete, Python-Importe, Modelle und Hotspot-Konfiguration.` Bei Versionsabweichungen eine getrennte Ubuntu-Umgebung verwenden oder die Plattform gezielt mit `setup/versions.lock` abgleichen.

## 4. Erster Start

```bash
cd ~/ros2-pv-inspection
bash steuerung/pv-hauswelt-start.sh --seed 42 --hotspots 2
```

Vor dem ersten Flug [die Zeitbasis in Fenster 02 prüfen](../steuerung/README.md#px4-und-ros-auf-dieselbe-simulationszeit-einstellen). Anschließend dem [Testplan](TESTPLAN.md) folgen. Parallel laufende Simulationen können dieselben Ports, ROS-Namen und PX4-Parameter verwenden. Immer nur eine Instanz starten.

## ROS im Terminal

Die Startskripte laden ihre Umgebung selbst. Für manuelle `ros2`-Befehle in jedem zusätzlichen Terminal in dieser Reihenfolge laden.

```bash
source /opt/ros/jazzy/setup.bash
source ~/pv_platform/vendor_ws/install/setup.bash
source ~/pv_inspection_ws/install/setup.bash
ros2 pkg prefix pv_navigation
```

Der Pfad muss auf `~/pv_inspection_ws/install/pv_navigation` zeigen. Wenn eine ältere Installation erscheint, automatisch geladene Umgebungen in der Shell-Konfiguration prüfen.

## Aktualisieren und Fehler eingrenzen

Nach der Landung die Simulation beenden. Im frischen Terminal bei sauberem Git-Status fortfahren.

```bash
cd ~/ros2-pv-inspection
git status -sb
git pull --ff-only
bash setup/build.sh && bash setup/check.sh
```

| Symptom | Nächster Schritt |
| --- | --- |
| APT findet Jazzy nicht | Ubuntu-Version, Internetzugriff und Ausgabe von `sudo apt update` prüfen. Danach `apt-cache policy ros-jazzy-desktop` ausführen. |
| C++-Compiler wird beendet | RAM und freien Speicher prüfen. Mit `CMAKE_BUILD_PARALLEL_LEVEL=1 bash setup/build.sh` bauen. Protokolle stehen unter `~/pv_inspection_ws/log/latest_build/`. |
| Python-Import schlägt fehl | `which python3` und `python3 -m site` prüfen. Ubuntu-Python mit geladenen ROS-Umgebungen verwenden. |
| Gazebo oder RViz bleibt schwarz | `glxinfo -B` prüfen, grafische Anmeldung und VM-Grafiktreiber kontrollieren. Zum Vergleich bei einem neuen Start `LIBGL_ALWAYS_SOFTWARE=1` vor den Startbefehl setzen. Software-Rendering kann die Simulation stark verlangsamen. |
| Simulation läuft, Messungen fehlen | [Zeitstempel, TF und Topics prüfen](ARCHITEKTUR.md). Die Ausgabe des ersten fehlgeschlagenen Fensters sichern. |
