# Simulation und Integration

[Installation](../docs/INSTALLATION.md) · [Komplettstart](../steuerung/README.md) · [ROS-Schnittstellen](../docs/ARCHITEKTUR.md)

## Welten und Bezugspunkt

Die Drohne startet am lokalen Ursprung. Die Hausposition bezeichnet den Modellursprung in Metern. Die Dachkontur und die Panelpositionen liegen relativ dazu versetzt.

| Modell | Module | x in der Einzelwelt | x in der gemeinsamen Welt |
| --- | ---: | ---: | ---: |
| [house_01](pv_simulation/worlds/house_01.sdf) | 10 | 10 | 10 |
| [house_02](pv_simulation/worlds/house_02.sdf) | 12 | 18 | −18 |

[hauspaar.py](../steuerung/hauspaar.py) erzeugt beim gemeinsamen Start eine temporäre Welt und die RViz-Ansicht. Haus 2 und seine Hotspots verschieben sich dabei um −36 m auf der x-Achse. Die beiden GLB-Dateien enthalten die sichtbaren Gebäude. Das SDF definiert unter anderem die Kollisionsgeometrie. Bei Modelländerungen Sichtbild, LiDAR und Hotspot-Positionen gemeinsam kontrollieren.

## Hotspots

Die [Kandidatenliste](pv_simulation/config/hotspot_candidates.yaml) enthält die zulässigen Positionen. [spawn_random_hotspots.py](pv_simulation/scripts/spawn_random_hotspots.py) stellt die Logik für die Einzelwelten bereit. Der Komplettstart übernimmt die Platzierung automatisch. Bei gleicher Konfiguration reproduziert ein Seed die Auswahl. Die IDs der später erkannten Module hängen von der Beobachtungsreihenfolge ab.

```bash
cd ~/ros2-pv-inspection
# Nur die Auswahl und Weltkonfiguration prüfen, ohne Gazebo zu starten
python3 steuerung/hauspaar.py --house both --count 2 --seed 42 --check-world both_world
```

Für einen Vergleich ohne Defekte beim [Start](../steuerung/README.md) `--hotspots 0` verwenden. Bei beiden Häusern gilt eine Obergrenze von zehn pro Haus. Für zwölf Hotspots steht `--house house_02 --hotspots 12` zur Verfügung. Zwischen Versuchen die Simulation beenden.

## Sensoren der x500_pv

Die [Modellbeschreibung](pv_simulation/models/x500_pv/model.sdf) legt Pose, Sichtfeld und Sollrate fest. Die gemessene Rate pro realer Sekunde sinkt bei langsamer Simulation.

| Sensor | Auflösung | Sollrate | Aufgabe |
| --- | ---: | ---: | --- |
| RGB | 640 × 480 | 10 Hz | Modulumrisse erkennen |
| Thermalkamera | 320 × 240 | 5 Hz | Temperatur pro Modul bestimmen |
| Rundum-LiDAR | 360 × 16 | 10 Hz | Flugkorridor beobachten |
| Abwärts-LiDAR | 65 × 49 | 10 Hz | Dachabstand bestimmen und Module räumlich zuordnen |
| Aufwärts-LiDAR | 33 × 25 | 10 Hz | Freiraum beim Steigen prüfen |

Die [Bridge](pv_simulation/config/bridge.yaml) überträgt Sensordaten von Gazebo nach ROS. Der [Thermalkonverter](pv_simulation/pv_simulation/thermal_converter_node.py) skaliert ganzzahlige Rohwerte mit 0,01 Kelvin pro Schritt, zieht 273,15 ab und markiert ungültige Pixel als `NaN`. Die Auswertung erwartet das konvertierte Gleitkommabild.

Bei laufender Simulation nach dem [Laden der ROS-Umgebung](../docs/INSTALLATION.md#ros-im-terminal) mit `python3 simulation_integration/pv_simulation/scripts/verify_integration.py` aus dem Repository prüfen. [pv_interfaces](pv_interfaces/) enthält die gemeinsamen Nachrichten, den Service zum Einfrieren der Karte und die Missions-Action. Nach Typänderungen alle vier Pakete erneut bauen.
