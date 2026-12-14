# pv_perception – Perception and Thermal Evaluation

Perception part of the PV inspection drone. The package finds the PV modules on the roof,
builds a module map with stable IDs, measures every module in the thermal image after the
map has been frozen, and writes an inspection report as PDF.

One ROS 2 node does the work: `pv_perception` (executable `module_detector_node`).
The PDF report is created by `scripts/pv_report.py`.

## How it works

| Step | What happens | Code |
| --- | --- | --- |
| 1. Detect | Find modules in the RGB image by colour (HSV mask) and rectangular shape | `src/module_detector.cpp` |
| 2. Locate | Fit the roof plane from the downward LiDAR points on the module and intersect it with the camera rays through the 4 corners → position, size, tilt, uncertainty | `src/module_localizer.cpp` |
| 3. Merge | Average repeated sightings of the same module; after 3 sightings it gets a fixed ID (starting at 1, never reused) | `src/module_tracker.cpp` |
| 4. Map | Publish the module map; freeze it on request from Navigation | `src/module_detector_node.cpp` |
| 5. Thermal | In phase `INSPECTION`, project every frozen module into the thermal image, check it, measure mean and maximum temperature, decide hotspot | `src/thermal_evaluator.cpp` |
| 6. Report | Save a PDF with a top view of the roof and a table of all measurements | `scripts/pv_report.py` |

Mission rules from [the interface guide](../docs/ARCHITEKTUR.md) that the node follows:

- a new mission UUID resets everything (map, IDs, thermal report),
- data older than the mission start (`started_at`) is ignored,
- a node restarted in the middle of a mission reports "state lost" instead of an empty map,
- the camera pose is always taken from TF at the image time, never the latest pose,
- the frozen map never changes again,
- the thermal evaluation starts only after the freeze and only in phase `INSPECTION`,
- a module without a valid measurement is never reported as fault-free (temperatures `NaN`).

## Interfaces

**Subscribes**

| Topic | Type | From |
| --- | --- | --- |
| `/pv/camera/rgb/image_raw`, `/pv/camera/rgb/camera_info` | `Image` (`rgb8`), `CameraInfo` | Simulation |
| `/pv/camera/thermal/image_raw`, `/pv/camera/thermal/camera_info` | `Image` (`32FC1`, °C, `NaN` = invalid), `CameraInfo` | Simulation |
| `/pv/lidar/down/points` (parameter `lidar_topic`) | `PointCloud2` | Simulation (downward LiDAR) |
| `/pv/drone/odometry` | `Odometry` | Navigation |
| `/tf`, `/tf_static` | `map → base_link → sensor frames` | Navigation, Simulation |
| `/pv/mission/context` | `pv_interfaces/MissionContext` | Navigation |

**Publishes / provides**

| Name | Type | QoS |
| --- | --- | --- |
| `/pv/modules/map` | `pv_interfaces/ModuleMap` | reliable, transient local, max. 2 Hz |
| `/pv/modules/markers` | `MarkerArray` (modules in RViz) | reliable, transient local |
| `/pv/modules/freeze` | service `pv_interfaces/FreezeModuleMap` | – |
| `/pv/thermal/report` | `pv_interfaces/ThermalReport`, one entry per frozen module | reliable, transient local, max. 2 Hz |
| `/diagnostics` | `DiagnosticArray`, 3 status entries (see below) | – |

Cameras must publish in the **optical frame** (z forward, x right, y down).

## Running it

Normally the team start script starts everything, including this node (window 12) and the
automatic PDF report (window 13):

```bash
cd ~/ros2-pv-inspection
bash steuerung/pv-hauswelt-start.sh --house house_02 --hotspots 2 --seed 42
```

| Option | Meaning |
| --- | --- |
| `--house house_01` / `house_02` / `both` | which world is loaded |
| `--hotspots N` | number of randomly placed hotspots per house |
| `--seed N` | same hotspots on every run |
| `--build` | build the ROS packages before starting |

Then select the roof area, start the flight with `bash steuerung/pv-dachflug-start.sh`, and
check mission completion in window 09 and the PDF path in window 13. Stop everything with
`bash steuerung/pv-simulation-stop.sh`.

Starting only this node (ROS environment active):

```bash
ros2 launch pv_perception perception.launch.py
```

`use_sim_time` is `true` by default (Gazebo clock). All values come from
[`config/perception.yaml`](pv_perception/config/perception.yaml).

### Selecting the roof area

> The table and shell example below use **single-house worlds**. Use `--house house_02` for the example. In the default combined world subtract 36 m from every house_02 x coordinate. The shortcut `bash steuerung/testflaeche.sh house_02` handles the combined world for a smaller test area.

The flight keeps 4 m above the roof using the downward LiDAR. Corners must lie **on the high
roof and at least 0.5 m inside its edge**, otherwise the LiDAR also sees the ground and the
flight stops with `Kein stabiler Dachabstand`. Corners that cover all modules (drone start
at the world origin, `z` = roof height):

| House | Corners (x, y) in `map` |
| --- | --- |
| `house_01` (10 modules, L-shaped roof) | (5.6, −1.2) (13.0, −1.2) (13.0, 3.4) (9.0, 3.4) (9.0, 5.7) (5.6, 5.7) |
| `house_02` (12 modules) | (9.5, −1.2) (17.0, −1.2) (17.0, 5.7) (9.5, 5.7) |

```bash
ros2 service call /pv/navigation/clear_survey_area std_srvs/srv/Trigger '{}'
for p in "9.5,-1.2" "17.0,-1.2" "17.0,5.7" "9.5,5.7"; do
  ros2 topic pub --once /clicked_point geometry_msgs/msg/PointStamped \
    "{header: {frame_id: map}, point: {x: ${p%,*}, y: ${p#*,}, z: 6.6}}"
done
ros2 service call /pv/navigation/confirm_survey_area std_srvs/srv/Trigger '{}'
```

If the area planner ignores the points (window 06 waits for a GNSS fix), wait about 30 s after
the start or run `ros2 param set /survey_area gnss_clicks false`.

## Inspection report (PDF)

**Automatic (window 13):** `pv_report.py --watch` waits until a mission ends with `FINISHED`,
the map is frozen and the thermal report belongs to the same mission and map revision. It
then saves `~/pv_berichte/pv_<mission UUID>.pdf`, one file per mission. Aborted missions
(`FAILED`) get no report.

```bash
xdg-open "$(ls -t ~/pv_berichte/*.pdf | head -1)"
```

**By hand**, after a successful mission:

```bash
ros2 run pv_perception pv_report.py --output ~/report.pdf
```

The report (A4, 2 pages, English) contains the header data, a large top view of the roof
(hotspot modules in red, maximum temperature per module) with the findings, and a table with
position, tilt, mean and maximum temperature and the result of every module.

The "Inspector" field is filled with `--author "Name"` or the environment variable
`PV_REPORT_AUTHOR`; without either it is left out.

Raw report in the terminal:

```bash
ros2 topic echo /pv/thermal/report pv_interfaces/msg/ThermalReport \
  --qos-durability transient_local --qos-reliability reliable --once \
  | grep -E "module_id|state|max_temperature|reason"
```

`state`: 0 = not observed, 1 = rejected (reason in `reason`), 2 = OK, 3 = hotspot.

## Parameters

All tunable values are in `config/perception.yaml`, each with a short justification.
Use a different file with:

```bash
ros2 launch pv_perception perception.launch.py params_file:=/path/to/values.yaml
```

| Parameter | Value | Meaning |
| --- | --- | --- |
| `lidar_topic` | `/pv/lidar/down/points` | point cloud used for the roof plane |
| `max_pose_age_s`, `max_sensor_age_s` | 1.0 s | pose / sensor counts as lost after this time |
| `max_sync_error_s` | 0.05 s | largest gap between image time and the pose used for it |
| `min_module_confidence`, `max_module_position_stddev_m` | 0.5 / 0.15 m | only reliable, accurate modules enter the map |
| `detector.h_min` … `detector.v_max` | 90–140 / 60–255 / 20–220 | HSV colour range of the modules |
| `detector.max_area_fraction` | 0.25 | larger areas are not a single module (fly at least ~3 m above) |
| `localizer.expected_width_m` / `_height_m` | 1.02 / 1.82 m | expected module size |
| `tracker.min_observations` | 3 | sightings until a module gets its ID |
| `min_valid_thermal_pixels` | 30 | minimum pixels for a valid temperature measurement |
| `hotspot_delta_k` | 10 K | hotspot if maximum − mean ≥ 10 K |
| `thermal_max_view_angle_deg` | 60° | steeper views are rejected |

## Tests

Unit tests without simulation (load the [ROS environment](../docs/INSTALLATION.md#ros-im-terminal) first):

```bash
cd ~/pv_inspection_ws
colcon build --symlink-install --packages-select pv_perception
colcon test --packages-select pv_perception --ctest-args -R "test_"
colcon test-result --verbose
```

| Test | Checks |
| --- | --- |
| `test_module_detector` | detection in the image (colour, shape, image border) |
| `test_module_localizer` | 3D position, size, tilt, uncertainty |
| `test_module_tracker` | merging, stable IDs, false detections, orientation of half-turned sightings |
| `test_thermal_evaluator` | measurement, hotspot, image border, occlusion, viewing angle, time rules |

Check a single saved camera image:

```bash
ros2 run pv_perception detector_tool image.png result
```

**Previous team observations in simulation (full mission, no test options, not a validation of this release):**

| House | Modules found | Hotspots found |
| --- | --- | --- |
| `house_01` | 10 of 10 | 2 of 2 (`--seed 1`) |
| `house_02` | 12 of 12 | 4 of 4 (`--seed 1`) |

## Diagnostics

```bash
ros2 topic echo /diagnostics diagnostic_msgs/msg/DiagnosticArray | grep -A 25 "pv_perception: thermal"
```

| Status | Important values |
| --- | --- |
| `pv_perception: module_detector` | `rgb_images_with_tf`, `rgb_images_dropped_no_tf`, `modules_in_last_image`, `modules_localized_last`, `last_reject_reason`, `modules_confirmed` |
| `pv_perception: mission` | `mission_id`, `phase`, `map_revision`, `map_modules`, `map_frozen` |
| `pv_perception: thermal` | `thermal_images_evaluated`, `thermal_images_dropped_no_tf`, `modules_measured`, `hotspot_modules`, `last_thermal_reject_reason` |

## Troubleshooting

| Symptom | Cause |
| --- | --- |
| `no TF map -> … nearest pose is … s away` | pose and images use different clocks, or the pose is missing (check Navigation's TF) |
| `state lost: …` | node started after the mission, or without `use_sim_time:=true` |
| `modules_in_last_image` stays 0 | colour range does not fit, or the drone flies too low or too high |
| `modules_localized_last` stays 0 | too few LiDAR points on the modules, see `last_reject_reason` |
| modules crooked in the map | fixed: half-turned sightings are now aligned before averaging (`module_tracker.cpp`) |
| `idle: thermal evaluation starts in phase INSPECTION` | map not frozen yet or phase is not `INSPECTION` |
| no PDF in `~/pv_berichte` | mission ended with `FAILED` (window 09 shows why) or a new flight was started before the end |
| `pv_report.py`: `Fehler: der Bericht bezieht sich auf eine andere Kartenrevision` | the mission is still running or was aborted; use window 13 instead |

## Test options

For tests only, off by default. When active, the diagnostics show `[TEST …]`.

| Option | Effect |
| --- | --- |
| `test_fake_modules:=true` | known module positions are put into the map at mission start (no LiDAR needed) |
| `test_thermal:=true` | as above, plus immediate freeze and thermal evaluation already in phase `SURVEY` |
| `test_drone_start_x/y/z:=…` | drone start in the Gazebo world (origin of `map`) |

Note: these options still contain the module layout of the **old** `house_01` (16 modules).
They do not match the current houses; use the full mission instead.

## Files

```
pv_perception/
├── config/perception.yaml      parameters with justification
├── launch/perception.launch.py launch file
├── include/pv_perception/      classes without ROS (detector, localizer, tracker, thermal evaluator)
├── src/                        implementation, node, detector_tool
├── scripts/pv_report.py        PDF report (top view and measurements)
└── test/                       unit tests (gtest)
```

## Author

Marcus Reinold – perception and evaluation (`wahrnehmung_auswertung`)
