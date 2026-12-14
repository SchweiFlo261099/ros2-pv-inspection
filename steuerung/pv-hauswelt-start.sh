#!/usr/bin/env bash
# ROS 2 Jazzy / Ubuntu 24.04 Desktop
set -o pipefail

ros_setup=/opt/ros/jazzy/setup.bash
vendor_ws="$HOME/pv_platform/vendor_ws"
project_ws="$HOME/pv_inspection_ws"
px4_dir="$HOME/pv_platform/PX4-Autopilot"
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P) || exit 1
repo_dir=$(cd -- "$script_dir/.." && pwd -P) || exit 1
sim_dir="$repo_dir/simulation_integration/pv_simulation"
house=both
hotspots=1
seed=
build=0
spawner="$sim_dir/scripts/spawn_random_hotspots.py"
report_script="$repo_dir/wahrnehmung_auswertung/pv_perception/scripts/pv_report.py"
px4_build="$px4_dir/build/px4_sitl_default"
px4_bin="$px4_build/bin/px4"
gz_setup="$px4_build/rootfs/gz_env.sh"
vehicle_model=x500_pv
agent="$vendor_ws/install/microxrcedds_agent/bin/MicroXRCEAgent"
run_dir="${XDG_RUNTIME_DIR:-${XDG_CACHE_HOME:-$HOME/.cache}}/pv-simulation-test"
rviz_dir="$script_dir/rviz"
rviz_config="$rviz_dir/hausansicht.rviz"
topics_script="$script_dir/pv-ros-topics.py"
flight_script="$repo_dir/navigation_mission/pv_navigation/pv_navigation/sitl_follow_survey.py"
world_revision_file="$run_dir/house-world.revision"

fail() {
    printf 'Fehler: %s\n' "$*" >&2
    exit 1
}

# Zuerst ROS, dann die dazu gebauten PX4-Nachrichten laden.
load_underlay() {
    source "$ros_setup" &&
        source "$vendor_ws/install/setup.bash"
}

# Das Projekt-Overlay ergänzt die externen Pakete.
load_ros() {
    load_underlay && source "$project_ws/install/setup.bash"
}

# Tasteneingaben lösen ausschließlich die Flächendienste aus.
survey_controls() {
    local choice service surface_pid
    # A visible plane gives Publish Point a surface even before any Gazebo sensor is bridged.
    ros2 topic pub --qos-durability transient_local --rate 1 \
        /pv/navigation/survey_test_surface visualization_msgs/msg/MarkerArray \
        '{markers: [{header: {frame_id: map}, ns: survey_test_surface, type: 1, action: 0,
          pose: {position: {z: -0.065}, orientation: {w: 1.0}},
          scale: {x: 65.0, y: 40.0, z: 0.1},
          color: {r: 0.26, g: 0.33, b: 0.41, a: 1.0}}]}' >/dev/null &
    surface_pid=$!
    trap 'kill "$surface_pid" 2>/dev/null; exit 130' INT TERM
    printf 'In RViz „Publish Point“ wählen und den Umriss auf der Testfläche anklicken.\n'
    while true; do
        printf '\n[Enter] Fläche bestätigen  [L] Auswahl löschen  [Q] Fenster schließen\n'
        IFS= read -r choice || break
        case "$choice" in
            '') service=confirm_survey_area ;;
            l|L) service=clear_survey_area ;;
            q|Q) break ;;
            *) continue ;;
        esac
        timeout 10s ros2 service call "/pv/navigation/$service" std_srvs/srv/Trigger '{}' ||
            printf 'Der Dienst hat nicht geantwortet. Siehe Fenster „06 · Bahnvorschau“.\n'
    done
    kill "$surface_pid" 2>/dev/null || true
    wait "$surface_pid" 2>/dev/null || true
    trap - INT TERM
}

# Jedes Fenster lädt nur die für seinen Prozess nötige Umgebung.
run_component() {
    local component=$1 clock_topic
    shift
    case "$component" in
        px4) (
            world_name=$1
            world_file=$2
            cd "$px4_build/rootfs" || return
            source "$gz_setup" || return
            export GZ_SIM_RESOURCE_PATH="$sim_dir/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
            export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe __EGL_VENDOR_LIBRARY_FILENAMES=''
            export GZ_IP=127.0.0.1
            printf 'Lade Gazebo-Welt: %s\n' "$world_file"
            gz sim --render-engine ogre2 -r -s "$world_file" &
            server_pid=$!
            trap 'kill "$server_pid" 2>/dev/null || true' EXIT
            trap 'exit 130' INT
            trap 'exit 143' TERM
            # Reuse the x500 airframe and spawn the sensor-equipped model from the team checkout.
            unset PX4_GZ_MODEL_NAME
            PX4_GZ_STANDALONE=1 PX4_GZ_WORLD="$world_name" PX4_GZ_MODELS="$sim_dir/models" \
                PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL="gz_$vehicle_model" "$px4_bin"
            ) ;;
        gazebo)
            source "$gz_setup" || return
            export GZ_SIM_RESOURCE_PATH="$sim_dir/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
            QT_QPA_PLATFORM=xcb LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe \
                gz sim -g --render-engine ogre
            ;;
        *)
            load_ros || return
            case "$component" in
                agent) "$agent" udp4 -p 8888 ;;
                sensors) ros2 launch pv_simulation simulation_integration.launch.py ;;
                perception) ros2 launch pv_perception perception.launch.py use_sim_time:=true ;;
                clock)
                    clock_topic=$1
                    ros2 run ros_gz_bridge parameter_bridge \
                        "${clock_topic}@rosgraph_msgs/msg/Clock[gz.msgs.Clock" \
                        --ros-args -r __node:=pv_clock_bridge -r "${clock_topic}:=/clock"
                    ;;
                adapter) ros2 run pv_navigation px4_adapter --ros-args -p use_sim_time:=true ;;
                survey) ros2 run pv_navigation survey_area --ros-args -p use_sim_time:=true ;;
                rviz)
                    # RViz resolves the relative URDF path from its working directory.
                    rviz_config=$1
                    cd -- "$(dirname "$rviz_config")" || fail "RViz-Konfigurationsordner fehlt: $rviz_dir"
                    # Use Mesa software rendering in the Parallels guest.
                    if [[ -n ${DISPLAY:-} ]]; then
                        export QT_QPA_PLATFORM=xcb
                    fi
                    LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe \
                        ros2 run rviz2 rviz2 -d "$rviz_config" --ros-args -p use_sim_time:=true
                    ;;
                controls) survey_controls ;;
                flight) python3 "$flight_script" --ros-args -p use_sim_time:=true -p "house_id:=$1" ;;
                report) python3 -u "$report_script" --watch ;;
                topics) python3 "$topics_script" navigation ;;
                sensor_topics) python3 "$topics_script" sensors ;;
                *) fail "Unbekannte Komponente: $component" ;;
            esac
            ;;
    esac
}

if [[ ${1:-} == --component ]]; then
    component=$2
    shift 2
    run_component "$component" "$@"
    result=$?
    if (( result != 0 )); then
        printf '\n%s beendet mit Status %s. Zum Schließen Enter drücken.\n' "$component" "$result"
        IFS= read -r _
    fi
    exit "$result"
fi

while (( $# )); do
    case "$1" in
        --help|-h)
            echo 'Aufruf: bash pv-hauswelt-start.sh [--build] [--house both|house_01|house_02] [--hotspots N] [--seed N]'
            echo 'Standard: beide Häuser, je ein zufälliger Hotspot. Mit --hotspots 0 ohne Hotspots starten.'
            exit 0 ;;
        --build) build=1 ;;
        --house) house=${2:-}; [[ $house == both || $house == house_01 || $house == house_02 ]] || fail 'Haus muss both, house_01 oder house_02 sein.'; shift ;;
        --hotspots) hotspots=${2:-}; [[ $hotspots =~ ^(0|[1-9][0-9]*)$ ]] || fail 'Ungültige Hotspot-Anzahl.'; shift ;;
        --seed) seed=${2:-}; [[ $seed =~ ^[0-9]+$ ]] || fail 'Ungültiger Seed.'; shift ;;
        *) fail "Unbekannte Option: $1 (siehe --help)" ;;
    esac
    shift
done
world_file="$sim_dir/worlds/$house.sdf"
spawn_args=(--house "$house" --count "$hotspots")
[[ -z $seed ]] || spawn_args+=(--seed "$seed")

[[ $(uname -s) == Linux ]] || fail 'Bitte im Terminal deiner Ubuntu-Sitzung starten.'
[[ -n ${DISPLAY:-}${WAYLAND_DISPLAY:-} ]] || fail 'Bitte in der grafischen Ubuntu-Sitzung starten.'
for program in gnome-terminal gz timeout flock pgrep git python3; do
    command -v "$program" >/dev/null || fail "Befehl fehlt: $program"
done
for setup in "$ros_setup" "$vendor_ws/install/setup.bash"; do
    [[ -r $setup ]] || fail "ROS-Setup fehlt: $setup"
done
[[ -x $agent ]] || fail "MicroXRCEAgent fehlt: $agent"
[[ -f $px4_dir/Makefile ]] || fail "PX4-Quellordner fehlt: $px4_dir"
[[ -x $px4_bin && -r $gz_setup ]] || fail "PX4-SITL zuerst in $px4_dir mit make px4_sitl_default bauen."
umask 077
mkdir -p "$run_dir" || fail "Arbeitsordner nicht verfügbar: $run_dir"
exec 9>>"$run_dir/start.lock" || fail 'Startsperre konnte nicht geöffnet werden.'
flock -n 9 || fail 'Ein Start- oder Stoppvorgang läuft bereits.'

python3 -c 'import matplotlib, yaml' || fail 'Bitte python3-matplotlib und python3-yaml in Ubuntu installieren.'
if [[ $house == both ]]; then
    spawner="$script_dir/hauspaar.py"
    python3 "$spawner" "${spawn_args[@]}" --prepare "$run_dir/both" ||
        fail 'Gemeinsame Hauswelt konnte nicht erstellt werden.'
    world_file="$run_dir/both/both.sdf"
    rviz_config="$run_dir/both/hausansicht.rviz"
fi
[[ -r $world_file && -d $sim_dir/models ]] ||
    fail "Hauswelt fehlt. Aktualisiere den Checkout in $repo_dir und prüfe $world_file."
[[ -r $sim_dir/models/$vehicle_model/model.sdf ]] ||
    fail "Pauls Gazebo-Modell fehlt: $sim_dir/models/$vehicle_model/model.sdf"
world_name=$(python3 -c '
import sys
from xml.etree import ElementTree
world = ElementTree.parse(sys.argv[1]).getroot().find("world")
if world is None or not world.get("name"):
    sys.exit("SDF enthält keine benannte Welt.")
print(world.get("name"))
' "$world_file") || fail "Hauswelt konnte nicht gelesen werden: $world_file"
world_revision=$(git -C "$repo_dir" rev-parse --verify HEAD:simulation_integration/pv_simulation) ||
    fail "Die Hauswelt muss im ausgecheckten Stand von $repo_dir vorhanden sein."
world_revision="$world_revision:$vehicle_model:$house:$hotspots:$seed"
[[ -r $rviz_config && -r $rviz_dir/haus.urdf ]] ||
    fail "RViz-Hausansicht oder Hausmodell fehlt in $rviz_dir."
[[ -r $topics_script ]] || fail "Topic-Anzeige fehlt neben dem Startskript: $topics_script"
[[ -r $flight_script ]] || fail "Dachflug-Knoten fehlt: $flight_script"

[[ -r $report_script ]] || fail "Berichtsskript fehlt: $report_script"
python3 "$spawner" "${spawn_args[@]}" --check-world "$world_name" || fail 'Hotspot-Konfiguration ungültig.'
if [[ $house == house_02 ]]; then
    mkdir -p "$run_dir/$house" || fail 'RViz-Ordner fehlt.'
    house_xyz=$(python3 -c '
import sys
from xml.etree import ElementTree
poses = [item.findtext("pose") for item in ElementTree.parse(sys.argv[1]).iter("include")
         if item.findtext("uri") == "model://" + sys.argv[2]]
pose, = poses
x, y, z, roll, pitch, yaw = map(float, pose.split())
if any((roll, pitch, yaw)):
    sys.exit("RViz-Hausmodell erwartet eine ungedrehte Gebäudeplatzierung.")
print(x, y, z)
' "$world_file" "$house") || fail 'Hausposition konnte nicht aus der Welt gelesen werden.'
    sed -e "s/house_01/$house/g" -e "s/xyz=\"10 0 0\"/xyz=\"$house_xyz\"/g" "$rviz_dir/haus.urdf" > "$run_dir/$house/haus.urdf" &&
        cp "$rviz_config" "$run_dir/$house/hausansicht.rviz" || fail 'RViz-Konfiguration konnte nicht erstellt werden.'
    rviz_config="$run_dir/$house/hausansicht.rviz"
fi

# Use the same overlay and validation for initial setup and incremental builds.
if (( build )); then
    bash "$repo_dir/setup/build.sh" || fail 'Der Build ist fehlgeschlagen.'
fi
for part in simulation_integration navigation_mission wahrnehmung_auswertung; do
    [[ $(realpath "$project_ws/src/$part") == "$repo_dir/$part" ]] ||
        fail 'Workspace passt nicht zum Checkout. Siehe docs/INSTALLATION.md.'
done
[[ -r $project_ws/install/setup.bash ]] ||
    fail 'ROS-Workspace ist nicht gebaut. Starte mit --build.'
load_ros || fail 'Die ROS-Umgebung konnte nicht geladen werden.'
for package in pv_navigation pv_simulation pv_perception rviz2 ros_gz_bridge; do
    ros2 pkg prefix "$package" >/dev/null || fail "ROS-Paket fehlt: $package. Prüfe den Workspace-Build."
done
python3 -c 'import fields2cover' || fail 'Fields2Cover kann nicht geladen werden.'

script=$(readlink -f -- "${BASH_SOURCE[0]}") || fail 'Skriptpfad konnte nicht ermittelt werden.'

# Die Prozessmarkierung ermöglicht dem Stoppskript eine gezielte Auswahl.
open_window() {
    local title=$1
    shift
    printf 'Starte %s\n' "$title"
    gnome-terminal --window --title="PV · $title" -- \
        env "PV_SIMULATION_TEST_RUN=$run_dir" bash --noprofile --norc "$script" --component "$@" 9>&- ||
        fail "Terminalfenster konnte nicht geöffnet werden: $title"
}

# Doppelte Knoten bei einem erneuten Start vermeiden.
node_running() {
    timeout 5s ros2 node list 2>/dev/null | grep -Fx "$1" >/dev/null
}

# Ein vorhandener Topic-Name allein garantiert keinen Datenfluss.
has_message() {
    local topic=$1
    shift
    timeout 4s ros2 topic echo "$topic" --once --qos-reliability best_effort "$@" >/dev/null 2>&1
}

# Begrenze jede Startphase und nenne bei Zeitüberschreitung die fehlende Komponente.
wait_for() {
    local max_seconds=$1 description=$2 deadline
    shift 2
    deadline=$((SECONDS + max_seconds))
    printf 'Warte auf %s …\n' "$description"
    until "$@"; do
        (( SECONDS < deadline )) || fail "Keine Antwort von $description. Siehe die beschrifteten Terminalfenster."
        sleep 1
    done
}

# Die Uhr identifiziert die tatsächlich laufende Welt.
find_gazebo_clock() {
    local topics expected="/world/$world_name/clock"
    topics=$(timeout 5s gz topic -l 2>/dev/null) || return
    grep -Fx "$expected" <<< "$topics" >/dev/null || return
    clock_topic=$expected
}

# Erst fortfahren, wenn das Fahrzeug seine IMU in dieser Welt publiziert.
gazebo_has_vehicle() {
    local imu_topic="/world/$world_name/model/${vehicle_model}_0/link/base_link/sensor/imu_sensor/imu"
    timeout 5s gz topic -l 2>/dev/null | grep -Fx "$imu_topic" >/dev/null
}

running_worlds=$(timeout 5s gz topic -l 2>/dev/null | awk -F/ '
    NF == 4 && $2 == "world" && $4 == "clock" { print $3 }
')
if [[ -n $running_worlds && $running_worlds != "$world_name" ]]; then
    fail "Gazebo nutzt bereits eine andere Welt ($running_worlds). Nutze pv-simulation-stop.sh und starte das Skript erneut."
fi
if [[ -n $running_worlds ]] && ! pgrep -u "$UID" -x px4 >/dev/null; then
    fail 'Die Hauswelt läuft bereits ohne PX4. Beende den laufenden Gazebo-Server zuerst.'
fi
if [[ -n $running_worlds ]]; then
    saved_world_revision=$(cat "$world_revision_file" 2>/dev/null)
    [[ $saved_world_revision == "$world_revision" ]] ||
        fail 'Die laufende Hauswelt stammt aus einem anderen Start oder Git-Stand. Nutze pv-simulation-stop.sh und starte erneut.'
fi
if [[ -z $running_worlds ]] && pgrep -u "$UID" -x px4 >/dev/null; then
    fail 'PX4 läuft bereits. Beende Fenster 02 bis 05 und starte das Skript erneut.'
fi

if ! pgrep -u "$UID" -f '(^|/)[M]icroXRCEAgent udp4 -p 8888( |$)' >/dev/null; then
    open_window '01 · Micro XRCE-DDS Agent' agent
fi
if ! pgrep -u "$UID" -x px4 >/dev/null; then
    open_window '02 · PX4 und Gazebo – x500_pv' px4 "$world_name" "$world_file"
fi
wait_for 120 "die Gazebo-Hauswelt $world_name" find_gazebo_clock
wait_for 45 "den PX4-IMU-Topic von ${vehicle_model}_0 in Gazebo" gazebo_has_vehicle
if [[ -z $running_worlds && $hotspots != 0 ]]; then
    GZ_IP=127.0.0.1 python3 "$spawner" "${spawn_args[@]}" ||
        fail 'Hotspots unvollständig. Bitte pv-simulation-stop.sh ausführen und neu starten.'
fi
printf '%s\n' "$world_revision" > "$world_revision_file" ||
    fail 'Der Git-Stand der laufenden Hauswelt konnte nicht gespeichert werden.'
if ! pgrep -u "$UID" -f '(^|[ /])gz sim (gui|-g)( |$)' >/dev/null; then
    open_window '03 · Gazebo-Fenster' gazebo
    if [[ $house == both ]]; then
        # Only move the GUI camera on initial launch. The drone cameras stay unchanged.
        (
            for attempt in {1..15}; do
                if gz service -l | grep -Fxq /gui/move_to/pose; then
                    gz service -s /gui/move_to/pose --reqtype gz.msgs.GUICamera \
                        --reptype gz.msgs.Boolean --timeout 3000 \
                        --req 'pose: {position: {x: -5 y: -32 z: 35} orientation: {x: -0.270598 y: 0.270598 z: 0.653281 w: 0.653281}}' |
                        grep -q 'data: true' && exit 0
                fi
                sleep 1
            done
            echo 'Gazebo-Übersicht konnte nicht eingestellt werden.' >&2
        ) &
    fi
fi
if ! node_running /pv_gz_bridge; then
    open_window '04 · RGB, Thermal, LiDAR und Sensor-TF' sensors
fi
wait_for 25 'die Gazebo-Sensorbrücke' node_running /pv_gz_bridge
wait_for 25 'den Thermal-Konverter' node_running /pv_thermal_converter
if ! has_message /clock; then
    if ! node_running /pv_clock_bridge; then
        open_window '04b · Gazebo-Weltuhr → ROS /clock' clock "$clock_topic"
    fi
    wait_for 30 'ROS /clock' has_message /clock
fi

wait_for 60 'PX4-Telemetrie' has_message /fmu/out/vehicle_odometry
if node_running /px4_adapter; then
    timeout 10s ros2 param set /px4_adapter use_sim_time true ||
        fail 'Simulationszeit konnte am laufenden PX4-Adapter nicht gesetzt werden.'
else
    open_window '05 · PX4-Adapter' adapter
fi
wait_for 30 'ROS-Odometrie vom PX4-Adapter' has_message /pv/drone/odometry

if ! node_running /survey_area; then
    open_window '06 · Bahnvorschau' survey
fi
wait_for 25 'die Bahnvorschau' node_running /survey_area
wait_for 15 'die automatische Flugvorschau im Navigationspaket' node_running /survey_flight_preview
if ! pgrep -u "$UID" -af '(^|[ /])[r]viz2 ' | grep -F -- " -d $rviz_config " >/dev/null; then
    open_window '07 · RViz – Flächenauswahl' rviz "$rviz_config"
fi
if ! pgrep -u "$UID" -f '[p]v-(simulation|hauswelt)-start[.]sh --component controls( |$)' >/dev/null; then
    open_window '08 · Fläche bestätigen / löschen' controls
fi
wait_for 20 'die RViz-Testfläche aus Fenster 08' has_message /pv/navigation/survey_test_surface

for camera in rgb thermal; do
    for stream in image_raw camera_info; do
        wait_for 30 "$camera/$stream" has_message "/pv/camera/$camera/$stream" --field header.frame_id
    done
done
wait_for 20 'den Rundum-LiDAR' has_message /pv/lidar/points --field header.frame_id
wait_for 20 'den Abwärts-LiDAR' has_message /pv/lidar/down/points --field header.frame_id
wait_for 20 'den Aufwärts-LiDAR' has_message /pv/lidar/up/points --field header.frame_id

if ! node_running /sitl_follow_survey; then
    open_window '09 · Dachflug-Knoten' flight "$house"
fi
wait_for 20 'den Dachflug-Knoten' node_running /sitl_follow_survey
if ! timeout 5s ros2 node info /sitl_follow_survey | grep -E '[[:space:]]*/pv/lidar/down/points: sensor_msgs/msg/PointCloud2$' >/dev/null; then
    fail 'Der Dachflug-Knoten abonniert die Abwärts-Punktwolke nicht. Beende den laufenden Dachflug-Knoten und starte das Skript erneut.'
fi
if ! node_running /pv_topic_monitor; then
    open_window '10 · Live-Topics – Navigation' topics
fi
if ! node_running /pv_sensor_topic_monitor; then
    open_window '11 · Live-Topics – Pauls Sensoren' sensor_topics
fi
wait_for 20 'die Navigations-Topic-Anzeige' node_running /pv_topic_monitor
wait_for 20 'die Sensor-Topic-Anzeige' node_running /pv_sensor_topic_monitor

if ! node_running /pv_perception; then
    open_window '12 · Wahrnehmung und Thermal-Auswertung' perception
fi
wait_for 30 'den Wahrnehmungsknoten' node_running /pv_perception

if ! node_running /pv_report_watcher; then
    open_window '13 · PDF-Inspektionsbericht' report
fi
wait_for 30 'die automatische PDF-Erstellung' node_running /pv_report_watcher
printf 'Welt: %s, Hotspots pro Haus: %s. PDF nach erfolgreicher Inspektion in ~/pv_berichte/ (Fenster 13).\n' "$house" "$hotspots"
printf '\nROS-Simulation mit x500_pv bereit. Fläche in Fenster 08 bestätigen, Flug anschließend ausdrücklich starten.\n'
printf 'Fenster 12: Die Thermal-Auswertung wartet auf einen Missionskontext und eine eingefrorene Modulkarte.\n'
