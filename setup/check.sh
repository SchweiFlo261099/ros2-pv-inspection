#!/usr/bin/env bash
# Read-only preflight for the software installation. No ROS nodes or flights are launched.
set -eo pipefail
repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
ws="$HOME/pv_inspection_ws"
platform="$HOME/pv_platform"
px4="$platform/PX4-Autopilot/build/px4_sitl_default"
vendor="$platform/vendor_ws"
fail() { printf 'FEHLER: %s\n' "$*" >&2; exit 1; }
for setup in /opt/ros/jazzy/setup.bash "$vendor/install/setup.bash" "$ws/install/setup.bash"; do
    [[ -r "$setup" ]] || fail "Fehlende Umgebung: $setup"
    source "$setup"
done
for tool in git colcon ros2 gz gnome-terminal flock pgrep timeout; do
    command -v "$tool" >/dev/null || fail "Fehlendes Programm: $tool"
done
[[ -x $px4/bin/px4 && -r $px4/rootfs/gz_env.sh ]] || fail 'PX4 SITL oder gz_env.sh fehlt.'
[[ -x $vendor/install/microxrcedds_agent/bin/MicroXRCEAgent ]] || fail 'DDS-Agent fehlt.'
while read -r name expected; do
    dir="$vendor/src/$name"
    [[ $name != PX4-Autopilot ]] || dir="$platform/$name"
    actual=$(git -C "$dir" rev-parse HEAD) || fail "Kein Checkout für $name"
    [[ $expected == "$actual" ]] || fail "$name: erwartet $expected, gefunden $actual"
done < "$repo/setup/versions.lock"
for part in simulation_integration navigation_mission wahrnehmung_auswertung; do
    [[ $(realpath "$ws/src/$part") == "$repo/$part" ]] || fail "Falscher Checkout für $part"
done
for pkg in pv_interfaces pv_navigation pv_simulation pv_perception px4_msgs px4_ros2_cpp rviz2 ros_gz_bridge; do
    prefix=$(ros2 pkg prefix "$pkg") || fail "ROS-Paket fehlt: $pkg"
    if [[ $pkg == pv_* && $prefix != "$ws/install/$pkg" ]]; then fail "Falsches Overlay: $prefix"; fi
    echo "$pkg  $prefix"
done
python3 - <<'PY'
# These extensions require Ubuntu's Python ABI. Import them before opening any GUI windows.
import fields2cover, matplotlib, numpy, rclpy, yaml
from pymavlink import mavutil
from pv_interfaces.action import InspectHouse
from px4_msgs.msg import VehicleOdometry
from pv_navigation.survey_area import fields2cover_tracks
from pv_simulation.thermal_converter_node import ThermalConverterNode
PY
for house in house_01 house_02; do
    mesh="models/$house/meshes/$house.glb"
    for base in "$repo/simulation_integration/pv_simulation" "$ws/install/pv_simulation/share/pv_simulation"; do
        [[ $(head -c 4 "$base/$mesh") == glTF ]] || fail "GLB fehlt oder ungültig: $base/$mesh"
    done
done
python3 "$repo/steuerung/hauspaar.py" --house both --count 2 --seed 42 --check-world both_world
echo 'OK: Plattform, Pakete, Python-Importe, Modelle und Hotspot-Konfiguration.'
