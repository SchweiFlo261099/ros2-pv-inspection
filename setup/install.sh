#!/usr/bin/env bash
# Install the simulation platform once. No vehicle, simulator or desktop process is started.
set -eo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
platform="$HOME/pv_platform"
vendor="$platform/vendor_ws"
px4="$platform/PX4-Autopilot"
fail() { printf 'Installation: %s\n' "$*" >&2; exit 1; }
case "${1:-}" in
    --help|-h) echo 'bash setup/install.sh [--resume]  (Ubuntu 24.04 Desktop, sudo)'; exit 0 ;;
    --resume) [[ -f "$platform/.pv-install-started" ]] || fail 'Kein eigener Installationslauf zum Fortsetzen.' ;;
    '') [[ ! -e "$platform" && ! -L "$platform" ]] || fail 'Plattform existiert. Siehe docs/INSTALLATION.md für Wiederverwendung oder Fortsetzung.' ;;
    *) fail 'Unbekannte Option. Hilfe mit --help.' ;;
esac
(( $# <= 1 && EUID != 0 )) || fail 'Als normaler Benutzer ohne sudo vor dem Skript starten.'
[[ -r /etc/os-release ]] || fail 'Ubuntu 24.04 erforderlich.'
source /etc/os-release
[[ $ID == ubuntu && $VERSION_ID == 24.04 ]] || fail 'Ubuntu 24.04 erforderlich.'
case "$(uname -m)" in aarch64|x86_64) ;; *) fail 'ARM64 oder x86_64 erforderlich.' ;; esac
[[ -z ${VIRTUAL_ENV:-}${CONDA_PREFIX:-}${AMENT_PREFIX_PATH:-} ]] || fail 'In einem frischen Terminal ohne ROS-Overlay, Conda oder venv starten.'
export LANG=C.UTF-8 LC_ALL=C.UTF-8
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-2}"
sudo -v
mkdir -p "$vendor/src"
touch "$platform/.pv-install-started"
echo '[1/5] Ubuntu und ROS 2 Jazzy'
sudo apt-get update
sudo apt-get install -y ca-certificates curl git python3 software-properties-common build-essential cmake ninja-build wget
sudo add-apt-repository -y universe
# Reuse an existing Jazzy installation, including systems already configured for ROS packages.
if ! apt-cache show ros-jazzy-ros-base >/dev/null 2>&1; then
    version=$(curl -fsSL --retry 3 https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest |
        python3 -c 'import json,sys; print(json.load(sys.stdin)["tag_name"])')
    deb=$(mktemp --suffix=.deb)
    trap 'rm -f -- "$deb"' EXIT
    curl -fsSL --retry 3 -o "$deb" "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${version}/ros2-apt-source_${version}.noble_all.deb"
    sudo dpkg -i "$deb"
    sudo apt-get update
fi
sudo apt-get install -y ros-jazzy-desktop ros-dev-tools python3-colcon-common-extensions \
    python3-rosdep python3-pytest python3-numpy python3-yaml python3-matplotlib \
    gnome-terminal mesa-utils util-linux procps libeigen3-dev libopencv-dev libpcl-dev \
    ros-jazzy-ros-gz ros-jazzy-fields2cover ros-jazzy-pcl-conversions ros-jazzy-cv-bridge \
    ros-jazzy-image-geometry ros-jazzy-tf2-eigen ros-jazzy-tf2-sensor-msgs \
    ros-jazzy-rosidl-default-generators ros-jazzy-unique-identifier-msgs

# Fetch immutable revisions. Never reset a checkout or replace an unrelated origin on resume.
checkout() {
    local dir=$1 url=$2 sha=$3
    if [[ ! -e "$dir" ]]; then
        git init -q "$dir"
        git -C "$dir" remote add origin "$url"
    fi
    [[ -d "$dir/.git" && $(git -C "$dir" remote get-url origin) == "$url" ]] || fail "Quelle prüfen: $dir"
    if git -C "$dir" rev-parse --verify HEAD >/dev/null 2>&1; then
        [[ $(git -C "$dir" rev-parse HEAD) == "$sha" ]] || fail "Anderer Stand in $dir"
        git -C "$dir" diff --quiet HEAD -- || fail "Lokale Änderungen in $dir"
    else
        git -C "$dir" fetch --depth 1 origin "$sha"
        git -C "$dir" checkout --detach "$sha"
    fi
}
echo '[2/5] Festgelegte Quellstände und PX4-Submodule'
while read -r name sha; do
    case "$name" in
        PX4-Autopilot) org=PX4; dir=$px4 ;;
        px4_msgs) org=PX4; dir="$vendor/src/$name" ;;
        Micro-XRCE-DDS-Agent) org=eProsima; dir="$vendor/src/$name" ;;
        px4-ros2-interface-lib) org=Auterion; dir="$vendor/src/$name" ;;
        *) fail "Unbekanntes Projekt: $name" ;;
    esac
    checkout "$dir" "https://github.com/$org/$name.git" "$sha"
done < "$here/versions.lock"
git -C "$px4" submodule update --init --recursive

echo '[3/5] PX4-Werkzeuge und Gazebo Harmonic'
bash "$px4/Tools/setup/ubuntu.sh" --no-nuttx
sudo apt-get install -y gz-harmonic
# Keep Gazebo and Protobuf from ROS out of the standalone PX4 build.
env -i HOME="$HOME" USER="$USER" PATH="$HOME/.local/bin:/usr/local/bin:/usr/bin:/bin" \
    LANG=C.UTF-8 make -C "$px4" -j"$CMAKE_BUILD_PARALLEL_LEVEL" px4_sitl_default
echo '[4/5] ROS-Unterbau für PX4 und DDS'
(
    source /opt/ros/jazzy/setup.bash
    [[ -f /etc/ros/rosdep/sources.list.d/20-default.list ]] || sudo rosdep init
    rosdep update --rosdistro jazzy
    cd "$vendor"
    rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
    colcon build --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
)
echo '[5/5] Projekt und Prüfung'
bash "$here/build.sh"
bash "$here/check.sh"
rm -f -- "$platform/.pv-install-started"
echo 'Installation abgeschlossen. Vor dem ersten Flug die PX4-Zeit in Fenster 02 prüfen.'
