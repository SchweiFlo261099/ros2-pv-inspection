#!/usr/bin/env bash
# Keep generated files separate from the checkout and from any earlier team workspace.
set -eo pipefail
repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
ws="$HOME/pv_inspection_ws"
[[ $repo != *" "* ]] || { echo 'Bitte einen Pfad ohne Leerzeichen wählen.' >&2; exit 1; }
source /opt/ros/jazzy/setup.bash
source "$HOME/pv_platform/vendor_ws/install/setup.bash"
mkdir -p "$ws/src"
for part in simulation_integration navigation_mission wahrnehmung_auswertung; do
    link="$ws/src/$part"
    if [[ -e "$link" || -L "$link" ]]; then
        [[ -L "$link" && $(realpath "$link") == "$repo/$part" ]] || {
            echo "Konflikt: $link verweist auf einen anderen Stand. Siehe docs/INSTALLATION.md." >&2
            exit 1
        }
    else
        ln -s "$repo/$part" "$link"
    fi
done
# Limit concurrent C++ compilations on small VMs. The environment may lower this to 1.
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-2}"
cd "$ws"
colcon build --symlink-install --executor sequential --packages-up-to pv_navigation pv_simulation pv_perception
echo "Projekt gebaut in $ws"
