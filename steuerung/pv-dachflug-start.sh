#!/usr/bin/env bash
# Sendet den Flugauftrag an die bereits vorbereitete PX4-Simulation.

if [[ ${1:-} == --help || ${1:-} == -h ]]; then
    printf 'Aufruf: bash pv-dachflug-start.sh\n'
    printf 'Vorher die Dachfläche in Fenster 08 bestätigen und die Route in RViz prüfen.\n'
    exit 0
fi

fail() {
    printf 'Fehler: %s\n' "$*" >&2
    exit 1
}

(( $# == 0 )) || fail 'Aufruf: bash pv-dachflug-start.sh'
[[ $(uname -s) == Linux ]] || fail 'Bitte im Terminal deiner Ubuntu-Sitzung ausführen.'

for setup in /opt/ros/jazzy/setup.bash \
    "$HOME/pv_platform/vendor_ws/install/setup.bash" \
    "$HOME/pv_inspection_ws/install/setup.bash"; do
    [[ -r $setup ]] || fail "ROS-Setup fehlt: $setup"
    source "$setup" || fail "ROS-Setup konnte nicht geladen werden: $setup"
done

exec timeout 15s ros2 service call /pv/navigation/start_sitl_survey_flight std_srvs/srv/Trigger '{}'
