#!/usr/bin/env bash
# Beendet die Prozesse des zugehörigen PV-Teststarts in Ubuntu.
set -o pipefail

if [[ ${1:-} == --help || ${1:-} == -h ]]; then
    printf 'Aufruf: bash pv-simulation-stop.sh\n'
    exit 0
fi

fail() {
    printf 'Fehler: %s\n' "$*" >&2
    exit 1
}

(( $# == 0 )) || fail 'Aufruf: bash pv-simulation-stop.sh'
[[ $(uname -s) == Linux ]] || fail 'Bitte im Terminal deiner Ubuntu-Sitzung ausführen.'
command -v flock >/dev/null || fail 'flock fehlt.'

run_dir="${XDG_RUNTIME_DIR:-${XDG_CACHE_HOME:-$HOME/.cache}}/pv-simulation-test"
marker="PV_SIMULATION_TEST_RUN=$run_dir"
umask 077
mkdir -p "$run_dir" || fail "Arbeitsordner nicht verfügbar: $run_dir"
exec 9>>"$run_dir/start.lock" || fail 'Startsperre konnte nicht geöffnet werden.'
flock -n 9 || fail 'Der Start läuft noch. Brich ihn im Startterminal mit Strg+C ab und starte dieses Skript erneut.'

# Nur Prozesse mit der Markierung dieses Starts berücksichtigen.
is_simulation_process() {
    local environ="/proc/$1/environ"
    [[ -O $environ ]] && grep -zFxq -- "$marker" "$environ" 2>/dev/null
}

# Nach jeder Stufe erneut prüfen, welche Prozesse noch laufen.
refresh_processes() {
    local directory pid
    pids=()
    for directory in /proc/[0-9]*; do
        pid=${directory##*/}
        if is_simulation_process "$pid"; then
            pids+=("$pid")
        fi
    done
}

# Signale nur an die gefilterten Prozesse senden.
finish() {
    rm -f -- "$run_dir/house-world.revision" ||
        fail 'Der gespeicherte Zustand konnte nicht entfernt werden.'
    printf '%s\n' "$1"
    exit 0
}

refresh_processes
if (( ${#pids[@]} == 0 )); then
    finish 'Vom PV-Teststart laufen keine Prozesse.'
fi

printf 'Beende die PV-Testsimulation …\n'
for signal in INT TERM KILL; do
    for pid in "${pids[@]}"; do
        if is_simulation_process "$pid"; then
            kill -s "$signal" "$pid" 2>/dev/null || true
        fi
    done
    for ((attempt=0; attempt<12; attempt++)); do
        sleep 0.25
        refresh_processes
        if (( ${#pids[@]} == 0 )); then
            finish 'Die PV-Testsimulation ist beendet.'
        fi
    done
done

fail "Diese Prozesse des PV-Teststarts laufen noch: ${pids[*]}"
