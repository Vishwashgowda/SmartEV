#!/usr/bin/env bash
#
# Build and run the SmartEV simulation.
#
#   ./run.sh            start with the SOC from config/scenario.conf (80 %)
#   ./run.sh 21         start with 21 % SOC
#   ./run.sh -c FILE    run another scenario file
#
# Ways of viewing the run (they can be combined, e.g. ./run.sh --tui --csv 21):
#
#   --tui    show the run in the terminal dashboard (needs libncurses-dev)
#   --csv    write the telemetry to data/telemetry.csv
#   --web    like --csv, then open the replay page ui/web/index.html
#
# The new log is logs/run.log; gps.csv and telemetry.csv hold the route and one
# row of data per second. The files from the previous run are kept in logs/
# (data/ for --csv) with the time of that run in their name. Nothing is
# overwritten without being kept first.

set -euo pipefail
cd "$(dirname "$0")"

usage() {
    cat << 'TEXT'
Usage: ./run.sh [--tui] [--csv] [--web] [-c scenario] [-g gps.csv]
                [-t telemetry.csv] [initial SOC]

  (no option)  run in the terminal, as always
  --tui        show the run in the ncurses dashboard (make tui)
  --csv        write the telemetry to data/telemetry.csv
  --web        write data/telemetry.csv and open ui/web/index.html
  --help       show this text

Examples:  ./run.sh 21    ./run.sh --tui -c tests/scenarios/combined.conf
           ./run.sh --csv 21    ./run.sh --web
TEXT
}

tui=false
csv=false
web=false
args=()

for arg in "$@"; do
    case "$arg" in
        --tui)  tui=true ;;
        --csv)  csv=true ;;
        --web)  web=true; csv=true ;;
        --help) usage; exit 0 ;;
        --*)    echo "run.sh: unknown option '$arg'" >&2
                usage >&2
                exit 2 ;;
        *)      args+=("$arg") ;;
    esac
done

# The modes choose where the telemetry goes, so they cannot be combined
# with -t (also not written as -tFILE).
if $csv || $tui; then
    for arg in "${args[@]+"${args[@]}"}"; do
        case "$arg" in
            -t*) echo "run.sh: -t cannot be used with --tui, --csv or --web" \
                      "(they choose the telemetry file)" >&2
                 exit 2 ;;
        esac
    done
fi

if $tui && ! { [ -t 0 ] && [ -t 1 ]; }; then
    echo "run.sh: --tui needs an interactive terminal" >&2
    exit 2
fi

telemetry=telemetry.csv
telemetry_dir=logs
if $csv; then
    telemetry=data/telemetry.csv
    telemetry_dir=data
fi

mkdir -p logs

# archive FILE DIRECTORY NAME EXTENSION: move FILE to DIRECTORY/NAME_<its time>
archive() {
    [ -f "$1" ] || return 0
    local base target n=1
    base="$2/$3_$(date -r "$1" +%Y%m%d_%H%M%S)"
    target="$base.$4"
    while [ -e "$target" ]; do      # two runs within the same second
        target="${base}_$n.$4"
        n=$((n + 1))
    done
    mv "$1" "$target"
    echo "Previous $1 saved as $target"
}

echo "== Building =="
make                                # compiler errors stop the script here
if $tui; then
    make tui                        # explains how to install ncurses if needed
fi

# Check the arguments first, so a typing mistake does not archive a good log.
./smartev -n "${args[@]+"${args[@]}"}"
if $csv; then
    mkdir -p data
fi

archive logs/run.log logs run log
archive gps.csv logs gps csv
archive "$telemetry" "$telemetry_dir" telemetry csv

if $tui; then
    # The dashboard runs ./smartev itself and keeps the same files.
    status=0
    build/smartev_tui -l logs/run.log -o "$telemetry" -- \
        "${args[@]+"${args[@]}"}" || status=$?
    [ "$status" -eq 0 ] || exit "$status"
else
    echo "== Running =="
    if $csv; then
        ./smartev -t "$telemetry" "${args[@]+"${args[@]}"}" 2>&1 | tee logs/run.log
    else
        ./smartev "${args[@]+"${args[@]}"}" 2>&1 | tee logs/run.log
    fi
fi

echo
echo "Log: logs/run.log   GPS track: gps.csv   Telemetry: $telemetry"

if $web; then
    page="$PWD/ui/web/index.html"
    echo
    echo "Web replay: $page"
    echo "Open it in a browser and choose $PWD/$telemetry"
    echo "(and optionally $PWD/logs/run.log for the full event log)."
    if { [ -n "${DISPLAY:-}" ] || [ -n "${WAYLAND_DISPLAY:-}" ]; } &&
       command -v xdg-open > /dev/null; then
        # setsid: the browser is not tied to this terminal or script.
        setsid xdg-open "$page" > /dev/null 2>&1 < /dev/null &
        echo "Opening the page in your browser ..."
    else
        echo "No graphical display found: open the page yourself."
    fi
fi
