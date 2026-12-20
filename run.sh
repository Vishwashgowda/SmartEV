#!/usr/bin/env bash
#
# Build and run the SmartEV simulation.
#
#   ./run.sh            start with the SOC from config/scenario.conf (80 %)
#   ./run.sh 21         start with 21 % SOC
#   ./run.sh -c FILE    run another scenario file
#
# The new log is logs/run.log; gps.csv and telemetry.csv hold the route and one
# row of data per second. The files from the previous run are kept in logs/ with
# the time of that run in their name.

set -euo pipefail
cd "$(dirname "$0")"
mkdir -p logs

# archive FILE NAME EXTENSION: move FILE to logs/NAME_<its time>.EXTENSION
archive() {
    [ -f "$1" ] || return 0
    local base target n=1
    base="logs/$2_$(date -r "$1" +%Y%m%d_%H%M%S)"
    target="$base.$3"
    while [ -e "$target" ]; do      # two runs within the same second
        target="${base}_$n.$3"
        n=$((n + 1))
    done
    mv "$1" "$target"
    echo "Previous $1 saved as $target"
}

echo "== Building =="
make                                # compiler errors stop the script here

# Check the arguments first, so a typing mistake does not archive a good log.
./smartev -n "$@"

archive logs/run.log run log
archive gps.csv gps csv
archive telemetry.csv telemetry csv

echo "== Running =="
./smartev "$@" 2>&1 | tee logs/run.log

echo
echo "Log: logs/run.log   GPS track: gps.csv   Telemetry: telemetry.csv"
