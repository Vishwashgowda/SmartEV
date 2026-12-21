#!/usr/bin/env bash
#
# Tests for the interface layer: the telemetry CSV, the run.sh modes and the
# optional terminal dashboard build. The run.sh checks use a copy of the
# project, so the real logs/ and data/ folders are never touched.
#
#   ./tests/ui_test.sh [./smartev]

. "$(dirname "$0")/lib.sh"

echo
echo "===== SmartEV INTERFACE TESTS ====="

echo; echo "Telemetry CSV"
simulate csv
expected="time,state,reason,speed_kmh,target_kmh,pwm_percent,brake_kmh_per_s,\
soc_percent,battery_temp_c,coolant_temp_c,fan,warnings,row,column,health,\
speed,lidar,camera,closing,battery_temp,coolant,media,priority,driver_kmh,\
distance_m,ttc_s,v2v_active,can_accepted,can_rejected,can_not_authentic,\
can_stale,can_duplicate,can_flooded,speed_implausible,v2v_dropped,dtc_count,\
dtc_codes,route_moves_left,route_exists,arrived"
[ "$(head -n 1 "$TELEMETRY")" = "$expected" ]
result $? "header has the 40 stable column names"
[ "$(wc -l < "$TELEMETRY")" -eq 72 ]; result $? "header and one row per second"
awk -F, 'NR > 1 && (NF != 40 || $1 != NR - 2) { bad = 1 } END { exit bad }' \
    "$TELEMETRY"
result $? "every row has 40 fields and the next second"
! grep -qiE 'nan|-?inf,[^,]*,[^,]*$' "$TELEMETRY"
result $? "no NaN values"
column_is 55 dtc_codes "P0A7E" "fault code column at t=55"
column_is 55 priority "1" "priority column at t=55"
column_is 0 can_rejected "0" "counters start at 0"
[ "$(column 70 can_rejected)" -gt 0 ]; result $? "rejected frames counted"
[ "$(column 70 ttc_s)" = "inf" ]; result $? "nothing approaching: TTC inf"

simulate csv_lost -c tests/scenarios/range_lost.conf
lost=$(awk -F, 'NR > 1 && $25 == "" && $26 == ""' "$TELEMETRY" | wc -l)
[ "$lost" -gt 0 ]; result $? "lost distance is empty, not 0 ($lost rows)"

! timeout 30 "$PROGRAM" -g "$WORK/g.csv" -t "$WORK/no/such/dir.csv" \
    > "$WORK/bad_path.log" 2>&1
result $? "unwritable telemetry file stops the run"
grep -q "no/such/dir.csv" "$WORK/bad_path.log"
result $? "and the error names the file"

echo; echo "run.sh modes (in a copy of the project)"
# Under make sanitize/coverage the parent make passes its TARGET and CFLAGS
# on in MAKEFLAGS; the copy must be built the normal way.
unset MAKEFLAGS MFLAGS MAKELEVEL
COPY="$WORK/copy"
mkdir -p "$COPY/tests"
cp -r Makefile run.sh src include config ui "$COPY"
cp -r tests/scenarios "$COPY/tests"
mkdir "$COPY/logs" && echo "good log" > "$COPY/logs/run.log"

( cd "$COPY" && ./run.sh --bogus ) > "$WORK/r.log" 2>&1
[ $? -eq 2 ] && grep -q "unknown option '--bogus'" "$WORK/r.log"
result $? "unknown option refused with a message"
( cd "$COPY" && ./run.sh --csv -t x.csv ) > "$WORK/r.log" 2>&1
[ $? -eq 2 ]; result $? "--csv together with -t refused"
( cd "$COPY" && ./run.sh --csv abc ) > "$WORK/r.log" 2>&1
[ $? -ne 0 ]; result $? "--csv with a wrong argument refused"
[ "$(cat "$COPY/logs/run.log")" = "good log" ] && [ ! -e "$COPY/data/telemetry.csv" ]
result $? "nothing written or archived after a refused start"
( cd "$COPY" && ./run.sh --help ) > "$WORK/r.log" 2>&1
[ $? -eq 0 ] && grep -q -- "--tui" "$WORK/r.log"; result $? "--help explains the modes"
( cd "$COPY" && ./run.sh --tui < /dev/null ) > "$WORK/r.log" 2>&1
[ $? -eq 2 ] && grep -q "interactive terminal" "$WORK/r.log"
result $? "--tui without a terminal refused"

( cd "$COPY" && ./run.sh 21 ) > "$WORK/r.log" 2>&1
result $? "./run.sh 21 still works"
[ "$(wc -l < "$COPY/telemetry.csv")" -eq 72 ] && [ ! -e "$COPY/data" ]
result $? "terminal mode writes telemetry.csv as before"
cmp -s "$COPY/logs/run.log" "$WORK/r.log" ||
    [ "$(grep -c . "$COPY/logs/run.log")" -gt 100 ]
result $? "terminal mode writes logs/run.log"

( cd "$COPY" && ./run.sh --csv 21 ) > "$WORK/r.log" 2>&1
result $? "./run.sh --csv 21 works"
TELEMETRY="$COPY/data/telemetry.csv"
[ "$(wc -l < "$TELEMETRY")" -eq 72 ]; result $? "data/telemetry.csv written"
column_is 0 soc_percent "21.00" "it starts with 21 % charge"
first=$(md5sum < "$TELEMETRY")

( cd "$COPY" && ./run.sh -c tests/scenarios/combined.conf --csv ) \
    > "$WORK/r.log" 2>&1
result $? "-c scenario combined with --csv"
saved=$(ls "$COPY"/data/telemetry_*.csv 2> /dev/null | head -n 1)
[ -n "$saved" ] && [ "$(md5sum < "$saved")" = "$first" ]
result $? "previous data/telemetry.csv kept as data/telemetry_<time>.csv"
grep -q "Previous data/telemetry.csv saved as" "$WORK/r.log"
result $? "and the run says so"

( cd "$COPY" && DISPLAY= WAYLAND_DISPLAY= ./run.sh --web ) > "$WORK/r.log" 2>&1
result $? "./run.sh --web works without a display"
grep -q "ui/web/index.html" "$WORK/r.log" &&
    grep -q "data/telemetry.csv" "$WORK/r.log"
result $? "--web prints the page and the CSV to open"

echo; echo "Terminal dashboard build"
if printf '#include <curses.h>\n' | ${CC:-gcc} -E - > /dev/null 2>&1; then
    make -s -C "$COPY" tui > "$WORK/tui.log" 2>&1 &&
        [ -x "$COPY/build/smartev_tui" ]
    result $? "make tui builds build/smartev_tui"
    ! nm "$COPY/smartev" | grep -q "initscr"
    result $? "the simulation itself does not use ncurses"
else
    ! make -s -C "$COPY" tui > "$WORK/tui.log" 2>&1 &&
        grep -q "sudo apt install libncurses-dev" "$WORK/tui.log"
    result $? "no ncurses headers: make tui explains how to install them"
    echo "  (ncurses headers not installed: dashboard not built here)"
fi
make -s -C "$COPY" > /dev/null 2>&1 && ! nm "$COPY/smartev" | grep -q "initscr"
result $? "make still builds the simulation without ncurses"

finish
