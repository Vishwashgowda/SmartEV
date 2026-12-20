#!/usr/bin/env bash
#
# Fault injection: what does the complete program do when parts fail?
# Usage: tests/fault_test.sh ./smartev build/smartev_nomem
# The names H1..M5, L1..L7 refer to the findings in report/audit_fixes.md.

NOMEM=$(realpath "$2")
. "$(dirname "$0")/lib.sh"
PROGRAM=$(realpath "$PROGRAM")

run() { simulate "$1" -c "tests/scenarios/$1.conf"; }

# fails NAME ARGUMENTS...: the program must end with an error, and in time
fails() {
    LOG="$WORK/$1.log"
    shift
    timeout 15 "$PROGRAM" -g "$WORK/x.csv" -t "$WORK/x2.csv" "$@" > "$LOG" 2>&1
    local code=$?
    [ "$code" -ne 0 ] && [ "$code" -ne 124 ]
    result $? "ends with an error, without hanging"
}

echo
echo "===== SmartEV FAULT INJECTION TESTS ====="

echo; echo "H1: no memory for the fault code"
NORMAL=$PROGRAM; PROGRAM=$NOMEM
run overheat
PROGRAM=$NORMAL
has "[t=010] [DIAG] Fault code P0A7E could NOT be stored" "storing really failed"
column_is 10 state STOPPED "STOPPED although nothing was stored"
column_is 15 speed_kmh 0.0 "the car stands"
column_is 22 state STOPPED "still STOPPED when cool, until cleared"
has "[t=025] [CONTROLLER] State: STOPPED -> CRUISE" "resumes after clearing"

echo; echo "H2: repeated false speed readings"
run speed_false
has "(3 in a row)" "rejections are counted"
has "IMPLAUSIBLE, 200 km/h, expected 0" "200 km/h still rejected after 8 s"
[ "$(awk -F, 'NR > 1 && $4 > 60' "$TELEMETRY" | wc -l)" -eq 0 ]
result $? "200 km/h never believed"
column_is 12 state STOPPED "stops after 3 readings without trust"
has "[t=020] [CONTROLLER] State: STOPPED -> CRUISE" "resumes after 3 good readings"

echo; echo "H3: missing sensors"
run speed_lost
column_is 11 speed DEGRADED "speed missing: predicted at first"
column_is 11 state CRUISE "short gap does not stop the car"
column_is 12 reason "SPEED SENSOR LOST" "longer gap stops the car"
column_is 17 state STOPPED "not resumed too early"
column_is 18 state CRUISE "resumed after 3 readings"

run speed_flood
column_is 12 reason "SPEED SENSOR LOST" "lasting flood stops the car"

run range_lost
column_is 11 reason "DISTANCE SENSOR DEGRADED" "LiDAR lost: limited speed"
column_is 11 target_kmh 50 "limit is 50 km/h"
column_is 14 state BRAKE "obstacle found with the camera alone"
column_is 19 reason "DISTANCE SENSORS LOST" "both lost: BRAKE"
column_is 24 state CRUISE "normal again after recovery"

run closing_lost
column_is 14 reason OBSTACLE "closing speed lost: obstacle still found"
column_is 17 state BRAKE "waits although the car stands"

run temperature_lost
column_is 7 state CRUISE "battery temperature: short gap tolerated"
column_is 8 reason "BATTERY TEMPERATURE UNKNOWN" "then STOPPED"
column_is 8 battery_temp_c "" "telemetry shows no value, not zero"
has "REFUSED, battery temperature is unknown" "clearing refused"
column_is 15 state CRUISE "resumed after recovery"
has "[t=023] [THERMAL] Coolant temperature unknown: fan ON" "coolant lost: fan on"
column_is 24 state CRUISE "coolant lost: car keeps driving"

echo; echo "H4: believable false messages"
run spoofing
has "not authentic 4, old 1, duplicate 1, invalid value 1" "each attack has its reason"
[ "$(awk -F, '$1 >= 10 && $4 < 45' "$TELEMETRY" | wc -l)" -eq 0 ]
result $? "false 20 km/h never believed"
column_is 21 target_kmh 50 "M4: driver request of 200 km/h ignored"

echo; echo "M1: sensor process late, hanging, or gone"
run ipc_late
has "No data for 200 ms (attempt 1 of 3)" "delay is noticed"
column_is 10 state CRUISE "drive continues after a late answer"
SECONDS=0
fails ipc_hang -c tests/scenarios/ipc_hang.conf
[ "$SECONDS" -le 5 ]; result $? "hanging process: ended within 5 s"
has "FAIL-SAFE: no sensor data, motor off, full brake" "fail-safe command sent"
has "Sensor process does not end: terminating it" "hanging process is terminated"
fails ipc_exit -c tests/scenarios/ipc_exit.conf
has "Connection to sensor process lost" "lost process is reported"
has "FAIL-SAFE" "fail-safe state entered"

echo; echo "M2: several closures in one second"
run closures
has "Road closed at (4,7)" "first closure applied"
has "Road closed at (5,1)" "last closure applied"
has "Road closure ignored: (9,9)" "closure outside the map ignored"
[ "$(grep -c 'New route' "$LOG")" -eq 1 ]; result $? "planned once"
! grep 'New route' "$LOG" | grep -qE '\(4,7\)|\(5,1\)'
result $? "new route avoids both cells"

echo; echo "M3: V2V attacks"
run v2v_attacks
column_is 10 state CRUISE "wrong tag and unknown sender ignored"
column_is 12 reason "V2V WARNING" "genuine warning accepted"
column_is 20 state CRUISE "recorded warning ignored"
has "V2V dropped      : 3" "three packets dropped"

echo; echo "M5: battery empty during a V2V warning"
run empty_battery
column_is 4 reason "V2V WARNING" "V2V beats low battery"
column_is 7 reason "BATTERY EMPTY" "empty battery beats V2V"
column_is 7 brake_kmh_per_s 30 "brakes work with an empty battery"
column_is 8 speed_kmh 0.0 "the car stops instead of coasting"
has "Overridden: V2V WARNING" "override is explained"

echo; echo "L2: run.sh checks its arguments first"
mkdir "$WORK/copy" && cp -r Makefile run.sh src include config "$WORK/copy"
mkdir "$WORK/copy/logs" && echo "good log" > "$WORK/copy/logs/run.log"
! "$WORK/copy/run.sh" abc > /dev/null 2>&1; result $? "wrong argument refused"
[ "$(cat "$WORK/copy/logs/run.log")" = "good log" ]
result $? "previous log untouched"

echo; echo "L3: mistakes in scenario files"
while IFS= read -r line; do
    printf 'set duration 70\n%s\n' "$line" > "$WORK/bad.conf"
    ! "$PROGRAM" -n -c "$WORK/bad.conf" > /dev/null 2>&1
    result $? "refused: ${line:0:40}"
done << 'LINES'
at 5 coolant 80 extra
at -1 media 0
at 71 media 0
at 5.5 media 0
at 5 coolant nan
at 5 coolant 12abc
at 5 driver_speed 121
at 5 driver_speed
at 5 drop nothing 3
set initial_soc 80.9
set initial_soc 80 90
set duration 300
something else
at 5 v2v AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA
LINES

finish
