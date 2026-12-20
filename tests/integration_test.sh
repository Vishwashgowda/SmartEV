#!/usr/bin/env bash
#
# Run the complete program with several scenarios and check its output.
# Usage: tests/integration_test.sh ./smartev

. "$(dirname "$0")/lib.sh"

echo
echo "===== SmartEV INTEGRATION TESTS ====="

echo; echo "Default drive, 80 % SOC"
simulate default
[ "$(grep -c 'SmartEV  t =' "$LOG")" -eq 15 ]; result $? "M1 dashboard every 5 s"
dash_has 0 State "CRUISE" "M1 CRUISE at t=0"
dash_has 0 Media "PLAYING" "M1 music playing"
speed_between 10 37 43 "M1 about 40 km/h at t=10"
speed_between 20 85 92 "M2 about 90 km/h at t=20"
dash_has 20 Warnings "OVERSPEED" "M2 overspeed warning above 80 km/h"
has "fused 18.20 m" "M3 fused distance 18.20 m"
has "[t=020] [SAFETY] Threshold: TTC 1.82 s" "M3 TTC 1.82 s at t=20"
dash_has 25 State "BRAKE" "M3 BRAKE during obstacle"
dash_has 25 Media "MUTED" "M3 music muted"
speed_between 25 0 0 "M3 stopped at t=25"
has "Regenerative braking" "M3 regenerative braking"
has "[t=030] [CONTROLLER] State: BRAKE -> CRUISE" "M3 resumes at t=30"
has "[t=025] [NAV] Road closed at (4,7), replanning from (0,4)" "M4 closure at t=25"
has "New route: 18 moves" "M4 new route"
! grep -F "New route" "$LOG" | grep -qF "(4,7)"; result $? "M4 new route avoids (4,7)"
[ "$(wc -l < "$GPS")" -eq 16 ]; result $? "M4 gps.csv has header and 15 rows"
grep -qx "25,0,4,12.9340,77.5360" "$GPS"; result $? "M4 gps.csv coordinates"
has "[t=034] [V2V] Packet dropped" "M5 other packet dropped"
has "[t=035] [V2V] Warning received over UDP: BRAKE" "M5 warning at t=35"
has "[t=035] [CONTROLLER] State: CRUISE -> SLOW, target 20" "M5 slows to 20 km/h"
has "[t=040] [CONTROLLER] State: SLOW -> CRUISE" "M5 ends after 5 s"
speed_between 40 17 22 "M5 about 20 km/h at t=40"
has "[t=045] [THERMAL] Coolant 95 C: fan ON" "M6 fan on at t=45"
has "[t=050] [THERMAL] Coolant 78 C: fan OFF" "M6 fan off at t=50"
[ "$(grep -c '\[THERMAL\]' "$LOG")" -eq 2 ]; result $? "M6 fan switched only twice"
has "[t=055] [DIAG] Fault code P0A7E stored" "M6 P0A7E stored"
dash_has 60 State "STOPPED" "M6 STOPPED during fault"
speed_between 60 0 0 "M6 speed 0 during fault"
has "[t=060] [OBD] PID 0x0D vehicle speed   : 0 km/h" "M6 OBD speed"
has "[t=060] [OBD] PID 0x05 coolant temp    : 78 C" "M6 OBD coolant"
has "[t=060] [OBD] PID 0x5B battery charge" "M6 OBD battery"
has "[t=060] [OBD] Fault code : P0A7E" "M6 OBD fault code"
has "[t=062] [OBD] Clear fault codes: REFUSED" "M6 clear refused while hot"
has "[t=065] [CONTROLLER] State: STOPPED -> CRUISE" "M6 resumes at t=65"
has "[t=015] [SECURITY] Frame REJECTED: UNKNOWN ID (ID 0x666" "M7 unknown ID"
has "[t=015] [SECURITY] Frame REJECTED: WRONG LENGTH" "M7 wrong length"
has "[t=016] [SECURITY] FLOOD detected: 8 frames of ID 0x100" "M7 flood"
has "[t=017] [SECURITY] Frame REJECTED: INVALID CHECKSUM" "M7 checksum"
has "CAN rejected     : 11 " "M7 exactly the 11 bad frames rejected"
dash_has 25 Warnings "SECURITY" "M7 security warning still visible at t=25"
dash "30" Warnings | grep -qv SECURITY; result $? "M7 security warning ended at t=30"
[ "$(wc -l < "$TELEMETRY")" -eq 72 ]; result $? "telemetry has header and 71 rows"
column_is 35 state "SLOW" "telemetry shows the state at t=35"

echo; echo "Repeatability"
cp "$LOG" "$WORK/first.log"; cp "$GPS" "$WORK/first.csv"
cp "$TELEMETRY" "$WORK/first.telemetry.csv"
simulate second
# Only the process IDs may differ.
diff <(sed 's/PID [0-9]*)//' "$WORK/first.log") \
     <(sed 's/PID [0-9]*)//' "$LOG") > /dev/null &&
    cmp -s "$WORK/first.csv" "$GPS" &&
    cmp -s "$WORK/first.telemetry.csv" "$TELEMETRY"
result $? "two runs give the same output"

echo; echo "21 % SOC"
simulate low 21
has "[t=002] [BATTERY] Charge 19.89 % is below 20 %" "limit triggered at 19.89 %"
has "[t=002] [CONTROLLER] State: CRUISE -> SLOW, target 30" "limited to 30 km/h"
dash_has 15 State "SLOW" "SLOW although the driver asks for 90 km/h"
speed_between 15 27 32 "about 30 km/h at t=15"
dash_has 15 Speed "(target 30)" "target stays 30 km/h after the 90 km/h request"
has "EMPTY: no energy left" "empty battery is handled"

echo; echo "Combined safety events"
simulate combined -c tests/scenarios/combined.conf
has "[t=005] [SAFETY] Priority: 3 (V2V WARNING)" "V2V beats low battery"
has "[t=007] [SAFETY] Priority: 2 (OBSTACLE)" "obstacle beats V2V"
has "[t=009] [SAFETY] Priority: 1 (BATTERY FAULT)" "battery fault beats obstacle"
has "[t=009] [SAFETY] Overridden: OBSTACLE" "overridden request is reported"
has_not "[t=010] [CONTROLLER]" "stays stopped when the obstacle clears"
has_not "[t=012] [CONTROLLER]" "stays stopped until the code is cleared"
has "[t=015] [SAFETY] Priority: 4 (LOW BATTERY)" "then low battery applies"

echo; echo "Sensor plausibility (original enhancement)"
simulate plausibility -c tests/scenarios/plausibility.conf
has "[t=010] [SECURITY] Speed reading REJECTED: IMPLAUSIBLE" "false 200 km/h rejected"
has "[t=012] [SECURITY] Speed reading REJECTED: IMPLAUSIBLE" "false 0 km/h rejected"
speed_between 10 45 55 "speed kept during the attack"
has "[t=020] [PLAUSIBILITY] LiDAR 18.0 m and camera 200.0 m disagree" "mismatch found"
has "[t=020] [CONTROLLER] State: CRUISE -> BRAKE" "brakes although one sensor is blind"

echo; echo "Errors"
for bad in abc 101 -5; do
    ! "$PROGRAM" -n -- "$bad" > /dev/null 2>&1
    result $? "initial SOC '$bad' refused"
done
! "$PROGRAM" -c "$WORK/missing.conf" > /dev/null 2>&1; result $? "missing scenario file"
echo "at 5 nonsense" > "$WORK/bad.conf"
! "$PROGRAM" -c "$WORK/bad.conf" > /dev/null 2>&1; result $? "invalid scenario file"
! timeout 30 "$PROGRAM" -g /nonexistent/gps.csv -t "$WORK/t.csv" > /dev/null 2>&1
[ $? -eq 0 ]; result $? "unwritable GPS file reported"

finish
