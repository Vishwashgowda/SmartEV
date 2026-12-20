# Helpers shared by the test scripts. Use with: . tests/lib.sh

cd "$(dirname "$0")/.." || exit 1
PROGRAM=${1:-./smartev}
WORK=$(mktemp -d)
trap 'rm -rf "$WORK"' EXIT

RUN=0
FAILED=0

result() {      # result EXIT_CODE NAME
    RUN=$((RUN + 1))
    if [ "$1" -eq 0 ]; then
        echo "  PASS  $2"
    else
        FAILED=$((FAILED + 1))
        echo "  FAIL  $2"
    fi
}

simulate() {    # simulate NAME ARGUMENTS...
    LOG="$WORK/$1.log"
    GPS="$WORK/$1.csv"
    TELEMETRY="$WORK/$1.telemetry.csv"
    shift
    timeout 30 "$PROGRAM" -g "$GPS" -t "$TELEMETRY" "$@" > "$LOG" 2>&1
    result $? "program ended normally"
}

has()    { grep -qF -- "$1" "$LOG"; result $? "$2"; }
has_not() { ! grep -qF -- "$1" "$LOG"; result $? "$2"; }

# dash SECOND FIELD: print one line of the dashboard shown at that second
dash() {
    awk -v t="$1" -v field="$2" '
        /^\+-+ SmartEV/ { shown = ($5 == t) }
        shown && $2 == field' "$LOG"
}
dash_has() {    # dash_has SECOND FIELD TEXT NAME
    dash "$1" "$2" | grep -qF -- "$3"; result $? "$4"
}
speed_between() {   # speed_between SECOND LOW HIGH NAME
    dash "$1" Speed | awk -v lo="$2" -v hi="$3" '
        { ok = ($4 >= lo && $4 <= hi) } END { exit !ok }'
    result $? "$4"
}

# column SECOND NAME: one value from the telemetry file
column() {
    awk -F, -v t="$1" -v name="$2" '
        NR == 1 { for (i = 1; i <= NF; i++) if ($i == name) c = i; next }
        $1 == t { print $c }' "$TELEMETRY"
}
column_is() {   # column_is SECOND NAME VALUE TEST
    [ "$(column "$1" "$2")" = "$3" ]; result $? "$4"
}

finish() {
    echo
    echo "$RUN checks, $FAILED failed"
    [ "$FAILED" -eq 0 ]
}
