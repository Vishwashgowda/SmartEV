# SmartEV: The 70-Second Drive

A simulated electric vehicle controller in C11 for Linux. Two processes
communicate over pipes using CAN-style frames and complete a 70-second test
drive with an obstacle, a closed road, a V2V warning, an overheating battery and
a network attack. One tick is one second of vehicle time; the whole drive takes
a fraction of a second to simulate.

## Build and run

Requires `gcc` and `make`. The simulation has no other dependencies. The
optional terminal dashboard also needs the ncurses development files, and the
web replay needs any modern browser (see below).

```sh
./run.sh            # 80 % initial charge
./run.sh 21         # 21 % initial charge: shows the low-battery limit
./run.sh -c tests/scenarios/combined.conf       # all safety events at once
./run.sh -c tests/scenarios/spoofing.conf       # forged and repeated messages
./run.sh -c tests/scenarios/speed_lost.conf     # a sensor fails and recovers

make test           # unit, full-program and fault-injection tests
make sanitize       # the same tests with AddressSanitizer and UBSan
make coverage       # the same tests, with the share of executed lines
make clean
```

`run.sh` writes `logs/run.log`, `gps.csv` (position every 5 s) and
`telemetry.csv` (all important values every second). The files of the previous
run are first moved to `logs/` with the date and time of that run in their name.

`./smartev -n -c FILE` checks the arguments and the scenario file without
driving.

## Three ways to watch a run

All three use the same simulation program, `./smartev`, with the same timing
and results. The interfaces only read what it writes; none of them can send
anything back to it.

| Command | What you see | Extra need |
|---|---|---|
| `./run.sh` | The original terminal output and dashboard (unchanged) | none |
| `./run.sh --tui` | A full-screen ncurses dashboard, replaying the run second by second | `libncurses-dev` |
| `./run.sh --csv` | The original output; telemetry goes to `data/telemetry.csv` | none |
| `./run.sh --web` | Like `--csv`, then opens the replay page `ui/web/index.html` | a browser |

The options combine with each other and with the usual arguments:

```sh
./run.sh --tui 21                                   # dashboard, 21 % charge
./run.sh --tui --csv -c tests/scenarios/combined.conf
./run.sh --csv 21                                   # data/telemetry.csv
./run.sh --web -c tests/scenarios/spoofing.conf
./run.sh --help
make tui          # only build the dashboard (build/smartev_tui)
make csv SOC=21   # same as ./run.sh --csv 21
make web
```

An unknown option such as `--gui` is refused with a message. `-t` cannot be
combined with `--tui`, `--csv` or `--web`, because they choose the telemetry
file. Arguments are checked before anything is moved, and an existing
`data/telemetry.csv` is never overwritten: it is first renamed to
`data/telemetry_<date>_<time>.csv`.

### Terminal dashboard (`--tui`)

Install the ncurses headers once (the runtime library is already part of
Ubuntu and Debian):

```sh
sudo apt install libncurses-dev       # Fedora: sudo dnf install ncurses-devel
```

Without them `make` and `./run.sh` still work; only `make tui` stops with
this hint. The dashboard starts `./smartev`, reads its telemetry through a
pipe and shows vehicle, battery, sensor health, the safety supervisor, CAN
and V2V security and an event log. The simulation itself finishes in a
fraction of a second, so the dashboard replays it at 4 seconds of drive per
real second.

Keys: `space` pause or play, `<-` `->` one second back or forward, `e` last
second, `r` restart, `+` `-` replay speed, `q` or `Ctrl+C` quit. The event log
scrolls on its own: `Up`/`Down` one event, `PgUp`/`PgDn` one page, `Home`
oldest, `End` newest. It follows the newest event until you scroll up, and
again after `End`; scrolling never changes the replay. The
terminal must be at least 80 x 24; it can be resized at any time. The full
log is saved to `logs/run.log` as usual. `build/smartev_tui -f data/telemetry.csv
-L logs/run.log` replays a saved run without simulating again.

### Web replay (`--web`)

`ui/web/index.html` is a static page: open it in Firefox, Chrome or Edge
straight from disk, no server needed. Choose `data/telemetry.csv` with
**Open telemetry CSV**, and optionally `logs/run.log` with **Add run log** for
the complete event log, the planned route and road closures. Browsers do not
let a page read files by itself, so the file has to be chosen once. See
[`ui/web/README.md`](ui/web/README.md).

### Telemetry CSV format

One header line, then one row per simulated second (`time` 0, 1, 2, ...).
Fields are separated by commas; a text field is quoted only if it contains
a comma, a quote or a line break, with quotes doubled (RFC 4180). An empty
field means "no value", for example a temperature while its sensor gives no
valid reading; it is never written as 0.

| Columns | Meaning |
|---|---|
| `time` | second of the drive |
| `state`, `reason` | CRUISE/SLOW/BRAKE/STOPPED and who decided it |
| `speed_kmh`, `target_kmh`, `pwm_percent`, `brake_kmh_per_s` | motion |
| `soc_percent`, `battery_temp_c`, `coolant_temp_c`, `fan` | battery and cooling |
| `warnings` | WARN_* bit flags in hex (see `include/vehicle.h`) |
| `row`, `column` | grid position |
| `health`, `speed` ... `coolant` | overall and per-sensor health |
| `media`, `priority`, `driver_kmh` | music, active safety priority (1 is the highest), driver request |
| `distance_m`, `ttc_s` | fused obstacle distance, time to collision (`inf`: not closing; empty: range lost) |
| `v2v_active`, `v2v_dropped` | V2V speed limit in force, packets refused |
| `can_accepted`, `can_rejected`, `can_not_authentic`, `can_stale`, `can_duplicate`, `can_flooded` | CAN counters since the start |
| `speed_implausible` | speed readings refused as implausible |
| `dtc_count`, `dtc_codes` | stored fault codes, separated by spaces |
| `route_moves_left`, `route_exists`, `arrived` | navigation |

The first 21 columns are unchanged from earlier versions, so older scripts
keep working; the others were added at the end.

### Troubleshooting

| Problem | Fix |
|---|---|
| `make tui` says the ncurses files are missing | `sudo apt install libncurses-dev`, or set `NCURSES_CFLAGS`/`NCURSES_LIBS` |
| `--tui needs an interactive terminal` | run it in a real terminal, not through a pipe or an IDE output panel |
| "Terminal too small" | enlarge the window to 80 x 24 or more |
| The browser did not open with `--web` | open the printed path of `ui/web/index.html` yourself |
| The page says the file is not a telemetry file | choose `data/telemetry.csv` (not `gps.csv` or the log) |
| The page reports a line number | the CSV was edited or cut off; create it again with `./run.sh --csv` |

## What to expect

This is a simulation for learning. It is not production software, does not
comply with ISO 26262, and uses CAN-style frames over a pipe instead of a real
CAN bus. The message authentication uses keys stored in the source code and only
shows the principle. The limitations are listed in section 23 of the report.

## Files

| Path | Purpose |
|---|---|
| `config/scenario.conf` | Timeline of the 70 seconds, PID gains, UDP port |
| `src/main.c` | Options, pipes, `fork()`, `waitpid()` |
| `src/sensor_simulator.c`, `vehicle_model.c` | Child process: car physics, sensors, attacker, other vehicle |
| `src/controller.c` | Parent process: scheduler table and all tasks |
| `src/safety.c` | Safety arbitration (the five priorities) |
| `src/can.c`, `ipc.c` | Frames, checksum, handler table; pipe input/output |
| `src/auth.c` | Message tags (SipHash) for CAN-style frames and V2V packets |
| `src/health.c` | State of each sensor: NORMAL, DEGRADED or FAULT |
| `src/security.c` | Flood detection, rejection logging, speed plausibility |
| `src/pid.c`, `battery.c`, `obstacle.c`, `thermal.c` | Control and monitoring calculations |
| `src/navigation.c` | A* route planning and GPS coordinates |
| `src/v2v.c` | UDP on 127.0.0.1 |
| `src/diagnostics.c` | Linked list of fault codes, OBD-II-style answers |
| `src/scheduler.c`, `scenario.c`, `log.c` | Scheduler, scenario file reader, log output |
| `src/telemetry.c` | The telemetry CSV: column names, writing rows, splitting lines |
| `ui/tui/smartev_tui.c` | Optional ncurses dashboard (separate program) |
| `ui/web/` | Static replay page: `index.html`, `style.css`, `app.js` |
| `tests/` | Unit tests, full-program tests, fault injection, interface tests, 16 scenarios |
| `data/` | Telemetry from `./run.sh --csv` (not in Git) |
| `logs/` | Example logs and test results |
| `report/` | Technical report, audit fixes, interface architecture, student learning guide |
