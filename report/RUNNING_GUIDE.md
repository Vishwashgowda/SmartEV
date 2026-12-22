# SmartEV: Build, Run and Testing Guide

This guide explains how to build SmartEV from a clean checkout, run it in each
mode, run every test, and check that the results are right. Every command was
run against the current `Makefile`, `run.sh`, `tests/` and sources. The
expected output shown below comes from those runs.

All commands are run from the project folder (the one that holds `Makefile`).

Contents:

1. Prerequisites
2. Building from a clean state
3. Running: the four modes
4. The seven missions and the scenario files
5. Tests
6. Expected output, command by command
7. Where files are written
8. Cleaning and rebuilding
9. Common errors and their solutions
10. First run: recommended sequence

---

## 1. Prerequisites

| Needed for | Package (Ubuntu/Debian) | Check with |
|---|---|---|
| Everything | `gcc` (C11), `make`, `bash` | `gcc --version`, `make --version` |
| `make sanitize` | gcc's AddressSanitizer and UBSan (they come with `gcc` on Ubuntu) | `make sanitize` |
| `make coverage` | `gcov` (comes with `gcc`) | `gcov --version` |
| Terminal dashboard (`--tui`) only | `libncurses-dev` | `printf '#include <curses.h>\n' \| gcc -E - > /dev/null && echo ok` |
| Web replay (`--web`) only | Firefox, Chrome or Edge | n/a |
| Opening the browser automatically | `xdg-open` (package `xdg-utils`) and a desktop session | `command -v xdg-open` |

The simulation needs Linux: it uses `fork()`, pipes, `poll()` and a UDP socket on
`127.0.0.1`. It was tested with gcc 13.3 on Ubuntu 24.04.

Installing everything at once:

```sh
sudo apt install build-essential libncurses-dev xdg-utils
```

`libncurses-dev` is optional. Without it, everything except `make tui` and
`./run.sh --tui` works.

---

## 2. Building from a clean state

```sh
make clean      # removes build/ and ./smartev
make            # builds ./smartev
```

Expected: one `gcc ... -c src/<file>.c -o build/<file>.o` line per source
file (21 files), then the link line ending in `-o smartev`. There must be no
warnings: the flags include `-Wall -Wextra -Werror`, so any warning stops the
build. Running `make` again prints `make: Nothing to be done for 'all'.`

Optional terminal dashboard:

```sh
make tui        # builds build/smartev_tui (needs libncurses-dev)
```

`make tui` only builds the dashboard. It does not change `./smartev`, and `make`
never builds the dashboard.

If ncurses is installed somewhere unusual, set the two variables, for example
`make tui NCURSES_CFLAGS=-I/opt/ncurses/include NCURSES_LIBS="-L/opt/ncurses/lib -lncursesw"`.

---

## 3. Running: the four modes

`./run.sh` builds the program first (it calls `make`), so you do not need to
run `make` before it. All modes run the same `./smartev` with the same
scenario, timing and results; they only differ in how you see the run.

### 3.1 Normal terminal mode (the original)

```sh
./run.sh                 # 80 % initial charge, config/scenario.conf
./run.sh 21              # 21 % initial charge: low-battery limit from t=2
./run.sh -c FILE         # another scenario file
./run.sh -c FILE 50      # scenario file and initial charge together
```

You can also run the program yourself with `./smartev` (after `make`):

```
./smartev [-c scenario] [-g gps.csv] [-t telemetry.csv] [-n] [initial SOC]
```

| Option | Meaning | Default |
|---|---|---|
| `-c FILE` | scenario file | `config/scenario.conf` |
| `-g FILE` | GPS track output | `gps.csv` |
| `-t FILE` | telemetry output | `telemetry.csv` |
| `-n` | only check the arguments and the scenario file, do not drive | |
| `SOC` | initial charge, whole number 0..100 | `set initial_soc` in the scenario (80) |

`make run` and `make run SOC=21` run `./smartev` or `./smartev 21` directly,
without `run.sh`: the output is not saved to `logs/run.log`.

### 3.2 Terminal dashboard (`--tui`)

```sh
./run.sh --tui
./run.sh --tui 21
./run.sh --tui -c tests/scenarios/combined.conf
./run.sh --tui --csv     # also save the telemetry to data/telemetry.csv
```

`run.sh` builds the dashboard with `make tui` and starts it. The dashboard
starts `./smartev` itself and shows:

- a header: time, play state, replay speed and the simulation status;
- Vehicle, Battery & cooling, Sensor health, Safety supervisor (mode, reason,
  priority, obstacle, TTC) and Network & security (CAN counters, V2V, fault
  codes, position, route);
- an event log.

The simulation finishes in a fraction of a second, so the dashboard shows the
recording at 4 seconds of drive per real second (1 to 32 with `+`/`-`).

| Key | Action |
|---|---|
| `space` | pause / play |
| `<-` `->` | one second back / forward (pauses) |
| `e` | last second |
| `r` | restart from the first second and play |
| `+` `-` | faster / slower |
| `q`, `Ctrl+C` | quit (restores the terminal, stops the simulation) |
| `Up` / `Down` | event log: one event up / down |
| `PgUp` / `PgDn` | event log: one page up / down |
| `Home` / `End` | event log: oldest event / newest event |

The event log keys move only the log, never the replay time or play state.
The log shows the events up to the second on screen and follows the newest
one. Scrolling up stops that (the frame shows `scrolled - End to follow`)
until you press `End`. The title shows the position, e.g.
`Event log (12-23 of 45)`, and arrows on the bottom border count the older
and newer events out of view.

The terminal must be at least 80 columns x 24 lines; it may be resized at any
time. The dashboard needs a real terminal. Run directly, it also replays a saved run
without simulating again:

```sh
build/smartev_tui -f data/telemetry.csv -L logs/run.log   # replay files
build/smartev_tui -r 8 -- 21                               # 8 s per second, 21 % SOC
```

Options of `build/smartev_tui`: `-r rate` (1..32), `-f csv` replay a telemetry
file, `-L log` its log for the event log, `-l file` save the run's log,
`-o file` save the run's telemetry, `-x program` simulation program (default
`./smartev`). Arguments after them (or after `--`) go to `./smartev`.

### 3.3 CSV export (`--csv`)

```sh
./run.sh --csv
./run.sh --csv 21
./run.sh --csv -c tests/scenarios/spoofing.conf
make csv              # same as ./run.sh --csv
make csv SOC=21       # same as ./run.sh --csv 21
```

The normal terminal output, with the telemetry written to `data/telemetry.csv`
(one header line and one row per second). An existing `data/telemetry.csv` is
renamed to `data/telemetry_<date>_<time>.csv` first, never overwritten. The
column list is in `README.md`, section "Telemetry CSV format".

### 3.4 Web replay (`--web`)

```sh
./run.sh --web
./run.sh --web -c tests/scenarios/combined.conf
make web
```

This is `--csv` followed by opening `ui/web/index.html` with `xdg-open`, if a
desktop session is running. Otherwise it prints the paths to open yourself.
You can also open `ui/web/index.html` from a file manager at any time. In
the page:

1. **Open telemetry CSV**: choose `data/telemetry.csv`.
2. **Add run log** (optional): choose `logs/run.log` for the full event log,
   the planned route and closed roads on the map.
3. Use play/pause, the step buttons, the slider, or click a chart, the state
   timeline or an event. Keys: `space`, `<-` `->`, `Home`, `End`.

The page runs entirely in the browser: no server, no internet, nothing is
uploaded. A browser does not let a page opened from disk read files on its
own, so the CSV must be chosen in the dialog.

### 3.5 Combining options

| Command | Result |
|---|---|
| `./run.sh --tui --csv 21` | dashboard; telemetry saved to `data/telemetry.csv` |
| `./run.sh --tui --web` | dashboard, then the web page is opened |
| `./run.sh --csv -c FILE 30` | scenario and SOC with CSV export |
| `./run.sh --help` | list of options, exit code 0 |
| `./run.sh --gui` (any unknown `--option`) | refused: `run.sh: unknown option '--gui'`, exit code 2 |
| `./run.sh --csv -t x.csv` | refused: `-t cannot be used with --tui, --csv or --web`, exit code 2 |

The arguments are checked (`./smartev -n`) before any file is moved, so a
typing mistake never archives a good log.

---

## 4. The seven missions and the scenario files

### 4.1 The seven missions: one 70-second drive

All seven missions are events in `config/scenario.conf`, so **one run
performs all of them**:

```sh
./run.sh            # or ./run.sh --tui / --csv / --web
```

| Mission | Seconds | What happens | Lines in `logs/run.log` that show it |
|---|---|---|---|
| 1 Wake the car | 0 | Driver asks 40 km/h, music on, CRUISE | `[MEDIA] Music PLAYING`, `State: STOPPED -> CRUISE` |
| 2 Highway | 10 | Driver asks 90 km/h; PID control, overspeed warning above 80 km/h | dashboard `Warnings : OVERSPEED` |
| 7 Under attack | 15-17 | Unknown ID, wrong length, flood of 8 frames, bad checksum, all rejected | `[ATTACKER]`, `[SECURITY] Frame REJECTED`, `FLOOD detected` |
| 3 Obstacle | 20-30 | LiDAR 18 m, camera 19 m, closing 10 m/s: TTC 1.82 s, BRAKE, music muted | `Trigger: obstacle ... fused 18.20 m`, `State: CRUISE -> BRAKE`, `Music MUTED` |
| 4 Road closed | 25 | Cell (4,7) closed, A* replans | `Road closed at (4,7)`, `New route: 18 moves` |
| 5 V2V warning | 34-35 | Unprotected `SPEEDUP` packet dropped; authentic `BRAKE` limits to 20 km/h for 5 s | `[V2V] Packet dropped`, `Warning received over UDP: BRAKE` |
| 6 Heat | 43-65 | Fan hysteresis (on at 95 C, off at 78 C); battery 65 C: STOPPED and P0A7E; OBD read; clearing refused at 62 s, accepted at 65 s, drive resumes | `fan ON`, `fan OFF`, `Fault code P0A7E stored`, `Clear fault codes: REFUSED`, `ACCEPTED` |

To look at one mission:

```sh
grep -E "ATTACKER|SECURITY" logs/run.log          # mission 7
grep -E "obstacle|BRAKE|MUTED" logs/run.log       # mission 3
grep -E "Road closed|route" logs/run.log          # mission 4
grep "V2V" logs/run.log                           # mission 5
grep -E "THERMAL|P0A7E|OBD" logs/run.log          # mission 6
```

Mission 2's low-battery rule (30 km/h below 20 % charge) is shown with
`./run.sh 21`: `[t=002] [SAFETY] Priority: 4 (LOW BATTERY)` and
`State: CRUISE -> SLOW, target 30 km/h`.

`report/technical_report.md` has the full table of mission requirements and the
tests that check them, and `report/STUDENT_LEARNING_GUIDE.md` walks through the
run second by second.

### 4.2 Scenario files (`tests/scenarios/`)

Run any of them in any mode:

```sh
./run.sh -c tests/scenarios/spoofing.conf
./run.sh --tui -c tests/scenarios/combined.conf
./smartev -n -c tests/scenarios/closures.conf     # only check the file
```

| File | Situation | Exit code |
|---|---|---|
| `combined.conf` | 15 % charge and all safety requests at once (40 s) | 0 |
| `spoofing.conf` | believable forged and repeated messages without the key | 0 |
| `plausibility.conf` | a broken but genuine sensor (plausibility checks) | 0 |
| `speed_lost.conf` | speed sensor silent for 6 s: hold, stop, resume | 0 |
| `speed_false.conf` | speed sensor reports 200 km/h again and again | 0 |
| `speed_flood.conf` | a lasting flood suppresses genuine speed frames | 0 |
| `range_lost.conf` | LiDAR and camera silent | 0 |
| `closing_lost.conf` | closing speed unknown when an obstacle appears | 0 |
| `temperature_lost.conf` | battery and coolant temperatures silent | 0 |
| `closures.conf` | three road closures in one second, one off the map | 0 |
| `v2v_attacks.conf` | V2V packets forged or replayed | 0 |
| `empty_battery.conf` | battery runs empty during a V2V warning | 0 |
| `ipc_late.conf` | sensor process answers 400 ms late | 0 |
| `ipc_exit.conf` | sensor process ends at t=5: fail-safe stop | **1** (expected) |
| `ipc_hang.conf` | sensor process hangs: fail-safe stop after about 2.7 s | **1** (expected) |
| `overheat.conf` | used by the fault test with `build/smartev_nomem` | 0 |

`ipc_exit` and `ipc_hang` show the fail-safe: the log has
`[SAFETY] FAIL-SAFE: no sensor data, motor off, full brake, state STOPPED`,
and the summary says `Controller : FAILED`. With `run.sh` these two runs end
the script with exit code 1.

All scenario files at once (without touching `logs/`):

```sh
make
for f in tests/scenarios/*.conf; do
    ./smartev -c "$f" -g /dev/null -t /dev/null > /dev/null 2>&1
    echo "$f: exit code $?"
done
```

Expected: exit code 0 for all, except `ipc_exit.conf` and `ipc_hang.conf` (1).

The scenario file format is explained at the top of `config/scenario.conf`
(`set <name> <value>` and `at <second> <event> [args]`).

---

## 5. Tests

| Command | What runs | Time (approx.) |
|---|---|---|
| `make test` | all five test programs below | 7 s |
| `make sanitize` | the same tests built with AddressSanitizer and UBSan | 9 s |
| `make coverage` | the same tests with gcov, then line coverage per file | 7 s |

`make test` runs, in order:

| Part | Command run by make | Checks |
|---|---|---|
| Unit tests: CAN frames, checksum, authentication | `./build/can_test` | 23 |
| Unit tests: PID, battery, obstacle, navigation, thermal, diagnostics, safety, health, IPC, scheduler, V2V, telemetry CSV | `./build/modules_test` | 99 |
| Integration tests: whole program, 80 % and 21 %, repeatability, combined, plausibility, errors | `./tests/integration_test.sh ./smartev` | 74 |
| Fault-injection tests: no memory, false and missing sensors, forged messages, late/hanging/ended sensor process, closures, V2V attacks, empty battery, bad scenario files | `./tests/fault_test.sh ./smartev ./build/smartev_nomem` | 84 |
| Interface tests: telemetry CSV, `run.sh` modes, dashboard build | `./tests/ui_test.sh ./smartev` | 33 |

Each part can also be run alone after `make test` has built it once, e.g.
`./build/modules_test` or `./tests/fault_test.sh ./smartev ./build/smartev_nomem`.

`tests/ui_test.sh` tests `run.sh` in a temporary copy of the project, so your
`logs/` and `data/` are not changed. When the ncurses headers are missing, it
checks that `make tui` prints the install hint; when they are installed, it
checks that the dashboard builds.

`make sanitize` builds into `build/sanitize/`. Any memory error or undefined
behaviour stops the test with a report that starts with `ERROR: AddressSanitizer`
or `runtime error:`.

`make coverage` builds into `build/coverage/` and prints, for each source file:

```
File 'src/telemetry.c'
Lines executed:100.00% of 88
```

---

## 6. Expected output, command by command

| Command | Expected result | Exit code |
|---|---|---|
| `make` (clean) | compile lines, no warnings, `./smartev` exists | 0 |
| `make tui` without ncurses headers | `The terminal dashboard needs the ncurses development files.` / `Install them with:  sudo apt install libncurses-dev` | 2 |
| `make tui` with headers | `build/smartev_tui` exists | 0 |
| `./run.sh` | see below | 0 |
| `./run.sh 21` | `Priority: 4 (LOW BATTERY)` at t=2, state SLOW, `Final charge : 0.62 %` | 0 |
| `./run.sh --csv 21` | as `./run.sh 21`, last line `Telemetry: data/telemetry.csv`; the first data row starts `0,CRUISE,DRIVER REQUEST,0.0,40,100,0,21.00,` | 0 |
| `./run.sh --web` without a desktop | paths of `ui/web/index.html`, `data/telemetry.csv`, `logs/run.log`, then `No graphical display found: open the page yourself.` | 0 |
| `./run.sh --web` with a desktop | the same paths, `Opening the page in your browser ...`, browser opens | 0 |
| `./run.sh --tui` | full-screen dashboard; header `SmartEV Command Centre  t = .. s / 70`, at the end `simulation finished (exit 0)`; after `q`: `Log: logs/run.log ...` | 0 |
| `./smartev -n` | nothing printed | 0 |
| `make test` | five blocks, each ending `N checks, 0 failed` (23, 99, 74, 84, 33) | 0 |
| `make sanitize` | the same five lines, no sanitizer report | 0 |
| `make coverage` | the same five lines, then a coverage line per file | 0 |

### `./run.sh` in detail

```
== Building ==
make: Nothing to be done for 'all'.
Previous logs/run.log saved as logs/run_<date>_<time>.log
Previous gps.csv saved as logs/gps_<date>_<time>.csv
Previous telemetry.csv saved as logs/telemetry_<date>_<time>.csv
== Running ==
====================================
       SmartEV Vehicle Controller
       The 70-Second Drive
====================================
V2V receiver     : UDP 127.0.0.1:5005
[t=000] [DRIVER] Requests 40 km/h
...
+---------------- SmartEV  t =   0 s ----------------
| Speed    :   0.0 km/h  (target 40)
| PWM duty : 100.0 %     (brake off)
| Battery  :  80.0 %     (32 C)
| State    : CRUISE  (DRIVER REQUEST)
...
===== Drive summary =====
Final charge     : 57.63 %
Final position   : row 2, column 0 (still on the way)
Stored faults    : 0
CAN accepted     : 436
CAN rejected     : 11 (unknown ID 1, length 1, checksum 1, flood 8,
                   not authentic 0, old 0, duplicate 0, invalid value 0, implausible 0)
V2V dropped      : 1
Controller       : finished (parent, PID ...)
Sensor process   : finished (child, PID ...)

Log: logs/run.log   GPS track: gps.csv   Telemetry: telemetry.csv
```

The "Previous ... saved" lines appear only when there was a previous file.
The run is deterministic: the numbers in the summary are the same on every
run (only the process IDs change, and the UDP port if 5005 is in use).
A dashboard block is printed every 5 seconds of drive time.

`logs/example_soc21.log`, `logs/example_combined.log`,
`logs/example_spoofing.log` and `logs/example_plausibility.log` are complete
reference logs to compare against. `logs/test_results.txt` is a saved test run
from 20 December 2026; it was made before the interface tests and the
telemetry unit tests existed, so it shows fewer checks than a current
`make test`.

---

## 7. Where files are written

| File | Written by | Notes |
|---|---|---|
| `smartev` | `make` | the simulation program (not in Git) |
| `build/*.o`, `build/*.d` | `make` | object and dependency files (not in Git) |
| `build/can_test`, `build/modules_test`, `build/smartev_nomem` | `make test` | test programs |
| `build/smartev_tui` | `make tui`, `./run.sh --tui` | dashboard |
| `build/sanitize/` | `make sanitize` | sanitizer build |
| `build/coverage/` | `make coverage` | coverage build, `*.gcda`, `*.gcno`, `*.gcov` |
| `logs/run.log` | `./run.sh` (every mode) | log of the latest run |
| `gps.csv` | `./run.sh` (every mode) | position every 5 s: `time,row,column,latitude,longitude` |
| `telemetry.csv` | `./run.sh` and `./run.sh --tui` | one row per second, 40 columns |
| `data/telemetry.csv` | `./run.sh --csv`, `--web`, `--tui --csv` | same format (folder not in Git) |
| `logs/run_<time>.log`, `logs/gps_<time>.csv`, `logs/telemetry_<time>.csv` | `./run.sh` | the previous run's files (not in Git) |
| `data/telemetry_<time>.csv` | `./run.sh --csv` | the previous CSV export |
| `report/*.md` | (written by hand) | technical report, audit fixes, interface architecture, learning guide, this guide |

`logs/run.log`, `gps.csv`, `telemetry.csv` and the example logs are part of the
repository as sample output. A new run replaces them (after saving the
previous ones), so `git status` shows them as modified after a run; use
`git checkout -- logs/run.log gps.csv telemetry.csv` to restore the committed
samples if you want.

The test scripts write only to a temporary folder (`mktemp -d`) that is
deleted when they end.

---

## 8. Cleaning and rebuilding

```sh
make clean            # removes build/ and ./smartev (also the dashboard and test builds)
make                  # rebuild the simulation
make test             # rebuild and run the tests
```

`make clean` does **not** delete run results: `logs/`, `data/`, `gps.csv` and
`telemetry.csv` stay. To delete the archived runs and exports as well:

```sh
rm -f logs/run_*.log logs/gps_*.csv logs/telemetry_*.csv
rm -rf data
```

These are the files Git ignores. The example logs and the committed sample
files are not touched by these commands.

A completely fresh copy, as a new user would get it:

```sh
git clone <repository> SmartEV-fresh && cd SmartEV-fresh
make && make test
```

---

## 9. Common errors and their solutions

| Message or symptom | Cause | Solution |
|---|---|---|
| `make: gcc: No such file or directory` | compiler not installed | `sudo apt install build-essential` |
| `error: ... [-Werror=...]` while building | a warning is treated as an error | fix the warning in the source; the code as committed builds without warnings |
| `The terminal dashboard needs the ncurses development files.` | `libncurses-dev` missing | `sudo apt install libncurses-dev` (Fedora: `sudo dnf install ncurses-devel`), or use the other modes |
| `run.sh: --tui needs an interactive terminal` | output redirected, or run from an IDE output panel | run `./run.sh --tui` in a real terminal window |
| `Terminal too small: 70x20, need 80x24` | window too small | enlarge the window; the dashboard redraws immediately |
| `run.sh: unknown option '--gui'` | misspelt option | `./run.sh --help` |
| `run.sh: -t cannot be used with --tui, --csv or --web` | two telemetry destinations | drop `-t`, or drop the mode |
| `Initial SOC must be a whole number, 0..100` | SOC like `abc`, `150` or `21.5` | use a whole number 0..100 |
| `./smartev: invalid option -- 'x'` | option that does not exist | see the `Usage:` line printed with it |
| `nope.conf: No such file or directory` | wrong scenario path | paths are relative to the project folder, e.g. `tests/scenarios/combined.conf` |
| `FILE:2: invalid line: at 5 coolant 80 extra` | mistake in a scenario file | fix that line; check with `./smartev -n -c FILE` |
| `V2V port 5005 is in use, choosing a free one` | another program (or run) uses UDP 5005 | nothing to do: the run continues on a free port with the same results |
| `/no/such/dir.csv: No such file or directory` and exit code 1 | `-t` or `-g` points to a folder that does not exist | create the folder or choose another path |
| `Controller : FAILED` with `FAIL-SAFE: no sensor data` | the sensor process ended or stopped answering | expected for `ipc_exit.conf` and `ipc_hang.conf`; otherwise see the lines before it in `logs/run.log` |
| `--web` does not open a browser | no desktop session or no `xdg-open` | open the printed path of `ui/web/index.html` yourself |
| Web page: `This does not look like a SmartEV telemetry file` | another file was chosen (`gps.csv`, the log) | choose `data/telemetry.csv` (or a `telemetry*.csv`) |
| Web page: `Line N: ...` | the CSV was edited or cut off | create it again with `./run.sh --csv` |
| Web page: `no timed lines like "[t=005] [TAG] text"` | the wrong file was chosen as the run log | choose `logs/run.log` |
| `make test` reports `FAIL` in an IPC timing check on a very busy computer | the late/hanging-process tests use real time limits | close other heavy programs and run `make test` again |
| `make coverage` prints `Cannot open source file src/....c` | gcov runs inside `build/coverage/` and cannot find the sources to copy into the `.gcov` files | harmless: the coverage percentages printed below it are correct |
| `git status` shows `logs/run.log`, `gps.csv`, `telemetry.csv` modified | a run replaced the committed sample files | expected; restore with `git checkout -- <file>` if wanted |

---

## 10. First run: recommended sequence

```sh
# 1. Tools (once)
sudo apt install build-essential            # gcc, make
sudo apt install libncurses-dev             # optional, for the dashboard

# 2. Build from a clean state
make clean
make                                        # no warnings expected

# 3. Check that everything works
make test                                   # 5 x "N checks, 0 failed"

# 4. Watch the seven missions
./run.sh                                    # terminal output; log in logs/run.log
./run.sh --tui                              # same run in the dashboard (optional)

# 5. Low battery and a combined scenario
./run.sh 21
./run.sh -c tests/scenarios/combined.conf

# 6. Telemetry and the web replay
./run.sh --web                              # then choose data/telemetry.csv
                                            # and logs/run.log in the page

# 7. Deeper checks (optional)
make sanitize                               # memory and undefined-behaviour checks
make coverage                               # line coverage per source file
```

After step 3 you know the build and all 313 checks are fine; steps 4 to 6 show
the behaviour that the tests check.
