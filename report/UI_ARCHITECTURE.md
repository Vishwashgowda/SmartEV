# SmartEV interface architecture

This note explains how the three ways of watching a run (the original
terminal output, the ncurses dashboard and the web replay) are built on one
simulation, and why the interfaces cannot affect it.

## 1. Why the interfaces are separate

The simulation (`./smartev`) is the part that is assessed: timing, the five
safety priorities, CAN security and fault handling. An interface should never
be able to change those results, slow down a tick or make the build fail. So:

- The simulation program contains no interface code. It does not link
  ncurses, does not know whether anyone is watching, and behaves the same with
  every interface.
- Each interface is a separate program or page that only **reads** the
  simulation's output. There is no channel back: no socket, no pipe from the
  interface to the controller, no shared memory.
- The dashboard is built by its own Makefile target (`make tui`). Without the
  ncurses headers, `make`, `make test` and `./run.sh` still work.

```
                         ./smartev  (unchanged control loop, 15 tasks)
                              |
          task_telemetry: one TelemetrySnapshot per tick
                              |
                  telemetry_write_row()  (src/telemetry.c)
                              |
          +-------------------+---------------------+
          |                   |                     |
   telemetry.csv       data/telemetry.csv     pipe (fd 3)
   (./run.sh)          (./run.sh --csv/--web)   (./run.sh --tui)
          |                   |                     |
   spreadsheet,        ui/web/index.html      build/smartev_tui
   scripts, tests      (file chosen in the    (ncurses dashboard)
                        browser)
```

stdout and stderr (the log) take the same paths: `logs/run.log` in every mode,
and in `--tui` mode a second pipe feeds the dashboard's event log.

## 2. Telemetry flow

`include/telemetry.h` defines `TelemetrySnapshot`: one struct with every value
an interface shows. `task_telemetry` in `src/controller.c` fills it from the
controller's state at the end of each tick and passes it to
`telemetry_write_row()`. There is only one writer, so the terminal mode, the
CSV export and the dashboard always see the same numbers.

- **Stable columns.** The first 21 columns are byte-for-byte what earlier
  versions wrote; 19 columns were appended (media, priority, driver request,
  obstacle distance and TTC, V2V, CAN counters, fault codes, route). Readers
  look columns up by name, so more columns can be appended later.
- **No invented values.** A value the controller does not have (a temperature
  without a valid reading, the distance while both distance sensors are lost)
  is written as an empty field, not 0. An infinite TTC is written as `inf`.
- **Escaping.** Text fields are quoted only if they contain a comma, quote or
  line break, with quotes doubled (RFC 4180). `telemetry_split_line()` is the
  matching reader used by the dashboard.
- **Errors.** If the file cannot be opened or written, the run stops with the
  file name and the error, as before.
- **Streaming.** The row is flushed every tick so a reader on a pipe receives it
  at once. The dashboard reads the pipe continuously, even while paused, and
  the 70-second run is about 12 kB, well below a pipe's 64 kB buffer, so the
  controller does not wait for its reader.

The values come from state the controller already has. Adding the snapshot did
not change any calculation: the log, `gps.csv` and the original 21 telemetry
columns were compared before and after for five scenarios and are identical.

## 3. How each mode works

### Original terminal mode: `./run.sh`

Unchanged. `./smartev` prints its dashboard and log; `run.sh` saves them in
`logs/run.log` and keeps the previous run's files with a time stamp.

### Terminal dashboard: `./run.sh --tui`

`run.sh` builds `build/smartev_tui` and starts it. The dashboard:

1. creates two pipes and forks; the child becomes its own process group and
   runs `./smartev -t /dev/fd/3 <arguments>` with telemetry on fd 3 and
   stdout/stderr on the second pipe;
2. waits in `poll()` on the keyboard and both pipes with a timeout, so it uses
   no CPU while nothing happens (no busy loop);
3. stores every row and log line as it arrives, and shows them at the chosen
   replay speed. The simulation needs only a fraction of a second; showing it
   at 4 seconds of drive per real second makes it watchable. Pausing only stops
   the display, never the simulation, and it keeps reading the pipes;
4. redraws only when something changed (a new second, a key, a resize). ncurses
   sends only the changed characters to the terminal, so there is no flicker;
5. on `q`, `Ctrl+C` or `SIGTERM` restores the terminal and stops the whole
   process group, so no `smartev` process is left behind. It saves the log to
   `logs/run.log` and, with `--csv`, the telemetry to `data/telemetry.csv`.

If the simulation fails (for example a missing scenario file), the dashboard
shows "simulation FAILED" with the program's message and exits with code 1.

### CSV export and web replay: `./run.sh --csv`, `./run.sh --web`

`--csv` runs the terminal mode with `-t data/telemetry.csv`. An existing file
is renamed to `data/telemetry_<date>_<time>.csv` first, never overwritten.
`--web` does the same and then opens `ui/web/index.html` with `xdg-open` if
there is a graphical display; otherwise it prints the paths.

The page reads the CSV (and optionally `logs/run.log`) chosen in the browser's
file dialog with `FileReader`, checks it (required columns, field counts,
numbers, increasing time, closed quotes) and then replays it in the browser:
cards, canvas charts, a state timeline, a route map and the event log follow
the selected second. Playback uses one `setTimeout` per step, so nothing runs
while it is paused.

## 4. Why the web page does not control the simulation

- **Safety.** The controller's decisions must depend only on its sensors and
  rules. A control channel from a browser would be a new input the safety
  supervisor would have to authenticate and arbitrate, which is outside the
  project's scope.
- **Security.** Opening a port for a page would give every local program a
  way to send commands to the vehicle, the kind of attack surface the CAN
  authentication was added to reduce.
- **Reproducibility.** A run is defined by its scenario file and the initial
  charge. A replay of a CSV shows exactly what happened and can be repeated,
  shared and compared.
- **Simplicity.** The task excludes servers and frameworks. A page opened from
  disk cannot open files or connections by itself, so it is read-only by
  construction.

## 5. Resources

| | Simulation | Dashboard | Web page |
|---|---|---|---|
| Extra libraries | none | ncurses | none (browser only) |
| CPU while idle | not running | sleeps in `poll()` | none while paused |
| Memory | unchanged | fixed tables: up to 300 rows and 600 events | the CSV and log in the page |
| Processes | 2 (controller and sensors), as before | + 1 | none |
| Files written | as before; `data/` with `--csv` | `logs/run.log`, telemetry copy | none |

## 6. Limitations

- The dashboard shows a recording of a run that has already finished, paced
  for reading. It is not a real-time display.
- The dashboard needs `libncurses-dev` to build and a terminal of at least
  80 x 24.
- The browser cannot load `data/telemetry.csv` by itself: it has to be chosen
  in the file dialog each time the page is opened.
- The map shows the planned route and closed roads only when the run log is
  added; the city's buildings are not in the telemetry and are not drawn.
- Without the run log, the web event log is derived from changes in the
  telemetry, which gives less detail than the program's own messages.
