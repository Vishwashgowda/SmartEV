# SmartEV: The 70-Second Drive

A simulated electric vehicle controller in C11 for Linux. Two processes
communicate over pipes using CAN-style frames and complete a 70-second test
drive with an obstacle, a closed road, a V2V warning, an overheating battery and
a network attack. One tick is one second of vehicle time; the whole drive takes
a fraction of a second to simulate.

## Build and run

Requires `gcc` and `make`. There are no other dependencies.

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
| `tests/` | Unit tests, full-program tests, fault injection, 16 scenarios |
| `logs/` | Example logs and test results |
| `report/` | Technical report, audit fixes, student learning guide |
