# SmartEV: The 70-Second Drive
## Technical Report

## 1. Problem statement

An electric vehicle prototype must complete a simulated 70-second city drive.
On the way it meets a road obstacle, a closed road, a warning from another
vehicle, an overheating battery and a malicious attack on its network. The
vehicle controller must be written in C on Linux and must react correctly to
each event, also when events overlap.

## 2. Objectives

- Run sensor simulation and vehicle control as two separate processes.
- Validate every network frame before it can influence the vehicle.
- Control speed with a PID controller and track battery charge.
- Detect obstacles, plan routes and react to V2V warnings.
- Resolve conflicting requests with one fixed priority order.
- Detect failed sensors, forged messages and a hanging process, and react safely.
- Produce the same result on every run, and prove the behaviour with tests.

## 3. System architecture

```
   CHILD PROCESS                                  PARENT PROCESS
   sensor simulator                               vehicle controller
 +-----------------------+   pipe 1: frames     +-------------------------+
 | scenario timeline     | -------------------> | receive, validate       |
 | vehicle physics       |                      | battery, V2V, thermal   |
 | sensors               |   pipe 2: PWM, brake | obstacle, diagnostics   |
 | attacker              | <------------------- | safety arbitration      |
 | other vehicle         |                      | PID, navigation         |
 +-----------+-----------+                      +------------+------------+
             |          UDP datagram, 127.0.0.1              ^
             +-----------------------------------------------+
```

The child represents everything outside the controller. It calculates the real
speed from the motor and brake commands, so the loop is closed: the controller
only knows the speed through the sensor frames it accepts.

## 4. Software architecture

`main.c` creates the processes. `controller.c` contains the scheduled tasks and
the complete controller state in one `Controller` structure, which is passed to
each task by pointer. The calculations are in small modules (`pid`, `battery`,
`obstacle`, `thermal`, `navigation`, `safety`, `health`, `auth`) that perform no
communication, so each can be tested alone.

The timeline is data, not code: `config/scenario.conf` lists what happens at
which second. This allowed us to test other combinations of events with the same
program.

## 5. Process communication

`pipe()` is called twice before `fork()`, because a pipe carries data in one
direction only. Each process closes the ends it does not use. The processes run
in lockstep:

1. The child sends all frames of tick *t*, then a tick marker (ID 0x010).
2. The parent reads up to the marker and runs its tasks.
3. The parent sends the motor and brake command (ID 0x200).
4. The child calculates the speed for tick *t + 1*.

The processes need no `sleep()` to stay in step, and the result does not depend
on process timing.

**A process that stops.** Waiting is limited by `poll()`. After 500 ms without
data the controller logs the delay and tries again. After three attempts, or
when the pipe is closed, it enters the fail-safe state: PWM 0, full brake,
STOPPED. It then ends with an error code. A child that does not end within 2 s is
terminated, so no process is left behind.

`ipc.c` handles partial transfers and interrupted system calls. `SIGPIPE` is
ignored, so a write to a dead process returns an error that can be handled. The
parent collects the child's exit status with `waitpid()`.

## 6. CAN frame structure

| Field | Type | Meaning |
|---|---|---|
| `id` | `uint16_t` | Message type |
| `length` | `uint8_t` | Number of data bytes used, 0 to 8 |
| `data[8]` | `uint8_t` | Payload |
| `checksum` | `uint8_t` | XOR checksum |

Every message uses its data bytes in the same way:

| Payload | Tick | Sequence | Tag |
|---|---|---|---|
| 1 or 2 bytes | 1 byte | 1 byte | 4 bytes |

- The **tick** shows when the message was sent. A recorded message is too old.
- The **sequence** counts messages of one ID within a tick, so a copy is noticed.
- The **tag** is calculated with SipHash-2-4 from ID, payload, tick, sequence and
  a secret key. Without the key it cannot be calculated.

The tag is cut to 32 bits because only eight data bytes exist. The keys are
constants in the source code, which is acceptable only in a simulation.

| ID | Content | Payload |
|---|---|---|
| 0x100 | Speed, km/h | 1 |
| 0x101 | Initial battery charge, % | 1 |
| 0x102 / 0x103 | Battery / coolant temperature, °C | 1 |
| 0x110 / 0x111 | Driver speed request / music | 1 |
| 0x120 / 0x121 | LiDAR / camera distance, cm | 2 |
| 0x122 | Closing speed, cm/s | 2 |
| 0x160 | Closed road: row, column | 2 |
| 0x7DF | Diagnostic request: mode, PID | 2 |
| 0x010 | End-of-tick marker: tick, number of UDP packets sent | 2 |
| 0x200 | Command to the car: PWM, brake | 2 |
| 0x7E8 | Diagnostic response (logged) | 1 to 8 |

The assignment fixes only 0x160 and 0x666. We chose the other IDs; 0x7DF and
0x7E8 are the IDs used by real OBD-II on CAN.

## 7. CAN checksum algorithm

`checksum = ID high byte ^ ID low byte ^ length ^ data[0] ^ ... ^ data[n-1]`

Example with one data byte, 60: `0x01 ^ 0x00 ^ 0x01 ^ 0x3C = 0x3C`.

The length is checked before the checksum is calculated. Otherwise a frame that
claims 200 data bytes would make the program read beyond the array.

## 8. Function-pointer dispatch table

Each row of the table in `can.c` holds an ID, the payload length, the number of
messages allowed per tick and a pointer to the handler. `can_dispatch_frame()`
calls the handler only after `can_check_frame()` has accepted the frame. The
table is also the list of permitted IDs.

Order of the checks: length limit, checksum, known ID, expected length, tag,
tick, duplicate. The handler then checks the value, for example at most 120 km/h
for a driver request, and changes nothing if it is out of range.

## 9. PID controller

`u = Kp*e + Ki*sum(e*dt) - Kd*(change of speed)/dt`, limited to 0–100 %.

- Gains: Kp = 4.0, Ki = 0.8, Kd = 0.5, chosen by comparing five sets.
- The derivative uses the speed instead of the error, so a new target does not
  cause a spike.
- The integral stops growing while the output is saturated (anti-windup).

PWM can only drive the motor, so the brake is a separate command: 30 km/h per
second for an emergency stop, and up to 15 km/h per second when the car is more
than 3 km/h above its target.

Physics in the simulator: `acceleration = 12 * PWM/100 - 0.06 * speed - brake`,
in km/h per second.

Result: 41 km/h at t = 10 s and 90 km/h at t = 20 s. The warning is shown above
80 km/h.

## 10. Coulomb counting

`100 A * 10 s / 3600 = 0.2778 Ah`, and `0.2778 / 50 Ah = 0.5556 %` per tick.

Two clocks are kept apart: `TICK_SECONDS` is 1 for vehicle motion and
`BATTERY_SECONDS_PER_TICK` is 10 for charge. Current is drawn in ticks in which
the motor is driven (PWM above 0). Regenerative braking adds 0.02 % per km/h of
speed lost while braking, and the total is capped at 100 %.

Check of the default run: 48 driving ticks use 26.67 %, braking returns 4.30 %,
and `80 - 26.67 + 4.30 = 57.63 %`, which is the reported final value.

Below 20 % the speed is limited to 30 km/h. The limit is released at 25 %, since
regeneration would otherwise move the charge back and forth across 20 % and
switch the limit on and off.

**Starting at 21 %:** the charge falls to 19.89 % at t = 2 s and the limit
activates. The battery is empty at t = 51 s. This follows from the given
values: 21 % lasts for about 38 driving ticks. The controller then stops the car
and keeps it stopped. The brakes do not need the drive battery.

## 11. Inverse-variance sensor fusion

`d = (18.0/0.04 + 19.0/0.16) / (1/0.04 + 1/0.16) = 568.75 / 31.25 = 18.2 m`

The LiDAR has a quarter of the camera's variance, so it gets four times the
weight.

## 12. TTC calculation

`TTC = distance / closing speed = 18.2 / 10 = 1.82 s`. This is below 2 s, so the
car brakes. If the closing speed is zero, TTC is infinite.

If one distance sensor is lost, the other one is used alone. If the closing speed
is lost, the car assumes a standing obstacle: closing speed equal to its own
speed, but at least 10 m/s. If both distances are lost, it brakes.

## 13. A* route planning

A* expands the open cell with the lowest `f = g + h`, where `g` is the number of
moves so far and `h` is the Manhattan distance to the goal. Each cell stores its
open and closed status, `g`, `h` and its parent; the path is rebuilt by following
parents back from the goal.

- Initial route: 14 moves, along row 0 and down column 7.
- At t = 25 s cell (4,7) closes while the car is at (0,4). With that cell closed
  the right side of the map is cut off, so the new route turns back and uses
  row 6. It has 18 moves.

There are 16 different initial routes with 14 moves. Our tie-breaking selects the
one along row 0 and column 7, which is affected by the closure.

Several closures in one second are first all marked, and the route is then
planned once.

The car enters the next cell after five seconds of driving. `gps.csv` contains
one row every five seconds, 15 rows in total.

## 14. UDP V2V communication

The parent binds a non-blocking UDP socket to 127.0.0.1 before `fork()`. The
child opens its own socket and sends real datagrams:

`[sender 2][sequence 2][tick 1][tag 4][text]`

A packet is accepted only if the tag is correct, the sender is known, it is at
most one second old, its sequence number is new and the text is exactly `BRAKE`.
At t = 34 s the packet `SPEEDUP` is dropped; at t = 35 s `BRAKE` limits the speed
to 20 km/h for five seconds.

UDP and the pipe are independent, so their order is not guaranteed. The tick
marker therefore contains the number of packets sent, and the controller waits
up to 200 ms for them. This keeps the simulation repeatable; a real car has no
such information.

## 15. Thermal management

The fan switches on at 90 °C and off at 80 °C. In between it keeps its state. The
scenario includes 85 °C both while heating and while cooling to show this. A
battery temperature above 60 °C stores fault P0A7E.

## 16. OBD-II diagnostics

| Request | Response at t = 60 s |
|---|---|
| Mode 01, PID 0x0D | Speed 0 km/h: `41 0D 00` |
| Mode 01, PID 0x05 | Coolant 78 °C: `41 05 76` (value + 40) |
| Mode 01, PID 0x5B | Charge 60.4 %: `41 5B 9A` (value × 255 / 100) |
| Mode 03 | P0A7E: `43 01 0A 7E` |

Mode 04 clears fault codes. At t = 62 s it is refused (`7F 04 22`) because the
battery is at 65 °C. At t = 65 s the battery is at 40 °C and it is accepted.

## 17. Linked-list fault codes

Each `DtcNode` holds a code, the time of detection and a pointer to the next
node. A code is stored once. The stop itself depends on a separate flag,
`battery_fault`, because storing a node can fail when no memory is left. The flag
is cleared only by a successful mode 04 request, so cooling down alone does not
restart the vehicle.

## 18. Network attack detection

| Time | Attack | Defence |
|---|---|---|
| 15 s | ID 0x666 | Not in the handler table |
| 15 s | Speed frame with 2 bytes | Length differs from the table |
| 16 s | 8 speed frames in one tick | More than 5 of one ID |
| 17 s | Driver request 120 km/h, bad checksum | Checksum mismatch |

All frames of a tick are counted before the first handler runs. During a flood
every frame with that ID is dropped, including the genuine one. The controller
uses the predicted speed for that second. In the default run exactly 11 frames
are rejected. The security warning stays visible for 10 s.

Further attacks are tested in `tests/scenarios/spoofing.conf`:

| Attack | Defence |
|---|---|
| Correct checksum, but forged | Tag |
| Recorded in the previous second | Tick |
| Copy from the same second | Sequence number and one reading per tick |
| Genuine, but impossible value | Range check in the handler |

### Original enhancement 1: plausibility checks

A genuine sensor can also be wrong, so we check whether values make sense:

- **Speed:** the last motor and brake command tells which speed to expect. A
  reading that differs by more than 10 km/h is rejected. The limit is fixed. An
  earlier version allowed a larger difference after each rejected reading, and a
  repeated false value of 200 km/h was believed at the fourth attempt.
- **Distance:** if LiDAR and camera differ by more than 5 m, the nearer value is
  used. With 18 m and 200 m, the fused value would be 54.4 m and the car would
  not brake.

Demonstration: `./run.sh -c tests/scenarios/plausibility.conf`

### Original enhancement 2: health monitoring

`health.c` gives each of the six sensors a state:

| State | Meaning | Value used |
|---|---|---|
| NORMAL | Valid reading in this tick | The reading |
| DEGRADED | Missing for a short time | The last reading; for speed, the prediction |
| FAULT | Missing for too long, or never received | None: the safety function reacts |

| Sensor | Permitted gap | Reaction to FAULT |
|---|---|---|
| Speed | 2 s | STOPPED |
| LiDAR, camera or closing speed | 1 s | At most 50 km/h; BRAKE if both distances are lost |
| Battery temperature | 3 s | STOPPED, clearing of fault codes refused |
| Coolant temperature | 3 s | Fan on |

A fault ends after three valid readings in a row. The dashboard shows the health
of sensors, battery and network.

### Original enhancement 3: telemetry

`telemetry.csv` contains one row per second with state, reason, speed, PWM,
brake, charge, temperatures, position, warnings and the state of each sensor. It
can be opened in a spreadsheet, and the fault tests read it.

The row is built as one `TelemetrySnapshot` and written by `src/telemetry.c`.
Later columns add the media state, active safety priority, driver request,
obstacle distance and time to collision, V2V state, CAN counters, fault codes
and route. The same file feeds the ncurses dashboard (`./run.sh --tui`) and the
web replay (`./run.sh --web`); see `UI_ARCHITECTURE.md`.

## 19. Cooperative scheduler

A table lists each task with its period and function pointer. In every tick, the
tasks that are due run one after another, each to completion:

receive, CAN, health, battery, V2V, thermal, obstacle, diagnostics, safety, speed
control, navigation, dashboard (every 5 s), GPS (every 5 s), telemetry, actuate.

Inputs come first, then the decision, then the outputs, so the decision always
uses data from the current tick.

## 20. Safety arbitration

`safety_arbitrate()` is the only function that resolves conflicts.

| Priority | Request | State | Target speed |
|---|---|---|---|
| 1 | Battery fault | STOPPED | 0 |
| 2 | Obstacle | BRAKE | 0 |
| 3 | V2V warning | SLOW | 20 |
| 4 | Low battery | SLOW | 30 |
| 5 | Driver | CRUISE | As requested |

The assignment does not say how to handle an empty battery or a failed sensor. We
kept the five levels and placed each new reason in the level of the danger it may
hide:

| Level | Additional reasons | State | Target speed |
|---|---|---|---|
| 1 | Speed sensor lost, battery temperature unknown, battery empty | STOPPED | 0 |
| 2 | Both distance sensors lost | BRAKE | 0 |
| 4 | One distance sensor or the closing speed lost | SLOW | 50 |

All reasons are rows of one table in `safety.c`, from most to least important.

Each change of control is logged with trigger, value, threshold, priority and
the requests that were overridden.

`STOPPED` is the commanded state. At t = 55 s the car is still moving at 90 km/h
and reaches 0 at t = 58 s.

## 21. Testing methodology

- **CAN and module tests** (`can_test.c`, `modules_test.c`): calculations, limits
  and every reason in the safety table. The message tag is compared with a
  published SipHash test value.
- **Full-program tests** (`integration_test.sh`): run the real program and check
  its log, dashboard and `gps.csv` at specific times.
- **Fault injection** (`fault_test.sh`): sensors fail, messages are forged,
  memory allocation fails, the sensor process hangs or ends. The test reads
  `telemetry.csv` to check the reaction in each second.
- **Repeatability**: eight different drives, 30 runs each. The output was
  identical apart from process IDs and the UDP port. `make test` repeats this with
  two runs.
- **Sanitizers**: all tests repeated with AddressSanitizer and UBSan.
- **Coverage**: `make coverage` measures which lines the tests execute.
- **Reversed fixes** (by a temporary script): 17 known problems were put back one
  at a time, and the tests found each of them.
- **Process failure** (manual): each process was killed during a run.

All code compiles with `-Wall -Wextra -Werror -std=c11`.

## 22. Test results

| Suite | Checks | Failed |
|---|---|---|
| CAN | 23 | 0 |
| Modules | 90 | 0 |
| Full program | 74 | 0 |
| Fault injection | 84 | 0 |
| **Total** | **271** | **0** |

The sanitizer run passed the same 271 checks with no error reports. All tests
together execute 1550 of 1623 lines, or 95.5 %. The rest is mainly the handling of
failed system calls such as `fork()` and `socket()`. After the child was killed
the parent entered the fail-safe state and returned an error code; after the
parent was killed the child ended by itself. The full output is in
`logs/test_results.txt`.

The findings that led to the fault tests are described in `audit_fixes.md`.

### Requirement, function and test result

| Mission | Requirement | Function | Verified by | Result |
|---|---|---|---|---|
| 1 | Two processes, pipes | `main`, `ipc_read_frame` | Program ended normally | PASS |
| 1 | CRUISE, music | `task_safety` | M1 CRUISE, M1 music playing | PASS |
| 1 | Dashboard every 5 s | `task_dashboard` | M1 dashboard every 5 s | PASS |
| 2 | PID, PWM 0–100 % | `pid_update` | PID tests, M2 about 90 km/h | PASS |
| 2 | Warning above 80 km/h | `task_health` | M2 overspeed warning | PASS |
| 2 | Coulomb counting | `battery_update` | 0.556 % per tick | PASS |
| 2 | 30 km/h below 20 % | `safety_arbitrate` | 21 % SOC tests | PASS |
| 3 | Sensor fusion | `fuse_distance` | 18.2 m | PASS |
| 3 | TTC and braking | `obstacle_assess` | 1.82 s, M3 BRAKE | PASS |
| 3 | Music muted | `task_safety` | M3 music muted | PASS |
| 3 | Regeneration, 100 % cap | `battery_update` | Battery tests | PASS |
| 4 | A*, replanning | `astar_find_path`, `nav_block_cell`, `nav_replan` | Navigation tests, M4 | PASS |
| 4 | GPS log | `task_gps` | M4 gps.csv tests | PASS |
| 5 | UDP warning, 20 km/h for 5 s | `v2v_receive`, `task_v2v` | V2V tests, M5 | PASS |
| 5 | Drop other packets | `v2v_check_packet` | M5 other packet dropped | PASS |
| 6 | Fan hysteresis | `thermal_fan_update` | Fan tests, M6 switched twice | PASS |
| 6 | Stop, P0A7E, linked list | `task_thermal`, `dtc_add` | M6 STOPPED, M6 P0A7E | PASS |
| 6 | OBD readings | `diagnostics_handle` | M6 OBD tests | PASS |
| 6 | Conditional clearing, resume | `diagnostics_try_clear` | M6 refused, M6 resumes | PASS |
| 7 | Unknown ID, length, checksum | `can_check_frame` | CAN tests, M7 | PASS |
| 7 | Flood detection | `security_process_batch` | Flood tests, M7 flood | PASS |
| All | Priority order | `safety_arbitrate` | Arbitration, combined events | PASS |
| Extra | Forged and repeated messages | `can_check_frame`, `v2v_check_packet` | H4, M3 | PASS |
| Extra | Missing sensors | `health_update`, `task_health` | H3 | PASS |
| Extra | False speed | `update_speed` | H2 | PASS |
| Extra | Late or hanging process | `read_frame`, `enter_failsafe` | M1 | PASS |

## 23. Limitations

- **The destination is not reached within 70 seconds.** The shortest route needs
  14 moves of 5 s, which is exactly 70 s without any stop. With the required
  stops and the detour the car ends at (2,0), 12 moves from the goal. A module
  test confirms that following the new route does reach (7,7).
- The obstacle readings stay constant from 20 s to 30 s, as specified, although a
  stationary car would no longer approach the obstacle.
- Speed on the map is fixed at one cell per 5 s, whatever the speed in km/h.
- The current is always 100 A while driving, as specified. A real motor draws
  more when accelerating.
- **Message authentication is a demonstration.** The keys are in the source code,
  both processes share them, and the tag has only 32 bits. It is not AUTOSAR
  SecOC.
- A flood also removes the genuine frames with that ID. An attacker can stop the
  car this way, but cannot control it with false values.
- The speed prediction uses the same model as the simulator. A real car would
  need a larger tolerance. False values within 10 km/h are accepted.
- The physics model is simplified, without slopes, tyre grip or vehicle mass.
- Time is simulated. The program is not a real-time system.
- The project does not follow ISO 26262 and uses no real CAN bus.

## 24. Future improvements

- Separate keys for each control unit, stored in protected hardware.
- Current that depends on motor load.
- A Kalman filter that tracks the obstacle over time.
- Reducing power gradually before the battery is too hot.
- Connecting to Linux SocketCAN.
