# Audit findings, fixes and tests

In December 2026 we audited the first complete version of SmartEV. All 136
checks of that version passed, but experiments still found 16 problems. This
document lists each problem, what we changed, and the test that now proves it.
The checkpoint before the changes is the local Git tag `pre-audit-fixes`.

Severity is judged as if the code controlled a real car: **H** high, **M**
medium, **L** low.

## Overview

| ID | Problem | Fix | Proved by |
|---|---|---|---|
| H1 | The stop after overheating depended on a successful `malloc` | Separate `battery_fault` flag; the stored code is only documentation | `fault_test.sh` H1, with a build in which `malloc` fails |
| H2 | A false speed was believed if it was repeated long enough | Fixed limit of ±10 km/h around a predicted speed | `fault_test.sh` H2 |
| H3 | A sensor that stopped sending was not noticed | `health.c`: NORMAL, DEGRADED, FAULT for each sensor, with a safe reaction | `modules_test.c` health tests; `fault_test.sh` H3 |
| H4 | False but well-formed messages were believed | Tag, tick and sequence number in every message; one reading per sensor and tick | `can_test.c`; `fault_test.sh` H4 |
| M1 | A hanging process blocked the program forever | `poll()` with a time limit, three attempts, then fail-safe | `fault_test.sh` M1 |
| M2 | Only the last of several road closures in one second was used | Queue of closures, then one new plan | `can_test.c`; `fault_test.sh` M2 |
| M3 | Any program could send a V2V warning | Sender, sequence number, tick and tag in each packet | `modules_test.c` V2V tests; `fault_test.sh` M3 |
| M4 | The controller accepted a driver request of 255 km/h | Range check in every CAN handler; at most 120 km/h | `can_test.c`; `fault_test.sh` H4 |
| M5 | With an empty battery and a V2V warning the car coasted | An empty battery has the highest priority level and the car brakes | `modules_test.c`; `fault_test.sh` M5 |
| L1 | Coolant above 215 °C overflowed the OBD byte | `to_byte()` limits the value | `modules_test.c`; sanitizer option `float-cast-overflow` |
| L2 | `run.sh abc` archived the last good log, then failed | Arguments are checked first (`smartev -n`) | `fault_test.sh` L2 |
| L3 | Mistakes in scenario files were ignored | Strict reader: every word is checked | `fault_test.sh` L3, 14 wrong lines |
| L4 | The security warning was visible for one second only | It stays for 10 s after the last incident | `integration_test.sh` M7 |
| L5 | The order of UDP and pipe data was an assumption | The child announces how many packets it sent; the parent waits for them | `modules_test.c`, with a packet that arrives 50 ms late |
| L6 | Unused `#include <string.h>` | Removed | Compiles without it |
| L7 | The report said that two shortest routes exist | Corrected: there are 16 | Counted by a separate program during the audit |

## Design decisions

The assignment does not cover these cases. We chose the reaction that is safest
in this simulation.

**Where do sensor faults belong in the five priorities?** The assignment's order
is unchanged. New reasons are placed in the level of the danger they may hide:

| Level | New reasons | Reaction |
|---|---|---|
| 1 | Speed sensor lost, battery temperature unknown, battery empty | STOPPED |
| 2 | LiDAR and camera both lost | BRAKE |
| 4 | One of LiDAR, camera or closing speed lost | SLOW, at most 50 km/h |

A lost coolant sensor does not limit the car. The fan is switched on, because
too much cooling is harmless.

**How long may a sensor be silent?** Speed 2 s, distances and closing speed 1 s,
temperatures 3 s. During this time the last value is used; for the speed, a
predicted value is used. After a fault, three valid readings in a row are
required. Otherwise a loose contact would start and stop the car continuously.

**Why is the tag inside the data bytes?** The assignment defines the frame with
ID, length, eight data bytes and XOR checksum. We kept it and divided the data
into `[payload 1-2][tick][sequence][tag 4]`. The frame still has 12 bytes.

**Why is an unprotected `BRAKE` packet dropped?** The mission asks the car to
react to `BRAKE`. The text is unchanged, but it now travels in a protected
packet. A packet with only the five letters could come from anyone.

**What happened to the original plausibility scenario?** It used to send forged
speed frames. Authentication now stops those earlier, so the scenario uses a
faulty but genuine sensor (`faulty_speed`). Forged frames are tested in
`spoofing.conf`.

**What does fail-safe mean here?** If the sensor process does not answer, the
controller is blind. It sets PWM 0, full brake and STOPPED, sends this command
if the pipe is still open, ends the drive and returns an error code.

## New tests

| Scenario | Fault | Expected behaviour |
|---|---|---|
| `overheat` | Fault code cannot be stored | STOPPED anyway; continues after clearing |
| `speed_false` | Speed sensor reports 200 km/h for 8 s | Never believed; STOPPED after the third reading |
| `speed_lost` | No speed for 6 s | Predicted for 2 s, then STOPPED; continues after 3 readings |
| `speed_flood` | Speed ID flooded for several seconds | STOPPED, the same as a lost sensor |
| `range_lost` | LiDAR lost, then also the camera | 50 km/h, then BRAKE; an obstacle is still found with one sensor |
| `closing_lost` | No closing speed while an obstacle appears | Assumes a standing obstacle and brakes |
| `temperature_lost` | No temperatures | Battery: STOPPED, clearing refused. Coolant: fan on |
| `spoofing` | Forged, recorded, repeated and impossible values | Each is rejected with its own reason |
| `v2v_attacks` | Wrong tag, unknown sender, recorded packet | Only the genuine warning counts |
| `closures` | Three closures in one second, one outside the map | Both valid ones are used, planned once |
| `empty_battery` | Battery empties during a V2V warning | STOPPED with brakes |
| `ipc_late` | Sensor process answers 400 ms late | The drive continues |
| `ipc_hang`, `ipc_exit` | Sensor process hangs or ends | Fail-safe, error code, no process left behind |

### Do the tests really find the problems?

For H1 to H4, M1 to M5 and L1 to L5 we put the problem back into a copy of the
program and ran all tests. In every one of the 17 cases (some findings have
several parts) at least one check failed. L6 and L7 are not behaviour and have
no such test.

## Remaining limitations

- The keys are constants in the source code, and simulator and controller share
  them. This demonstrates the principle of authentication. It is not AUTOSAR
  SecOC and not suitable for production.
- A flood still removes the genuine frames with the same ID. An attacker can
  therefore stop the car, but cannot make it drive with false values.
- The speed prediction uses the same car model as the simulator. In a real car
  the model would be less exact and the tolerance would have to be larger.
- A false value that stays within 10 km/h of the prediction is accepted.
- The number of UDP packets in the tick marker exists only to keep the
  simulation repeatable. A real car does not have this information.
- The time limits guard against a hanging process. They do not make the program
  a real-time system.
