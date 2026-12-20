# Student Learning Guide

Read section 1, then follow one run (`./run.sh`) with section 2 beside it. Then
study the modules with the source file open. Each ends with viva questions.

## 1. The whole program in one minute

- `main()` reads the scenario, opens the UDP socket, makes two pipes and forks.
- The **child** is the world: it moves the car and sends sensor frames.
- The **parent** is the controller: it decides motor and brake.
- Each second: child sends frames → parent runs 15 tasks → parent sends the
  command → child calculates the new speed.

Path of one value, the speed:

```
vehicle_model_step() -> can_make_protected(0x100) -> pipe -> task_receive()
 -> security_process_batch() -> handle_speed() -> update_speed()
 -> task_safety() picks a target -> pid_update() -> task_actuate() -> pipe
```

## 2. Mission walkthrough (80 % start)

| Time | What happens | Where in the code |
|---|---|---|
| 0 | Driver asks for 40 km/h, music on, A* plans 14 moves, CRUISE | `task_safety`, `nav_init` |
| 10 | Driver asks for 90 km/h, PWM goes to 100 % | `pid_update` |
| 15 | ID 0x666 and a wrong length are rejected | `can_check_frame` |
| 15 | Speed is 82 km/h, OVERSPEED warning | `task_health` |
| 16 | 8 speed frames: flood, all dropped, predicted speed used | `security_process_batch`, `update_speed` |
| 17 | Forged 120 km/h request fails the checksum | `can_check_frame` |
| 20 | Fused 18.2 m, TTC 1.82 s: BRAKE, music muted | `obstacle_assess` |
| 21–23 | 90 → 0 km/h, +1.80 % charge | `battery_update` |
| 25 | (4,7) closed, new route of 18 moves from (0,4), still braking | `nav_block_cell`, `nav_replan` |
| 30 | Obstacle gone, CRUISE | `safety_arbitrate` |
| 34 | UDP packet `SPEEDUP` dropped | `v2v_check_packet` |
| 35–39 | UDP `BRAKE`: SLOW, 20 km/h | `task_v2v` |
| 45 | Coolant 95 °C, fan on | `thermal_fan_update` |
| 48 | Coolant 85 °C, fan **stays** on (hysteresis) | `thermal_fan_update` |
| 50 | Coolant 78 °C, fan off | `thermal_fan_update` |
| 55 | Battery 65 °C, P0A7E stored, STOPPED; speed is 0 at 58 | `task_thermal` |
| 60 | Scan tool reads speed, coolant, charge, P0A7E | `diagnostics_handle` |
| 62 | Clearing refused: still 65 °C | `diagnostics_try_clear` |
| 65 | 40 °C, code cleared, CRUISE again | `diagnostics_try_clear` |
| 70 | 53 km/h, 57.6 %, at (2,0) | `print_summary` |

With 21 %: the limit activates at t = 2 (19.89 %), and the battery is empty at
t = 51.

---

## 3. fork and pipe (`main.c`, `ipc.c`)

**Problem.** Sensors and controller must be separate programs that exchange data.

**Why in a car.** Sensors and control units are separate computers. One failing
must not silently corrupt the other.

**C concepts.** `fork`, `pipe`, `read`/`write`, file descriptors, `waitpid`,
signals.

**Key code.** `fork()` returns 0 in the child and the child's PID in the parent.
`ipc_read_frame()` loops until all 12 bytes have arrived. `poll()` limits the
waiting time.

**Connections.** The pipes carry `CanFrame` structures in both directions.

**Flow.** Pipes → fork → close unused ends → lockstep → close → `waitpid`.

**Output.** `Sensor process   : finished (child, PID 9872)`

**Viva**
- *Why two pipes?* A pipe goes one way. Commands need a second one.
- *Why close unused ends?* `read()` reports end-of-file only when every copy of
  the write end is closed. Otherwise the parent could wait forever.
- *What does `waitpid` do?* It collects the exit status. Without it the finished
  child would remain as a zombie until the parent exits.
- *Why `fflush(NULL)` before `fork()`?* The child copies the output buffer, so
  buffered text would be printed twice.
- *Why ignore SIGPIPE?* Writing to a closed pipe would kill the process. Ignoring
  it makes `write()` return an error that we handle.
- *Can it deadlock?* In normal operation they never wait for each other: the
  parent reads up to the tick marker before it writes, and the child sends the
  marker before it reads. But this alone does not help if one process hangs.
- *What if the child hangs?* `poll()` ends the waiting after 500 ms. After three
  attempts the parent enters the fail-safe state (motor off, full brake), ends,
  and terminates the child. Try `./smartev -c tests/scenarios/ipc_hang.conf`.
- *Do they share memory?* No. After `fork()` each has its own copy.

## 4. Fixed-width integers

**Problem.** `int` may differ in size between machines. A network message may not.

**Why in a car.** Units from different makers must agree on every byte.

**C concepts.** `uint8_t`, `uint16_t`, `uint32_t`, casts, `_Static_assert`.

**In our code.** `CanFrame` is 2 + 1 + 8 + 1 = 12 bytes, checked when compiling.
Distances are split into two bytes: `raw >> 8` and `raw & 0xFF`.

**Viva**
- *Why centimetres?* 18.20 m becomes the whole number 1820, which fits in 16 bits.
- *What is padding?* Unused bytes a compiler may insert for alignment. The
  assertion proves there are none here.
- *Which byte goes first?* The high byte (big-endian), for our two-byte values.
  Example: 1820 = 0x071C, sent as `07 1C`.

## 5. CAN frames and checksum (`can.c`)

**Problem.** Give every message the same form and detect damaged ones.

**Why in a car.** CAN connects most control units, and cables pick up noise.

**C concepts.** Structures, arrays, XOR, `const` pointers, enums.

**Key functions.** `can_make_frame` builds, `can_calculate_checksum` computes,
`can_make_protected` adds tick, sequence and tag, `can_check_frame` validates,
`can_dispatch_frame` validates and then calls the handler.

**Flow.** Length ≤ 8 → checksum → known ID → expected length → tag → tick →
duplicate → handler → value in range.

**Output.** `Frame REJECTED: INVALID CHECKSUM (ID 0x110, length 1, checksum 0x97)`

**Viva**
- *Calculate it for ID 0x100 with one data byte, 60.* `01 ^ 00 ^ 01 ^ 3C = 3C`.
  Our real speed frames have 7 data bytes; all of them are included.
- *Why check the length first?* A false length would make the checksum loop read
  past `data[8]`.
- *Weakness of XOR?* Two equal bit errors cancel out, and swapped bytes are not
  noticed. Real CAN uses a 15-bit CRC.
- *Is it like real CAN?* Simplified. Real frames also have arbitration and
  acknowledgement. In real CAN a lower ID wins the bus.

## 6. Function pointers

**Problem.** Select the right code for an ID without a long `if` chain.

**C concepts.** `typedef bool (*CanHandler)(const CanFrame *, SensorData_t *);`

**In our code.** `handlers[]` in `can.c` (one function per message) and `tasks[]`
in `controller.c` (one function per task).

**Viva**
- *What is stored?* The address of a function.
- *Advantage?* A new message needs one handler and one table row. The table is
  also the list of permitted IDs.
- *Why does the handler receive `SensorData_t *`?* So that it needs no global
  variable.
- *Why does it return `bool`?* To say that the value is impossible, such as a
  driver request of 200 km/h. It then changes nothing.

## 7. Bitwise operations (`vehicle.h`, `controller.c`)

**Problem.** Several warnings can be active at once.

| Operation | Code |
|---|---|
| Set | `warnings \|= flag` |
| Clear | `warnings &= ~flag` |
| Test | `warnings & flag` |

**Output.** `OVERSPEED OBSTACLE (0x005)`: bit 0 (1) + bit 2 (4) = 5.

**Viva**
- *Why not several `bool`s?* One 16-bit number holds all warnings and can be sent
  or compared at once.
- *Decode 0x061.* 0x40 + 0x20 + 0x01 = fault code, battery hot, overspeed.

## 8. Scheduler (`scheduler.c`)

**Problem.** Run many jobs at different rates in a fixed order.

**Why in a car.** Control units run periodic tasks, and timing must be predictable.

**C concepts.** Array of structures, function pointers, `void *` context.

**Flow.** For each tick, for each row: if `tick >= next_due`, set the next time
and run it.

**Viva**
- *What does cooperative mean?* A task runs until it returns. Nothing interrupts
  it, so tasks need no locks.
- *Disadvantage?* One slow task delays all the others.
- *Why does the order matter?* Safety must see this second's sensor values, and
  the command must be sent last.
- *Why `void *`?* The scheduler stays general and does not know `Controller`.
- *Why is it faster than real time?* Time is the tick counter, not a clock.

## 9. State machine and safety arbitration (`safety.c`)

**Problem.** Several functions want to control the speed at once.

**Why in a car.** Contradicting commands are dangerous. One place must decide.

**Order.** Battery fault > obstacle > V2V > low battery > driver. Lost sensors and
an empty battery are added to the level of the danger they may hide.

**Flow.** `task_safety` marks the active reasons in `SafetyRequests` →
`safety_arbitrate` goes through the table from top to bottom and takes the first
active one → changes are logged with their reason.

**Output.** `Priority: 2 (OBSTACLE)`, `Overridden: LOW BATTERY`

**Viva**
- *What makes it testable?* It is a pure function: only its inputs matter.
- *What if the battery overheats during braking?* STOPPED wins. See
  `tests/scenarios/combined.conf` at t = 9.
- *Difference between BRAKE and STOPPED?* Both ask for 0 km/h. BRAKE is temporary
  and ends when the obstacle clears. STOPPED after a battery fault lasts until the
  code is cleared.
- *Why is an empty battery in level 1?* A car without power cannot accelerate out
  of danger. Before our correction, a V2V warning could hide the empty battery and
  the car rolled on without brakes.
- *Why STOPPED at t = 55 with 90 km/h?* It is the commanded state. Physics needs
  three seconds to follow.

## 10. PID (`pid.c`)

**Problem.** Find the motor power that reaches and holds a speed.

- **P** reacts to the present error.
- **I** adds up past error and removes the remaining offset.
- **D** reacts to the rate of change and damps the response.

**Example.** Target 90, speed 41: error 49, so P alone is 196 %, limited to 100 %.

**Viva**
- *Why not only P?* Holding 90 km/h needs about 45 % PWM. With zero error P gives
  zero, so the car would settle below the target.
- *What is windup?* The integral grows while the output is already at its limit,
  which causes overshoot. We stop adding to it then.
- *What is PWM duty?* The share of time the motor is switched on.
- *Why separate brakes?* PWM cannot be negative.
- *How did you choose the gains?* We compared five sets in simulation and chose
  one that reaches 90 km/h in 10 s with about 1 km/h overshoot.

## 11. Coulomb counting (`battery.c`)

**Problem.** Charge cannot be measured directly, so count what flows in and out.

**Formula.** `100 A × 10 s / 3600 / 50 Ah × 100 = 0.5556 %` per driving tick.

**Output.** `Regenerative braking: -35 km/h gives +0.70 %, charge 69.59 %`

**Viva**
- *Why divide by 3600?* To turn ampere-seconds into ampere-hours.
- *Why 10 s when a tick is 1 s?* The assignment speeds up the battery so its
  effect is visible. Two separate constants keep the clocks apart.
- *When does 21 % become low?* After two ticks: 21 − 1.11 = 19.89 %.
- *Why release the limit at 25 %?* Regeneration could lift the charge slightly
  above 20 % and make the limit switch on and off.
- *Weakness of the method?* Errors in measured current add up over time.

## 12. Sensor fusion and TTC (`obstacle.c`)

**Problem.** Two sensors disagree slightly. Find the best estimate and the danger.

**Fusion.** Weights 1/0.04 = 25 and 1/0.16 = 6.25.
`(18 × 25 + 19 × 6.25) / 31.25 = 18.2 m`

**TTC.** `18.2 / 10 = 1.82 s`, below 2 s, so brake.

**Viva**
- *What is variance?* How much readings scatter. A small variance means a precise
  sensor.
- *Why not a plain average?* 18.5 m would trust the worse sensor equally.
- *Variance of the result?* 1/31.25 = 0.032, better than either sensor alone.
- *Closing speed zero?* TTC is infinite, and we avoid dividing by zero.
- *What if one sensor is blind?* Our plausibility check uses the nearer value when
  they differ by more than 5 m.
- *What if one sensor sends nothing?* After 1 s the other one is used alone and the
  speed is limited to 50 km/h. If both are lost, the car brakes.

## 13. A* (`navigation.c`)

**Problem.** Find the shortest route through blocked cells, and again when a road
closes.

**C concepts.** 2D arrays, structures, index calculation (`row * 8 + col`).

**Terms.** `g` = moves so far, `h` = Manhattan distance left, `f = g + h`.
Open = found but not expanded; closed = finished; parent = previous cell.

**Flow.** Take the open cell with the lowest f → goal? rebuild the path → else add
its neighbours → repeat. An empty open set means there is no route.

**Output.** `New route: 18 moves (0,4)(0,3)...`

**Viva**
- *Why Manhattan distance?* With four directions and cost 1 it never
  overestimates, so A* is guaranteed to find a shortest path.
- *Difference from Dijkstra?* Dijkstra is A* with h = 0. It explores more cells.
- *Why does the car turn back?* Closing (4,7) cuts off the right side. The only
  way left is through row 6.
- *Why replan from the current cell?* The car is no longer at the start.
- *Why is the goal not reached?* 14 moves × 5 s is already 70 s without stops.

## 14. UDP sockets (`v2v.c`)

**Problem.** Receive a warning from another vehicle.

**C concepts.** `socket`, `bind`, `sendto`, `recv`, `fcntl`, `htons`, `memcmp`.

**Flow.** Bind before fork → child sends → `v2v_receive` reads all packets →
`v2v_check_packet` checks tag, sender, age, sequence and text → a valid `BRAKE`
sets `v2v_until = tick + 5`.

**Output.** `Packet dropped: 16 bytes, not a BRAKE warning`

**Viva**
- *Why UDP and not TCP?* A warning must be quick and needs no connection. The cost
  is that packets may be lost.
- *What is 127.0.0.1?* The loopback address. Other computers cannot reach it.
- *What does `htons` do?* It converts a number to network byte order.
- *Why non-blocking?* The controller must continue when there is no packet.
- *Why not `strcmp`?* A packet has no terminating zero byte.
- *Can any program make our car brake?* No longer. The packet needs a tag that can
  only be calculated with the key. A recorded packet is too old.

## 15. Thermal control (`thermal.c`)

**Problem.** Cool when needed without switching the fan constantly.

**Rule.** ≥ 90 °C on, ≤ 80 °C off, in between unchanged.

**Viva**
- *What is hysteresis?* Different switch-on and switch-off points, so the output
  depends on the previous state.
- *What would happen with one limit at 90?* At 89.9 / 90.1 °C the fan would switch
  on and off continuously and wear out.

## 16. Linked list and OBD-II (`diagnostics.c`)

**Problem.** Remember an unknown number of faults and report them to a workshop.

**C concepts.** Self-referencing structure, `malloc`, `free`, pointers.

**Important.** The stop depends on the flag `battery_fault`, not on the list.
`malloc` can fail, and the car must stop anyway.

**Flow.** `dtc_add` inserts at the front; `dtc_contains` walks the list;
`dtc_clear_all` saves `next`, frees the node, and continues.

**Output.** `Fault code : P0A7E (stored at t=55 s)`

**Viva**
- *Why a list instead of an array?* It grows when needed and has no fixed limit.
- *Why save `next` before `free`?* Reading freed memory is undefined behaviour.
- *How is P0A7E stored?* As 0x0A7E. The top two bits choose the letter: 00 = P.
- *Why is coolant sent as 118?* OBD adds 40 so that −40 °C can be sent as 0.
- *Why refuse clearing at 65 °C?* The cause still exists. Restarting would be
  unsafe.
- *How did you check for memory leaks?* `make sanitize` uses AddressSanitizer.

## 17. Network security (`security.c`)

**Problem.** CAN has no sender identification, so any connected device can send.

**Layers.** Flood count → length → checksum → ID → expected length → tag → tick →
duplicate → value range → plausibility.

**Output.** `FLOOD detected: 8 frames of ID 0x100 in one tick (limit 5), all rejected`

**Viva**
- *Why collect the whole tick first?* Otherwise the first five flood frames would
  reach the handler before the flood is noticed.
- *Why drop the genuine frame too?* The flood itself is the problem: handling
  every frame costs time. One missing second is harmless, because the speed is
  predicted. If the flood continues, the sensor counts as lost and the car stops.
- *Does a checksum stop attackers?* No, anyone can calculate it. The tag does,
  because it needs a secret key.
- *How do you prove that rejected frames change nothing?* `can_test.c` compares the
  whole `SensorData_t` before and after.

## 18. Message authentication (`auth.c`)

**Problem.** Show that a message comes from someone who knows a secret.

**Idea.** Sender and receiver share a key. The sender calculates a short number,
the **tag**, from the message and the key. The receiver calculates it again and
compares. Changing one bit of the message gives a completely different tag.

**Key functions.** `auth_siphash` is the published SipHash-2-4 algorithm.
`auth_tag` keeps 32 of its 64 bits, because a frame has only eight data bytes.

**Output.** `Frame REJECTED: NOT AUTHENTIC (ID 0x100, length 7, checksum 0x..)`

**Viva**
- *Is this encryption?* No. Everyone can read the message, but not forge it.
- *The tag is right, but the message was recorded. What then?* The tick inside is
  too old, or the sequence number was already used.
- *Is it secure enough for a real car?* No. The key is in the source code and both
  processes use the same one. We show the principle only.
- *Why not invent our own algorithm?* Own algorithms usually have weaknesses. Ours
  is published, and a test compares it with the published example value.

## 19. Sensor health (`health.c`)

**Problem.** A sensor that sends nothing looks exactly like a value that does not
change. In the first version of this project the car drove on with old values.

**States.** NORMAL → DEGRADED (missing, last value still used) → FAULT (missing too
long, value not used). Three valid readings in a row lead back to NORMAL.

**Output.** `Sensor 'speed': DEGRADED -> FAULT, last valid reading 3 s ago`

**Speed prediction.** The controller knows which motor and brake command it sent,
so it can calculate the speed to expect. A reading that is more than 10 km/h away
is not believed.

**Viva**
- *Why three readings for recovery?* A loose contact would otherwise start and stop
  the car continuously.
- *Why different times?* Distances change quickly, temperatures slowly.
- *Why does the fan switch on without a coolant reading?* Too much cooling is
  harmless, too little is not.
- *Can the speed check be defeated by waiting?* Not any more. The tolerance is
  always 10 km/h. Before, it grew with every rejected reading.

## 20. Testing with faults (`tests/fault_test.sh`)

**Problem.** Normal tests show that the program works when everything works.

**Idea.** The scenario file can break things on purpose: `drop speed 6` silences a
sensor, `sim_delay 2000` makes the child hang. The test then looks at
`telemetry.csv` to see what the car did in each second.

**Failing memory.** `-Wl,--wrap=malloc` tells the linker to use our own `malloc`,
which always fails. So we can test what happens without memory.

**Viva**
- *How do you know a test is useful?* We put each old problem back into a copy and
  checked that a test fails.
- *Do 271 passed checks prove that there are no errors?* No. The first version
  passed 136 checks and still had 16 problems.

## 21. Try it yourself

1. Change `pid_ki` to 0 in `config/scenario.conf`. The speed stays below 90.
2. Change the second `v2v` event to `STOP`. The car no longer slows down at 35 s.
3. Change `lidar` to 22 and `camera` to 22. TTC is 2.2 s and the car does not
   brake.
4. Run `./run.sh 21` and explain each `[SAFETY]` line aloud.
5. Run `./run.sh -c tests/scenarios/speed_lost.conf` and find the second in which
   the car stops. Then change `drop speed 6` to `drop speed 2`. It no longer stops.
6. Open `telemetry.csv` in a spreadsheet and draw speed and charge over time.
