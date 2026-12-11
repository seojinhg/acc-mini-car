# ACC Mini Car: Adaptive Cruise Control on a Real-Time Embedded System

Final project for 14-642 Introduction to Embedded Systems (Carnegie Mellon University, Fall
2026), built by a team of two. The source code is not published, following the course policy;
this page explains the design, the hardware, the tests and what we learned.

A 4WD mini car that drives at a cruise speed when the road is clear, slows down to keep a safe
gap behind an object in front, stops behind it, and starts again when it moves away (Stop &
Go). It runs on an Adafruit Feather nRF52840 (Arm Cortex-M4F, 64 MHz) with periodic real-time
tasks, and it works on battery without a debugger.

**Demo video (1:40):** [watch on YouTube](https://youtu.be/u25S9pLt0VU)

![The finished car](images/ACC.jpg)

| | |
|---|---|
| Stops behind a stopped box | **29.8 cm** (target 30 cm, 4 runs within 1 cm) |
| Deadline misses in 5 minutes | **0** in all six real-time tasks |
| CPU load | **2.9 %** |
| New distance sample → brake command | **≤ 20 ms** (emergency path ≤ 10 ms) |

## Contents

- [My role](#my-role)
- [What the car does](#what-the-car-does)
- [System design](#system-design)
- [Design decisions and trade-offs](#design-decisions-and-trade-offs)
- [Hardware](#hardware)
- [Bring-up: one part at a time](#bring-up-one-part-at-a-time)
- [Testing](#testing)
- [Performance](#performance)
- [Challenges and what I learned](#challenges-and-what-i-learned)
- [Videos](#videos)
- [What I would do next](#what-i-would-do-next)
- [Tools and skills](#tools-and-skills)

## My role

- **Hardware:** parts, wiring and power layout, sensor and encoder mounting, the wiring diagram
- **Drivers:** motor PWM driver, laser and ultrasonic distance sensors, wheel encoders, all
  non-blocking with time limits and automatic recovery
- **Safety features:** STOP button, motor command watchdog, stop on fault
- **Real-time integration:** task design, sensor fusion, the Safety task, the one-button start,
  timing measurement
- **Board work:** step-by-step bring-up, floor tests, tuning, the measurements on this page

My teammate wrote the ACC controller, the PI speed controller, the console parser and the
status LED module, each with unit tests on the host. We reviewed each other's code.

## What the car does

| Feature | Behavior |
|---|---|
| Cruise | Drives at 300 mm/s when nothing is within 80 cm (green LED) |
| Follow | Slows down in proportion to the gap, never faster than the cruise speed (yellow LED) |
| Stop | Stops about 30 cm behind a stopped object |
| Stop & Go | Starts again by itself if the object moves away within 3 s; after that it waits for the driver (blue LED) |
| Emergency stop | Something suddenly within 10 cm while driving → brake and stay stopped until reset (blinking red) |
| Sensor fault | A distance sensor in error, or no valid distance for 150 ms → brake and stay stopped |
| Encoder fault | Driven hard but no wheel speed for 300 ms → brake and stay stopped |
| STOP button | Brakes the motors at once, even if a task hangs |
| One-button use | Short press = stop. Hold 1 s on a stopped car until the LED turns cyan, release = start |
| Untethered | Battery only, no debugger; a serial console is available when connected |

## System design

```text
 Distance (50 ms)  laser + ultrasonic → fused distance ────┐
                                                            ▼
 ACC      (50 ms)  distance → target speed + state (IDLE / CRUISING / FOLLOWING / STOPPED)
                                                            ▼
 Motor    (20 ms)  target speed + wheel speed → PI → motor PWM
 Safety   (10 ms)  emergency / sensor / encoder / button faults → brake + latch
 Status  (100 ms)  state → RGB LED
 Console (500 ms)  commands, one status line per second, timing report
```

### Real-time tasks

Six periodic tasks run with fixed priorities (shorter period = higher priority):

| Task | Period | Job |
|---|---|---|
| Safety | 10 ms | Faults → brake |
| Motor | 20 ms | Wheel speed → PI → motors |
| Distance | 50 ms | Read and fuse both sensors |
| ACC | 50 ms | Gap → target speed and state |
| Status | 100 ms | State → LED color |
| Console | 500 ms | Commands and status output |

Distance and ACC have the same period; Distance runs first, so ACC always uses the newest
distance. Safety and Motor make their "check the fault flag → send a motor command" decision
as one protected step, so a fault latched by Safety can never be overwritten by a motor command
already in progress.

### Sensing and fusion

| | VL53L0X (laser time of flight) | US-100 (ultrasonic) |
|---|---|---|
| Measures | Time for 940 nm light to come back | Time for 40 kHz sound to come back |
| Good at | Accurate up close (within 6 mm at 30 cm) | Long range (2 cm – 4.5 m), ignores the floor |
| Weak at | Sees the floor beyond about 45 cm at our height; "ghost" readings with nothing ahead | Wide beam, soft or slanted surfaces |

Fusion rules: the laser value is used up to 40 cm, and only if the ultrasonic sensor also sees
something within 50 cm; otherwise the ultrasonic value is used. If neither sees a target, the
road is clear. If no new sample arrives, the last value is kept for at most 150 ms, then the
distance is invalid and Safety stops the car. Both drivers are non-blocking: the laser sensor
measures continuously and the ultrasonic reply waits in the UART FIFO, so reading both sensors
takes about 0.6 ms.

### Control

**ACC speed law** (every 50 ms):

- CRUISING: target = cruise speed (300 mm/s).
- FOLLOWING (object within 80 cm): target = 1.5 × (gap − 300 mm), capped at the cruise speed.
  A target below 100 mm/s becomes 0, because the motors cannot drive that slowly.
- Hysteresis of 10 cm between FOLLOWING and CRUISING, an acceleration limit of +20 mm/s per
  step, and decreases applied at once (safety first).
- Stop & Go: stopped in FOLLOWING for more than 3 s → IDLE, waits for a start.

**PI wheel-speed control** (every 20 ms): PWM = feedforward × target + Kp × error + integral,
raised to a minimum PWM (the motor deadband) when the target is above 0, and clamped to the
PWM range. Anti-windup stops the integral while the output is pinned at a limit. The gains and
the deadband came from PWM-to-speed sweeps on the floor.

| ACC parameter | Value | PI parameter | Value |
|---|---|---|---|
| Target gap | 300 mm | Feedforward | 1.5 PWM per mm/s |
| Stop gap | 150 mm | Kp | 2.0 |
| Follow range | 800 mm | Ki | 0.2 |
| Cruise / max speed | 300 / 350 mm/s | Deadband (min PWM) | 400 of 1000 |
| ACC gain | 1.5 /s | | |
| Minimum speed | 100 mm/s | | |
| Stop & Go hold | 3 s | | |

All of these can be changed at run time from the console, with range checks.

### Safety in layers

| Layer | Detects | Action |
|---|---|---|
| ACC | Gap ≤ 15 cm, or invalid distance | Target speed 0 in the same step |
| Safety task (10 ms) | Gap < 10 cm while driving; sensor error or invalid for 150 ms; encoder fault; STOP button or watchdog latch | Latch a fault → STOPPED → brake |
| Start lock | No valid reading from both sensors yet | Refuse forward commands |
| STOP button | Button interrupt | Brake inside the interrupt, then latch |
| Watchdog | Motors running but no motor command for 100 ms | Brake and latch |
| Task fault | A task crashes | Brake and latch (reboot to clear) |

Every layer can only stop the car, never start it. A fault stays latched until the cause is
gone and the driver resets, the same way a real car's ACC turns off after an emergency brake.

## Design decisions and trade-offs

| Decision | Why | What it costs |
|---|---|---|
| Two different distance sensors, cross-checked | The laser sensor reported 7–27 cm as valid with nothing ahead; the ultrasonic sensor never did | A near object that the ultrasonic sensor misses is ignored → we use a flat box as the obstacle |
| PWM at **50 Hz** | At 2–20 kHz the TT motors only beeped or needed 80–100 % duty; a sweep showed 50 Hz starts all four at the lowest duty | Audible and coarser than kHz PWM, but smooth enough on the floor |
| Both PI loops use **max(left, right)** wheel speed | The slot sensors could not be fixed firmly; a sensor that misses slots always reads low, and per-wheel PI then drove that wheel to full power | No left/right correction (the sides differ by about ±3 %) |
| Encoder fault = PWM ≥ 700 for 300 ms with no speed | Without feedback the PI would wind up to full power; at 700 a working wheel always turns | A car with a dead encoder can move up to about 20 cm before it stops |
| Minimum speed 100 mm/s, then a start kick | The motors cannot drive below about 260 mm/s on the floor; creeping caused stalls | The car stops at about 37 cm and rolls to about 30 cm instead of creeping the last cm |
| Emergency latch only while the motors run | The car used to latch an emergency when it rolled within 10 cm after a normal stop, which blocked Stop & Go | Rolling too far after a normal stop is not flagged |
| STOP button brakes in the interrupt | Works even if a task hangs; no 10 ms wait for the Safety task | — |
| Watchdog 100 ms (5 motor periods) | Ignores one or two late periods; stops within 3 cm at 0.3 m/s if the motor task dies | — |
| Drop debug output when the buffer is full | A blocked print stopped the whole system without a debugger | Logs are lost when no debugger reads them |
| Start lock in two places | Defense in depth: one bug cannot start the car before the sensors work | The rule lives in two places |

## Hardware

| Part | Used for | Documentation |
|---|---|---|
| Adafruit Feather nRF52840 Express | MCU, USER button, RGB LED | [Adafruit guide](https://learn.adafruit.com/introducing-the-adafruit-nrf52840-feather/pinouts) |
| VL53L0X time-of-flight breakout | Short-range distance (I2C, 400 kHz) | [ST](https://www.st.com/en/imaging-and-photonics-solutions/vl53l0x.html), [Adafruit guide](https://learn.adafruit.com/adafruit-vl53l0x-micro-lidar-distance-sensor-breakout) |
| US-100 ultrasonic sensor | Long-range distance (UART 9600) | [Adafruit](https://www.adafruit.com/product/4019) |
| DRV8833 dual H-bridge | Motor driver (two motors per channel) | [TI datasheet](https://www.ti.com/lit/pdf/SLVSAR1) |
| 2 × LM393 slot sensor modules + 20-slot discs | Wheel speed on the rear motors (4.7 mm per edge) | [LM393 (TI)](https://www.ti.com/lit/gpn/lm393) |
| 4WD acrylic chassis, 4 TT gear motors (1:48), 60 mm wheels | Car body | |
| LiPo 3.7 V 420 mAh + 4 × AA (6 V) | Logic power + motor power, common ground | |

![Wiring diagram](images/wiring.svg)

| Connection | Feather pin | Other side |
|---|---|---|
| Logic power / ground | 3V, GND | 3.3 V rail and common GND rail |
| Left motors | D5, D6 | DRV8833 AIN1, AIN2 |
| Right motors | D12, D11 | DRV8833 BIN1, BIN2 |
| Driver enable | D10 | DRV8833 SLP |
| Ultrasonic | TX, RX | US-100 Trig/Tx, Echo/Rx (same names, not crossed) |
| Laser | SCL, SDA | VL53L0X SCL, SDA |
| Encoders | MO, MI | LM393 OUT left, right (modules powered from 3.3 V) |

| Wiring from the top | Encoders on the rear motors |
|---|---|
| ![Wiring from the top](images/acc_breadboard.jpg) | ![Encoder sensors](images/encoder_lh393.jpg) |

## Bring-up: one part at a time

Each part was connected and tested alone, first with small register-level test programs and
then with the real driver, so a failure always pointed to one wiring change or one piece of
code.

| Step | Part | Passed when |
|---|---|---|
| 1 | Power | LEDs on, nothing warm |
| 2 | Motor driver + 4 motors | Each side turns both ways |
| 3 | Ultrasonic sensor | 83–86 mm for an object at 8 cm |
| 4 | Laser sensor | ID registers correct; 331–343 mm for a book at 34 cm |
| 5 | Peripheral conflicts | No two drivers on one hardware block (checked by address) |
| 6 | PWM speed control | All four wheels start together at 50 Hz |
| 7 | Both sensors together, then with motors running | No errors in 300 readings; motor noise has no measurable effect |
| 8 | Motor and sensor interfaces, safety features | Start lock, button, watchdog and fault tests all pass |
| 9 | Wheel encoders | 40 edges per turn by hand; speeds follow the PWM |
| 10 | Full ACC, in the air, then on the floor | All scenarios below |

## Testing

**Host unit tests** (the control modules are pure C with no hardware access, so they run on a
laptop with strict compiler warnings): ACC controller 860 checks (15 scenarios), PI controller
1013 (8), console 40 (11), status LED 270, encoder fault 3051 (8), button 473 (9). All pass.

**On the car:**

| Scenario | Result |
|---|---|
| Clear road, about 2 m | Cruises at 300 mm/s, wheels 280–330 mm/s, no PWM spikes |
| Approach a stopped box | Stops 29–30 cm before it (30, 29, 30, 30 cm) |
| Box removed within 3 s | Starts again by itself |
| Waited more than 3 s | Goes to IDLE, restarts with a 1 s button press |
| Hand suddenly within 10 cm while driving | Emergency stop, latched until reset |
| Encoder fault | Stops and latches |
| STOP button while driving | Stops at once |
| Moving leader (box pushed by hand) | Follows and stops with it, battery only (on video) |

## Performance

One 5-minute window on the floor mixed cruising, stops, Stop & Go restarts, emergency stops
and button presses:

- **0 deadline misses** in all six tasks; CPU load 2.9 %
- **Latency** from a new distance sample to the brake command: at most 20 ms for a normal stop
  (one Motor period) and at most 10 ms for an emergency (one Safety period); this does not
  include the sensors' own measuring time (about 34 ms for the laser sensor)
- **Stop position:** commands 0 at about 37 cm, rolls 28–42 mm after the brake, rests at
  about 30 cm; at rest the gap error is −3 to +36 mm


## Challenges and what I learned

**1. The motors did not turn at kHz PWM.** At 20 kHz and 2 kHz the wheels only beeped or
needed 80–100 % duty. I listed three hypotheses (reversed polarity, wrong duty waveform, the
frequency itself) and tested them one at a time: a 4 Hz "slow-motion" PWM let me see the
on/off ratio with my eyes, which cleared the software, and a sweep from 1000 Hz down to 50 Hz
showed the start duty falling from 900 to 500. *Making a problem slow enough to see separates
software from hardware causes.*

**2. One stuck sensor bus froze the whole car.** A debugger reset during a transfer left the
laser sensor holding the I2C data line low. The driver waited forever, and nothing else could run:
the Safety task and the STOP button stopped while the motors kept their last PWM. The
driver now clears the bus at start-up (nine clock pulses and a STOP), every wait has a 1 ms
limit, and a timeout resets the bus and returns an error. Shorting the data or clock line to
ground during a run now only produces sensor errors, and the readings come back without a
reset. *Never wait without a limit in low-level code.*

**3. Debug output stopped the car without a debugger.** With no debugger reading the console,
the status lines filled the output buffer in 2–3 seconds, and the print call waited, again
blocking everything. Output is now dropped when the buffer is full, and the
buffer is larger. *Debug output is part of the real-time path; test in the real condition.*

**4. Ghost distance readings.** With nothing ahead, the laser sensor reported 7–27 cm as
*valid*, so the car braked and sped up again for no reason. The range of ghost values changed
with the mounting, so raising a threshold kept failing. Requiring the ultrasonic sensor to
agree for any laser reading below 40 cm removed them. *Do not trust one sensor's "valid" flag;
a second sensor that works differently catches its errors.*

**5. Loose encoder sensors.** By hand the encoders counted exactly 40 edges per turn, but with
the motors running the left side read an impossible 1700 mm/s (motor noise adding fake edges)
and later read 140 mm/s at full power (vibration making the sensor miss slots). Two opposite
errors were mixed. A confirm-read filter removed the fake edges; using the faster of the two
wheel readings stopped the PI from driving one wheel to full power; an encoder fault check stops
the car if both readings die. *When a measurement drives feedback, plan for the case where it is
wrong, and compare values with what is physically possible.*

**6. Every console command failed.** Printing the received bytes in hex showed the board's own
status line (`[868001] IDLE d=`) coming back as input, because another program had the same
serial port open with echo on. *Look at the raw data before guessing more.*

## Videos

| Clip | What it shows |
|---|---|
| ![Start and cruise](images/IMG_8519.gif) | **Start and cruise.** Hold the button 1 s (LED turns cyan) and release; the road is clear, so the car cruises |
| ![Stop & Go](images/IMG_8521.gif) | **Stop & Go.** The car stops in front of the box; the box is removed within 3 s and the car starts again by itself |
| ![Following a moving leader](images/IMG_8524.gif) | **Moving leader.** Battery only: the car follows a box pushed by hand and stops when it stops |
| ![Encoder check](images/encoder_sensor_test.gif) | **Encoder check.** Car on a stand, both wheel encoders report speed |
| ![First floor test](images/stop_bug.gif) | **Early test (bug).** Before encoder feedback the car stopped only 8 cm from the box and latched an emergency; fixed with encoder feedback and a PI controller |

## What I would do next

- A per-task heartbeat check, so a Safety task stuck in a loop is also caught
- Fix the encoder sensors mechanically and return to per-wheel PI for straight driving
- Add a relative-speed term to the ACC law to reduce the gap error behind a moving leader
- Filter laser readings by signal strength instead of relying only on the second sensor

## Tools and skills

C on bare-metal Arm Cortex-M4 (nRF52840) · real-time periodic tasks · I2C, UART, PWM, GPIO
interrupts · sensor fusion · PI control · GDB with a Black Magic Probe · host unit testing ·
Doxygen
