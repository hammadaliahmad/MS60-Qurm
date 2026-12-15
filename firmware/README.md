# MS-60 Qurm firmware

C++ firmware for the MS-60 autonomous patrol boat (Rev D), for the Heltec
WiFi LoRa 32 V3 (ESP32-S3 + SX1262) named in the specification dossier. The
boat follows a patrol route set by the control centre, avoids roots, banks and
shallows, looks for oil, and reports over an encrypted LoRa mesh. The control
centre can change any boat's route, hold it, send it to check another boat's
alert, or call it home.

All 27 firmware rules in the dossier (FW-1 to FW-27) and the fault-response
table are implemented. Anything the dossier does not say is marked
`ASSUMED` in the code and listed under "Questions" below.

## What is in here

```
src/core/         boat logic, no hardware code: runs on the ESP32 and on a PC
  boat.*            mission state machine (patrol, verify, avoid, return, hold, capsize, leak SOS, stuck…)
  nav.*             heading filter + PID (FW-12), line-of-sight route following, GNSS rules (FW-11), dead reckoning
  sensing.*         ping scheduler (FW-9), forward-sonar hazard logic (FW-6/7), obstacle memory (FW-8), echo detection
  propulsion.*      thruster mixing, soft start, braking (FW-10), heat derate (FW-16), clog purge + limp home (FW-14)
  oil.*             UV pulse sequence, dark subtraction, gating, baseline, 3-level alerts, drift (FW-1..5, FW-24)
  energy.*          state-of-charge modes, patrol minutes, charge temperature (FW-17/18), tide table
  safety.*          capsize sequence (FW-15), leak / vent / desiccant monitoring (FW-25..27)
  alerts.*          store-and-forward alert queue in flash (FW-22/23)
  mesh.*, protocol.*, aes128.*   encrypted LoRa mesh, duty-cycle budget (FW-21)
  route.*           versioned routes, chunked upload, double-buffered in flash
  config.h          every threshold, with its source in the dossier
src/hal/hal.h     the hardware interface the core talks to
src/platform/esp32/  drivers: SX1262, u-blox M10, ICM-20948, 2 x TUSS4470 sonars,
                     6 x JSN-SR04T, AS7341 + UV LED, ESCs, INA226 power monitors,
                     PCA9555 expander, BME280, leak probe, beacon, NVS storage
src/main.cpp      ESP32 entry point, watchdog, status LED, serial provisioning console
sim/              desktop simulator: 2 boats + gateway/control centre in a creek world
test/             unit tests (77 checks)
docs/PROTOCOL.md  radio protocol for the gateway and control-centre software
```

## How a boat behaves

* **Patrol.** In the tide window (mid to high water, from the tide table the
  gateway broadcasts) and within its daily energy budget, the boat follows
  its sector's route at 0.40 m/s, slower in shallow water, sensitive zones,
  poor GNSS or when a sonar fails. Outside the window it parks at its park
  point and keeps sensing.
* **Route updates.** The control centre uploads a new route in chunks; the
  boat checks it, stores it beside the old one, and switches at its next
  waypoint (or at once), joining the new loop at the nearest leg.
* **Obstacles.** Two confirming forward-sonar pings, a missing depth echo,
  water under 12 cm or an above-water ultrasonic hit: brake, reverse 0.5 m,
  ping again, re-plan round the obstacle using the 10-minute obstacle memory.
  Repeated failures: reverse and alternate turns 3 times, then hold and call.
* **Oil.** A first hit raises OIL SUSPECTED at once, then the boat holds
  30–60 s, maps the slick edge on four 5 m legs, and reports again. HIGH
  CONFIDENCE needs 3 consecutive hits and a repeat on a later pass, or a
  second boat's confirmation. Algae is reported separately.
* **Faults.** Capsize: motors off, inversion kick at 20 s, soft restart.
  Leak: stop, SOS x3, arm the beacon. Clogged intake: 3 reverse purges, then
  limp home on one thruster and stay parked until serviced. Gateway silent
  6 h: go to the rendezvous point.

## Build and run

Desktop simulator and tests (any Linux/macOS with CMake and a C++17 compiler):

```
cmake -S . -B build && cmake --build build
./build/ms60_tests                       # 77 checks
./build/ms60_sim 75 track.csv            # 75-minute two-boat patrol, log on stdout
python3 sim/plot_track.py track.csv track.png
```

ESP32-S3 (PlatformIO):

```
pio run -t upload && pio device monitor
> id 7                                   # node id, once per boat
> key 00112233445566778899aabbccddeeff   # fleet key (example only: generate your own)
> magcal                                 # compass hard-iron, turn the boat by hand for 60 s
> dev 1 -2.5                             # compass deviation at cruise load (FW-12)
> status
```

## What was tested

* Unit tests: AES-128, CMAC and CTR against FIPS-197, RFC 4493 and NIST
  vectors; tamper and wrong-key rejection; chunked route upload with lost
  chunks and a corrupted waypoint; the forward-sonar range table from the
  dossier (12/15/20/30 cm); echo detection; obstacle fading; oil levels;
  drift; the capsize timeline; alert retry ladder and reboot persistence;
  tide; duty cycle.
* Simulator, 75 minutes, two boats, one gateway: route upload (one boat
  reached through the other as a relay), live route change, a submerged root,
  a low branch, an 8 cm mud bank, an oil slick, an algae patch, a 35 s GNSS
  outage, a 25 s capsize, a clogged intake and a lid leak. Result: 0
  collisions, oil found and confirmed by the second boat, capsized boat
  righted and resumed, clogged boat limped home, leak raised SOS x3.
* ESP32-S3: the whole firmware compiles with `-Wall -Wextra` and no warnings,
  and links (406 KB code, ~52 KB RAM for the boat state) against Arduino-ESP32
  4.0.0 with RadioLib 7.8.1, SparkFun u-blox GNSS v3, SparkFun ICM-20948,
  Adafruit BME280 and Adafruit AS7341. It has **not run on real hardware**.

![simulated patrol](docs/sim_track.png)

## Questions (things the dossier does not specify)

1. **IO board wiring.** `src/platform/esp32/pins.h` is a proposed pin map
   (shared I2C bus, PCA9555 expander for triggers, chip selects, MPPT enables,
   rails, UV LED and beacon). Is there an IO board schematic to match?
2. **ESC and BMS.** Assumed: PWM bidirectional ESCs (1500 µs neutral) with a
   tach output, INA226 current monitors per thruster, battery and solar, and
   software coulomb counting. Which ESC and BMS are you using? If they report
   RPM, current or state of charge digitally, the driver gets simpler and
   the clog detection (FW-14) gets more reliable.
3. **Wind for FW-13.** No anemometer is listed, so the boats take wind from
   the gateway's broadcast. Does the gateway buoy have a weather station?
4. **Radio limits.** Assumed 25 mW ERP and 1 % duty cycle in 868.0–868.6 MHz
   (conducted power is computed for a 5 dBi whip). Please confirm the TDRA
   figures you were given.
5. **Gateway and control centre.** The protocol is defined (docs/PROTOCOL.md)
   and simulated, but the gateway buoy firmware and the control-centre
   dashboard are not written. Do you want those next?

Values to set on the prototype: oil/algae thresholds, the ESC power table,
the motor-current-versus-RPM table for clog detection, the hood window height
(assumed 16 cm), the TUSS4470 register values for 455 kHz, and the
single-thruster limp-home steering (tuned in the simulator only).
