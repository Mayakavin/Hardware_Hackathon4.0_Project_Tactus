# Project-tactus: Camera-Free Sheet Alignment Check and Surface Profiler

**Team 22 Â· PCB Cupid Hardware Hackathon 4.0**

Verifies that stock is seated against the datum and free of surface defects before the CNC machine starts, using contact and magnetic sensing instead of vision.

---

## Table of Contents

- [1. Overview](#1-overview)
- [2. Problem Statement](#2-problem-statement)
- [3. Target Users](#3-target-users)
- [4. Our Solution](#4-our-solution)
- [5. Working Principle](#5-working-principle)
- [6. System Architecture](#6-system-architecture)
- [7. Build Process](#7-build-process)
- [8. Wiring and Power](#8-wiring-and-power)
- [9. Firmware Installation and Usage](#9-firmware-installation-and-usage)
- [10. Bill of Materials (BOM)](#10-bill-of-materials-bom)
- [11. FirmGen Work](#11-firmgen-work)
- [12. Limitations](#12-limitations)
- [13. Future Improvements](#13-future-improvements)
- [14. Team and Acknowledgements](#14-team-and-acknowledgements)
- [15. Demo Videos and Demo Photos](#15-demo-videos-and-demo-photos)

---

## 1. Overview

Project-tactus is a compact inspection station that checks a workpiece before it is machined. It answers two questions without using a camera:

1. Is the workpiece properly seated against the machine's datum (reference) edges?
2. Is its surface free of local defects such as dents, cavities and bumps, and if not, where are they?

Two limit switches on the datum edges confirm seating. A two-link (SCARA-style) arm driven by two MG90S servos then sweeps a magnetic probe over a 100 Ã— 50 mm inspection area in a 2 mm raster pattern. A QMC6309 magnetometer measures the field at the probe, the firmware flags readings that deviate from a self-acquired baseline, and every confirmed defect is logged with its position. Results appear live on a built-in Wi-Fi dashboard (a 51 Ã— 26 surface map and an anomaly table) and over serial.

---

## 2. Problem Statement

### 2.1 Organisers' problem statement
*(Paste the official problem statement from the organisers here, word for word.)*

### 2.2 Context
CNC machining, plate and sheet processing all begin the same way: raw stock is loaded onto a bed or fixture and referenced against datum edges, and the machine then executes its program relative to a coordinate system it assumes is correct. The machine has no awareness of the physical workpiece in front of it. If the stock is not where the program expects it to be, or is not in the condition the program expects, every operation that follows inherits that error. In production environments, where machines are expensive and schedules are tight, the stage between loading the stock and starting the cycle is therefore a critical point of control.

### 2.3 What goes wrong
- **Misseated or misplaced stock.** Stock that is not fully seated against the datum edges is offset or rotated relative to the program's coordinates. Features are then cut in the wrong place, parts fall outside the usable area of the stock, and nested layouts no longer fit. On a CNC machine the consequences go beyond scrap: a shifted workpiece can lead to tool collisions and fixture damage.
- **Hidden surface defects.** Dents, cavities, gouges, bumps and local warpage are easy to miss, especially on large, dark or reflective stock. They cause inconsistent depth of cut and surface finish, poor clamping and focus or standoff errors on thermal cutting processes, and can cause a tool to meet material where the program assumes none.
- **The cost of finding out late.** When these problems surface after the cycle has started, the cost is scrapped material, damaged tooling, machine downtime, rework and missed delivery schedules. The check that would prevent them takes a small fraction of that time, yet it is often left to a quick visual inspection or a manual gauge reading, with no consistent method and no record.

### 2.4 Why existing approaches fall short
- **Vision systems** can struggle in a machining environment. Coolant mist, swarf, dust, glare from reflective metal and low-contrast or dark surfaces all degrade image quality, and such systems need careful lighting, setup and tuning.
- **Manual inspection** with indicators and gauges depends on operator skill and attention, adds to non-productive time, and produces results that are rarely logged or traceable.
- **On-machine touch probes and metrology equipment** are proven and accurate, but they are typically specified machine by machine, must be integrated with the machine controller, and use machine time for probing. This makes a dedicated, low-cost pre-check station attractive for screening stock before it reaches the machine.

### 2.5 Our problem definition
Build a low-cost, camera-independent station that physically verifies that stock is seated against the datum and profiles its surface to flag and locate defects, so that bad stock is caught before machining begins.

**In scope for this project**
- Verifying seating against the datum edges using tactile limit switches.
- Sweeping a 100 Ã— 50 mm area with a magnetic probe on a two-link servo arm, at 2 mm line spacing.
- Detecting defects as deviations from a self-acquired magnetic baseline, and recording their position.
- Reporting state, defect locations and a surface map live on a Wi-Fi dashboard and over serial.

**Out of scope (listed under future work)**
- Absolute thickness measurement.
- Measuring the skew angle and computing toolpath compensation (for example, G-code rotation).
- Any optical or time-of-flight sensing. The system relies only on physical probing.

---

## 3. Target Users

Project-tactus is aimed at industrial CNC and sheet or plate processing operations, where the cost of one bad setup is high and the check can be built into the workflow.

- **CNC machining and fabrication plants.** Production and setup teams that load stock onto machining centres, routers and similar machines. They need to know that stock is seated against the datum and free of defects before a cycle starts, because a mistake risks scrap, tooling and machine time. Project-tactus gives them a fast, repeatable pre-check with a recorded result, instead of a visual judgement.
- **Sheet-metal and plate processing lines.** Operations running laser, plasma, waterjet or CNC routing on incoming plate and sheet. Defects such as dents, bumps and local warp, and misplaced loading, directly affect cut quality and nesting yield. The station screens each sheet and reports where the problems are.
- **Quality control and incoming-inspection departments.** Teams responsible for accepting raw material and verifying surface condition. The dashboard's surface map and anomaly table, with coordinates for every flagged defect, provide a traceable record that can be kept with the batch.
- **Automation and robotic-cell integrators.** Companies building cells where robots or handling systems load stock. After loading, the station verifies placement and surface condition before the machine is released, closing the loop that unattended cells need.
- **Machine-tool builders and system integrators.** Builders of CNC and cutting machines who want to offer a low-cost stock-verification option without adding a full vision system. The pass or fail state and defect coordinates can feed a machine's start interlock.

**What it is not.** Project-tactus is a screening tool, not a replacement for calibrated metrology equipment, and it is not intended where certified measurement uncertainty is required.

---

## 4. Our Solution

Project-tactus combines three elements:

1. **Datum limit-switch pair.** Two tactile limit switches sit on the two orthogonal datum edges (length and breadth) of the inspection bed. The workpiece counts as seated only when both are closed and held for 150 ms. Until then the arm stays parked and a misalignment LED stays lit.
2. **Two-link SCARA-style arm.** Two MG90S servos drive a planar arm with two 91 mm links. The firmware solves the arm's inverse kinematics so the probe tip can be commanded to any `(X, Y)` point in the inspection area, and drives it along a serpentine raster path with 2 mm between lines and 1.5 mm micro-steps.
3. **Magnetic displacement probe with anomaly detection.** The probe carries a spring-loaded plunger with a magnet; a fixed QMC6309 3-axis magnetometer measures the resulting field. The firmware computes the scalar field magnitude, locks onto a stable baseline, and confirms a defect when readings deviate from it. Each confirmed defect is stored with its position and shown on the dashboard.

Because the system relies only on contact and magnetic sensing, glare, dust, coolant mist and surface colour do not affect it.

---

## 5. Working Principle

### 5.1 Alignment verification
Both datum switches are wired normally-open to ground with the ESP32's internal pull-ups, so a pressed switch reads `LOW`. The workpiece is accepted as seated only when both read `LOW` continuously for 150 ms. This latches the alignment state and turns the misalignment LED off. If the switches are not both closed, the arm stays parked, the LED stays on, and the serial monitor reports which switch is open once per second.

### 5.2 Magnetic displacement sensing
The magnetic field of a small permanent magnet falls off steeply with distance. With the magnet on the probe's plunger and the magnetometer fixed above it, a small change in surface height moves the magnet relative to the sensor and produces a large, easily measured change in field. The firmware reads the three field components and uses the scalar magnitude `|B|` (raw counts divided by 100, in "field units").

### 5.3 Anomaly detection algorithm
The detector in the firmware runs as a small state machine on every magnetometer sample taken during the sweep:

1. **Acquire baseline.** The first 5 consecutive readings that stay within Â±3 units of each other are averaged and locked as the baseline. If a reading drifts outside that tolerance, the window restarts.
2. **Monitor.** Each new reading is compared with the baseline. A deviation of more than 5 units marks a candidate at the current position.
3. **Track candidate.** The candidate is followed over 4 samples in total (the trigger sample plus the next three). If at least 3 of the 4 exceed the threshold, it is confirmed as a defect; if the reading settles back down, the candidate is discarded.
4. **Record and re-lock.** A confirmed defect is stored with its board position, the baseline reference and the peak reading, and its cell on the map is marked. The detector then re-acquires a baseline, so that a new plateau in the surface does not cause repeated false triggers.

Up to 200 defects are logged per scan.

### 5.4 Kinematics and coordinates
- The base servo shaft is the origin of the arm's coordinate system, with `+X` to the right and `+Y` toward the inspection area.
- The firmware solves the two-link inverse kinematics for the commanded `(X, Y)`. A point is rejected if it lies closer than 15 mm or farther than `(L1 + L2 âˆ’ 2)` mm from the shaft, or if either joint would leave the 5Â° to 175Â° range.
- Positions are converted into board-local coordinates measured from the L-datum corner (the top-right corner of the inspection area), with `X` from 0 to 100 mm and `Y` from 0 to 50 mm. These are the coordinates shown on the dashboard and in the serial report.
- Results are stored in a 51 Ã— 26 grid (2 mm resolution) with three states: unscanned (`0`), normal (`1`) and confirmed anomaly (`2`). A confirmed anomaly is never overwritten by a normal reading.

### 5.5 Operating sequence

| Step | What happens |
| :--- | :--- |
| 1. Power-up | The Wi-Fi access point and web server start first, then the magnetometer is initialised (the firmware halts with an error if it is not found), the servos attach, and the arm folds to its curl home pose. |
| 2. Wait for seating | The arm stays parked. The misalignment LED is on and the dashboard shows `MISALIGNED` until both datum switches have been held closed for 150 ms. |
| 3. Move to origin | After latching, the arm moves smoothly from the curl pose to the L-datum corner of the inspection area. |
| 4. Raster sweep | The probe runs a serpentine sweep (2 mm line spacing, 1.5 mm steps) while the detector samples the magnetometer. The dashboard shows `ALIGNED / SCANNING`. |
| 5. Finish | The arm returns to the curl pose, prints the anomaly summary and ASCII grid map to serial, and the dashboard shows `SCAN COMPLETE`. |
| 6. Rescan | One scan runs per power-up. Press the board's reset button to scan again. |

---

## 6. System Architecture

```text
24 V 2 A adapter â”€â–º panel-mount DC jack â”€â–º LM2596 buck (set to 5.0 V)
                                                    â”‚
                       â”Œâ”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”´â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”�
                       â”‚ 5 V servo branch                                       â”‚ 5 V logic
                       â–¼                                                        â–¼
             MG90S base servo  â—„â”€â”€ PWM GPIO 9                        â”Œâ”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”�
             MG90S elbow servo â—„â”€â”€ PWM GPIO 10                       â”‚ Glyph ESP32-S3         â”‚
             (220 ÂµF across servo supply)                            â”‚ (Arduino firmware)     â”‚
                                                                     â”‚                        â”‚
             QMC6309 magnetometer â—„â”€ I2C â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â–ºâ”‚ SDA GPIO 4 / SCL GPIO 5â”‚
             3.3 V supply to sensor                                  â”‚                        â”‚
             Datum switch 1 (length) â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â–ºâ”‚ GPIO 13 (pull-up)      â”‚
             Datum switch 2 (breadth) â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â–ºâ”‚ GPIO 14 (pull-up)      â”‚
             Misalignment LED â—„â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”‚ GPIO 8                 â”‚
                                                                     â”‚                        â”‚
             Phone / laptop â—„â”€â”€ Wi-Fi SoftAP â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â–ºâ”‚ Web dashboard          â”‚
             Serial monitor â—„â”€â”€â”€â”€â”€ USB â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â–ºâ”‚ 115200 baud telemetry  â”‚
                                                                     â””â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”˜
```

### Software structure
- **Platform:** Arduino IDE on the ESP32-S3 (Glyph), using the ESP32 Arduino core.
- **Libraries:** `ESP32Servo` (servo PWM); `Wire`, `WiFi` and `WebServer` come with the ESP32 core. The QMC6309 is driven by a small register-level driver inside the sketch.
- **Servo output:** pulse widths of 500 to 2400 Âµs for 0Â° to 180Â°, written in microseconds for fine resolution, with half-degree interpolation steps for smooth moves.
- **Web dashboard:** a single page embedded in flash and served by the ESP32 itself. It needs no internet connection.

| Endpoint | Purpose |
| :--- | :--- |
| `/` | The dashboard page |
| `/status` | JSON with state, probe position, joint angles, live `|B|`, baseline, deviation, anomaly count and the full grid (polled every 250 ms) |
| `/anomalies` | JSON list of logged defects (`X`, `Y`, baseline reference, peak) |

### Dashboard
- **State badge:** `MISALIGNED`, `ALIGNED / SCANNING`, `SCAN COMPLETE` or `QMC6309 NOT FOUND`.
- **Live telemetry cards:** probe position and joint angles, live field magnitude, locked baseline, and current deviation against the trigger threshold.
- **Surface matrix tab:** the 100 Ã— 50 mm map at 2 mm resolution with unscanned, normal and anomaly cells, the probe's current cell highlighted, and a hover inspector for any cell's coordinates.
- **Recorded anomalies tab:** a table of every confirmed defect with its coordinates, reference, peak and delta.

### Mechanical structure
- **Base plate:** attaches to the bed reference frame and holds the base servo in a recess.
- **Link 1 and Link 2:** 91 mm each, with servo-horn pockets at the joints. Link 2 ends in a vertical sleeve that guides the probe plunger.
- **Probe assembly:** plunger, magnet, compression spring and magnetometer mount.
- **Datum mounts:** brackets for the two limit switches on the length and breadth edges.

---

## 7. Build Process

1. **Component ordering.** After finalising the concept, we ordered all required components through the event shop: servos, the ESP32-S3 board, the magnetometer, magnets, springs, limit switches, power parts, connectors, fasteners and wiring. The full list is in the [BOM](#10-bill-of-materials-bom).
2. **CAD design, one part at a time.** We designed the mechanical parts in Autodesk Fusion individually: base plate, both arm links, the probe assembly and the switch mounts. Each part was designed after careful analysis of how it fits with the rest, keeping servo horn geometry, sensor placement and the spring-and-magnet stack in mind throughout, then assembled and checked together in the CAD model.
3. **Breadboard testing.** The electronics were tested on a breadboard before anything was committed: the Glyph ESP32-S3, the QMC6309 magnetometer over I2C, servo control, and the limit switch inputs.
4. **Prototype testing with craft materials.** We built rough mock-ups of the arm and probe from cardboard and craft items to test link lengths, reach, arm motion and probe movement before moving to printed parts.
5. **Kinematics and firmware.** We measured the deck geometry (shaft position and the inspection area's position), implemented the inverse kinematics for the 91 mm links, built the raster sweep and the anomaly detector, and added the Wi-Fi dashboard.
6. **Custom PCB.** A two-layer carrier board was designed in KiCad 10 to bring power distribution, I2C, servo connections and limit-switch inputs onto one board.
7. **Assembly and tuning.** The arm and probe are assembled, servo trims and pulse ranges are checked, and the detector thresholds are tuned against the measured sensor readings.

---

## 8. Wiring and Power

### 8.1 Power chain
`24 V 2 A adapter â†’ panel-mount DC jack â†’ LM2596 buck converter â†’ 5 V rail`

- Set the LM2596 output to `5.0 V` with a multimeter, with nothing connected, before attaching the Glyph or the servos.
- The 5 V rail feeds the Glyph board and a separate servo branch, each wired back to the converter.
- A 220 ÂµF capacitor sits across the servo supply to absorb start-up current spikes.
- All grounds join at a single point. Never power the servos from the laptop's USB port.

### 8.2 Connections (as used in the firmware)

| Signal | Glyph GPIO | Connection |
| :--- | :--- | :--- |
| Base (shoulder) servo PWM | `9` | Servo signal wire; servo power from the 5 V servo branch |
| Elbow servo PWM | `10` | Servo signal wire; servo power from the 5 V servo branch |
| QMC6309 SDA | `4` | Magnetometer SDA |
| QMC6309 SCL | `5` | Magnetometer SCL |
| Magnetometer power | `n/a` | VCC to Glyph 3.3 V, GND to GND |
| Datum switch 1 (length edge) | `13` | Normally-open contact to the GPIO (internal pull-up), common to GND. Closed reads `LOW`. |
| Datum switch 2 (breadth edge) | `14` | Normally-open contact to the GPIO (internal pull-up), common to GND. Closed reads `LOW`. |
| Misalignment LED | `8` | GPIO through a series resistor to the LED, LED to GND. `HIGH` = misaligned (LED on), `LOW` = aligned (LED off). |

None of the GPIOs used are ESP32-S3 strapping pins.

### 8.3 Notes
- The firmware probes the magnetometer at I2C address `0x7C`, then `0x0D`, and uses whichever responds. The bus runs at 400 kHz, and the lines idle at 3.3 V.
- Keep limit-switch wiring short and away from the servo wires to reduce noise.
- Keep the magnetometer away from the servo bodies and power wiring, since nearby magnets and currents disturb its readings.

---

## 9. Firmware Installation and Usage

### 9.1 What you need
- A computer with Arduino IDE 2.x (from `arduino.cc`).
- The Glyph ESP32-S3 board, wired as in section 8, and a USB cable that carries data (not a charge-only cable).
- The 5 V supply for the servos, connected as in section 8.

### 9.2 Install the ESP32 board package
1. Open Arduino IDE, then **File â†’ Preferences**.
2. In **Additional boards manager URLs**, add Espressif's package index: `https://espressif.github.io/arduino-esp32/package_esp32_index.json` *(If it has changed, copy the current URL from Espressif's Arduino-ESP32 installation guide.)*
3. Open **Tools â†’ Board â†’ Boards Manager**, search for `esp32` and install **esp32 by Espressif Systems**.

### 9.3 Install the library
1. Open **Sketch â†’ Include Library â†’ Manage Libraries**.
2. Search for `ESP32Servo` and install it.
3. `Wire`, `WiFi` and `WebServer` are bundled with the ESP32 core, so nothing else is needed.

### 9.4 Select the board and settings
- **Tools â†’ Board â†’ esp32 â†’ ESP32S3 Dev Module**
- **Tools â†’ USB CDC On Boot â†’ Enabled** (so serial output works over the USB port)
- Leave the other options at their defaults unless your board's documentation says otherwise.
- **Tools â†’ Port** â†’ choose the Glyph's serial port.

### 9.5 Upload
1. Open the project sketch in Arduino IDE and click **Verify** to compile it.
2. Click **Upload**.
3. If the upload does not start, put the board into download mode: hold **BOOT**, tap **RESET**, release **BOOT**, then upload again. The port may change in this mode.
4. Open **Tools â†’ Serial Monitor** at `115200` baud. You should see the system-ready message, the Wi-Fi details and the magnetometer address.

### 9.6 Configuration (edit at the top of the sketch)

| Setting | Default | Meaning |
| :--- | :--- | :--- |
| `AP_SSID` / `AP_PASS` | `SCARA-Metrology` / `12345678` | Wi-Fi access point name and password. Change the password before deploying. |
| `PIN_*`, `LIMIT_SW*_PIN` | `9, 10, 4, 5, 13, 14, 8` | GPIO assignments (section 8) |
| `L1`, `L2` | `91 mm` | Arm link lengths |
| `SHAFT_FROM_LEFT_BORDER`, `BOARD_FROM_LEFT_BORDER`, `BOARD_BOTTOM_Y` | `48, 40, 40 mm` | Measured deck geometry; set these to match your build |
| `LINE_STEP_MM`, `PATH_STEP_MM` | `2.0, 1.5 mm` | Raster line spacing and micro-step size |
| `US_MIN`, `US_MAX` | `500, 2400 Âµs` | Servo pulse range |
| `BASE_TRIM_DEG`, `ELBOW_TRIM_DEG` | `0Â°` | Per-joint trim for mechanical zero offsets |
| `CURL_BASE_DEG`, `CURL_ELBOW_DEG` | `55Â°, 160Â°` | Home (folded) pose |
| `HOLD_CONFIRM_MS` | `150 ms` | Time both switches must stay closed to latch alignment |
| `STABLE_COUNT_REQ`, `STABLE_TOLERANCE` | `5, Â±3` | Baseline acquisition rule |
| `TRIGGER_DIFF`, `CONFIRM_SAMPLES` | `5, 4` | Anomaly trigger threshold and confirmation window |

### 9.7 Running a scan
1. Power the servo rail and the Glyph, with the arm free to move. The arm folds to its curl pose.
2. On a phone or laptop, join the Wi-Fi network `SCARA-Metrology` (password as configured) and open `http://192.168.4.1` in a browser.
3. Place the workpiece against the datum edges so that both limit switches close. After 150 ms, the LED turns off and the scan starts automatically.
4. Watch the surface map, telemetry and anomaly table update live, or follow the same information on the serial monitor.
5. When the dashboard shows `SCAN COMPLETE`, read the anomaly list and the map. Press `RESET` to scan again.

### 9.8 Troubleshooting

| Symptom | Likely cause and fix |
| :--- | :--- |
| Serial shows `QMC6309 not found` | Check SDA (GPIO 4), SCL (GPIO 5), 3.3 V and GND, solder joints, and that SDA and SCL are not swapped. |
| Upload fails or the port is missing | Use a data-capable USB cable, and use the BOOT and RESET sequence above. |
| Stays `MISALIGNED` | Both switches must be closed at the same time. Check the wiring, and that each switch's normally-open contact is used. |
| Board resets when servos move | Servo current is sagging the supply. Use a proper 5 V supply, the bulk capacitor, short thick servo wires and a single ground point. |
| Serial prints `[IK] Out of reach` or `Limit hit` | The target point is outside the arm's range. Re-measure the deck geometry constants. |
| Dashboard does not load | Confirm you joined the `SCARA-Metrology` network, and that the device has no mobile data forcing another route. |
| Many false anomalies | Re-tune `TRIGGER_DIFF` and the stability tolerance, check for loose parts, and keep magnetic disturbances away from the sensor. |

---

## 10. Bill of Materials (BOM)

| # | Component | Qty | Cost (â‚¹) | Role in the project |
| :--- | :--- | :--- | :--- | :--- |
| 1 | Glyph ESP32-S3 Development Board (Wi-Fi and Bluetooth, with BMS, without soldered headers) | 1 | 899 | Main controller and Wi-Fi dashboard host |
| 2 | MG90S Metal Gear Micro Servo Motor | 3 | 897 | Base and elbow joints (2 used, 1 spare) |
| 3 | G-Sense QMC6309 3-Axis Magnetometer Module (without soldered headers) | 1 | 199 | Probe sensing |
| 4 | N35 Neodymium Disc Magnet, 10 mm | 1 | 39 | Probe plunger magnet |
| 5 | N35 Neodymium Disc Magnet, 5 mm | 1 | 25 | Alternative magnet size for tuning |
| 6 | N35 Neodymium Disc Magnet, 3 mm | 2 | 38 | Alternative magnet size for tuning |
| 7 | SS304 Compression Spring, 5 mm OD Ã— 10 mm | 2 | 20 | Probe spring |
| 8 | Limit Switch | 5 | 145 | Datum switches (2 used, 3 spare) |
| 9 | 24 V 2 A DC Power Adapter | 1 | 499 | Main power input |
| 10 | LM2596 DC-DC Buck Converter Module | 1 | 299 | 24 V to 5 V conversion |
| 11 | Panel-Mount DC Jack | 1 | 49 | Power input connector |
| 12 | 220 ÂµF 50 V Through-Hole Capacitor | 1 | 29 | Servo supply decoupling |
| 13 | Red DC Hookup Wire, 1 m | 3 | 60 | Power wiring |
| 14 | Resistor Box | 1 | 99 | LED series resistor and general use |
| 15 | 2.2 kÎ© Through-Hole Resistor, Pack of 10 | 1 | 20 | General use and spare pull-ups |
| 16 | 5 mm Red LED | 3 | 18 | Misalignment indicator (1 used) |
| 17 | Round Push Button | 1 | 19 | Spare (not used in the current firmware) |
| 18 | 2Ã—40 Female Pin Header | 1 | 44 | Board socketing |
| 19 | 2Ã—40 Male Pin Header | 1 | 44 | Board connections |
| 20 | Header Pins, Male | 2 | 48 | Module and board connections |
| 21 | Header Pins, Female | 2 | 48 | Module and board connections |
| 22 | Male-to-Female Jumper Wire, Pack of 20 | 2 | 118 | Prototyping and wiring |
| 23 | Female-to-Female Jumper Wire, Pack of 20 | 2 | 118 | Prototyping and wiring |
| 24 | Male-to-Male Jumper Wire Set, 20 pieces | 1 | 40 | Prototyping and wiring |
| 25 | M2 Ã— 6 mm Phillips Pan Head Screw, SS304 | 6 | 36 | Mechanical assembly |
| 26 | M3 Ã— 6 mm Phillips Pan Head Screw, SS304 | 12 | 72 | Mechanical assembly |
| 27 | M2 Hex Nut, SS304 | 6 | 24 | Mechanical assembly |
| 28 | M3 Hex Nut, SS304 | 12 | 48 | Mechanical assembly |
| | **Component subtotal** | | **â‚¹3,994** | |
| | **Event delivery charges (â‚¹99 Ã— 6 orders)** | | **â‚¹594** | |
| | **Total ordered** | | **â‚¹4,588** | |

3D-printed and laser-cut structural parts are made from the event's printing resources and are not included in the list above.

---

## 11. FirmGen Work

During early firmware bring-up with **FirmGen / CraftifAI** on the Glyph ESP32-S3 (COM7), we iteratively developed, built, and flashed the MG90S servo PWM driver (GPIO 9 & GPIO 10, 50 Hz, 500–2400 µs), two-link planar inverse kinematics (L = 12.5 cm), and a six-row zigzag raster scan routine with Doxygen documentation generation.

![FirmGen Task List Summary 1](FirmGen/firmgen_task_list_1.jpg)

![FirmGen Task List Summary 2](FirmGen/firmgen_task_list_2.jpg)

- **FirmGen Session Export (PDF):** [MG90S Servo Control & 2-DOF Planar Robotic Arm Firmware](FirmGen/firmgen_session_export.pdf) — Complete 3-page session export covering single-servo sweep bring-up, dual-servo rectangle tracing, board-relative placement fixes, and the final +X HOME 6-row zigzag raster build.

---

## 12. Limitations

We list these openly, so the scope of the project is clear:

- **Alignment check is pass or fail.** Two datum switches confirm that the workpiece is in contact with the length and breadth edges. They do not measure a skew angle.
- **No thickness measurement and no compensation.** The system inspects and flags; it does not measure absolute thickness or correct the toolpath.
- **Ferromagnetic stock.** The probe relies on a magnet and a magnetometer, so steel and other ferromagnetic stock will disturb the field and the plunger force. The system is designed for non-ferromagnetic stock, and steel plate needs separate validation before it is used on it.
- **Nearby magnetic disturbances.** Servo motors, steel fixtures and current-carrying wires affect the magnetometer, so sensor placement and the baseline matter.
- **Empirically tuned thresholds.** The baseline tolerance (Â±3 units) and the trigger threshold (5 units) were tuned on our setup and must be re-tuned when the material, magnet, spring or geometry changes.
- **One scan per power-up.** After a scan completes, the board must be reset to run another.
- **Fixed inspection area.** The sweep covers a 100 Ã— 50 mm area defined by the measured deck geometry in the firmware. Larger workpieces need a larger arm or a different motion system.
- **Servo accuracy.** Hobby servos run open-loop with limited resolution and some mechanical play, so reported defect positions are accurate to roughly a millimetre or two, not better.
- **Contact probing.** The probe touches the surface. Very light stock could be dragged by friction, and delicate finishes could be marked, so spring force and sweep speed need tuning per material.
- **Open local Wi-Fi network.** The dashboard runs on a local access point with a default password. It is suited to a bench or cell, and the password should be changed before any deployment.
- **Capacity.** Up to 200 defects are logged per scan.
- **Accuracy not yet fully characterised.** Quantified smallest-detectable-defect and repeatability figures are future work; the current validation is bench and prototype testing and live demonstration.

---

## 13. Future Improvements

- Absolute thickness measurement against a bed reference.
- True skew-angle measurement from edge crossings of the probe, with G-code rotation (`G68`) sent to the machine controller.
- A digital output or serial interlock to the CNC controller that releases the cycle only on a pass.
- Per-material calibration profiles, and quantified detection limits and repeatability.
- Rescan control from the dashboard, and exportable scan reports for traceability.
- Dense height maps from continuous sweeps, and a calibration curve from field units to depth in millimetres.
- Closed-loop joint feedback or encoders for better positioning accuracy, and a larger or gantry-based motion system for bigger workpieces.
- Support for ferromagnetic stock through shielding or a different displacement sensor.

---

## 14. Team and Acknowledgements

**Team 22**
- Shanthosh S
- Venkatesh B
- Santhiya K
- Mayakavin

- **Event:** PCB Cupid Hardware Hackathon 4.0.
- **Tools:** KiCad 10, Autodesk Fusion, Arduino IDE, UltiMaker Cura.
- **Libraries:** `ESP32Servo`, plus the ESP32 Arduino core (`Wire`, `WiFi`, `WebServer`).
- **Arm concept:** adapted from the open-source two-servo planar arm design shown in the Makerblog.at video *"2D Arm with 2 Servos and Arduino"*.
- **License:** *(Add your preferred license here.)*

---

## 15. Demo Videos and Demo Photos

### Demo Video
- **YouTube Demo:** [Watch Project-tactus Hardware Demo](https://youtu.be/bb4GwgC0kYs?si=pKBMaGJU9hWQpYvW)

### Demo Photos

#### Hardware Rig — Top View (PCB, Buck Converter, Limit Switches & Probe)
![Hardware Rig Top View](Demo/demo_top_view_1.jpg)

#### 2-DOF SCARA Arm & Probe Assembly — Side View
![2-DOF SCARA Arm Side View](Demo/demo_side_view.jpg)

#### Surface Scanning Over Sample Sheet — Top View
![Surface Scanning Top View](Demo/demo_top_view_2.jpg)

#### Live Bench Test & Dashboard Setup
![Bench Test Setup](Demo/demo_bench_setup.jpg)

#### Team 22 — PCB Cupid Hardware Hackathon 4.0
![Team 22](Demo/demo_team_22.jpg)
