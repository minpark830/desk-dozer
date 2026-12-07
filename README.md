# DeskDozer

A small two-wheel robot that pushes objects across a work area into a layout you choose on your phone. You take a photo, drag each object to where it should go, and the phone plans a collision-free route for the robot. The robot then drives to each object and pushes it into place.

DeskDozer was built by a team of three in 40 days, from proposal to final build, for ESE 5190 at the University of Pennsylvania in Fall 2026. I was the project lead and system integrator. The system combines a React Native app with cloud object segmentation and a grid planner, an ESP32 Wi-Fi bridge, and bare-metal, register-level C firmware on an 8-bit AVR128DB48 microcontroller.

**[Project website](https://minpark830.github.io/desk-dozer/)** · **[Demo: two-object push](https://www.youtube.com/watch?v=q12KEWNQSCA)** · **[Demo: phone app](https://www.youtube.com/watch?v=w0UQLZMr3Ac)** · **[Development log](DEVELOPMENT_LOG.md)**

[![Frame from the two-object push demo. Click to watch on YouTube.](docs/assets/photos/video-push-poster-1280.jpg)](https://www.youtube.com/watch?v=q12KEWNQSCA)

## How it works

```mermaid
flowchart LR
    phone["Phone app<br/>photo, drag, plan"] -- "HTTPS photo crop" --> sam["SAM 3<br/>(Roboflow)"]
    sam -- "object outlines" --> phone
    phone -- "Wi-Fi HTTP<br/>JSON route" --> esp["ESP32-C3<br/>bridge"]
    esp -- "UART 115200<br/>route packet" --> avr["AVR128DB48<br/>odometry, control"]
    avr -- "pose ~5 Hz" --> esp
    esp -- "live dashboard" --> browser["Browser"]
    avr --> drv["TB6612FNG<br/>2 gear motors"]
    enc["Wheel encoders"] --> avr
    avr --> lcd["ST7735R LCD"]
```

1. **Find the board.** The phone app takes a photo of the work area and finds three blue tape markers and one red one, which mark the 120 × 100 cm board.
2. **Detect.** A crop around the board goes to Meta's SAM 3 segmentation model, hosted on Roboflow, which returns an outline for each object. The app filters out duplicates, shadows and the tape markers. It then rotates and crops the photo to the board and maps each outline onto it.
3. **Arrange.** The user drags each outline to its target. Drops that leave the board or overlap another object snap back.
4. **Plan.** Objects are planned one at a time, nearest to the robot first. If the nearest one has no route, the app tries the others in order before giving up, so the result is the same on every run. For each object, Theta\* plans an approach on a 1 cm grid, treating the robot as its bounding circle. The final run into position behind the object, and the straight push itself, are checked with the full outlines of the robot and the object every 0.25 cm and 3°.
5. **Send.** The route becomes a list of GO_TO waypoints marked with CAPTURE and RELEASE events. The app POSTs it as JSON to the ESP32-C3, which validates every field and frames a binary packet for the AVR over UART at 115200 baud.
6. **Drive and push.** The AVR follows the waypoints with encoder odometry and a 100 Hz turn-then-drive controller with heading correction. It changes state at each CAPTURE and RELEASE and shows the current state on its LCD. It also reports its pose about 5 times a second, which the ESP32 shows on a live browser dashboard.

## My role

- **Project lead and integration.** I led DeskDozer from the proposal to the final build, and brought the phone app, the ESP32 bridge and the AVR firmware together into one working system.
- **Requirements and architecture.** I wrote the proposal:
  - 13 software and 13 hardware requirements, each with a measurable validation test
  - the power budget, the interface map and the system block diagram

  I also wrote the MVP report.
- **3D CAD and the phone app.** I did the 3D CAD together with Partner 1, and worked on the phone app with Partner 2.
- **Prototype AVR firmware (Sprints 1 and 2).** Register-level C on the AVR128DB48, developed on a separate branch of the course repository. It was not merged into the final build and is not part of this snapshot. It included:
  - 20 kHz PWM, quadrature encoder decoding and a PI speed controller for each wheel
  - a cliff brake inside the ADC interrupt, so it works even when the main loop is stuck
  - gyro bias calibration, encoder plus gyro odometry, an A\* planner on an occupancy grid and a waypoint follower
  - a task packet with a checksum and ACK/NAK replies
  - host tests: C test suites run under AddressSanitizer and UndefinedBehaviorSanitizer, Python tests, and 500 simulated motor step responses
  - hardware checks on a bare Curiosity Nano: at idle, 6146 control periods fell between 9.980 and 10.018 ms, and 100 of 100 valid packets were ACKed within 13.9 ms

## Team

| Member      | Contributions                                                                                                                                             |
| ----------- | --------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Minwoo Park | Project lead and system integration, requirements and architecture, prototype AVR firmware and tests, 3D CAD (with Partner 1), phone app (with Partner 2) |
| Partner 1   | 3D CAD (with Minwoo), the LCD state screens, heading correction while driving                                                                             |
| Partner 2   | Phone app and its route planner (with Minwoo), the ESP32 Wi-Fi bridge, the GO_TO control firmware                                                         |

This repository is a snapshot of the team's course repository, imported as a single commit. Its git history does not show who wrote each part, so see the table above.

## Hardware

| Part                                         | Role                                                                                     |
| -------------------------------------------- | ---------------------------------------------------------------------------------------- |
| AVR128DB48 Curiosity Nano                    | Main controller. Runs odometry, motion control, the state machine and the display at 4 MHz |
| SparkFun Pro Micro ESP32-C3                  | Wi-Fi bridge. An HTTP server that validates routes, frames UART packets and hosts the dashboard |
| TB6612FNG dual H-bridge                      | Drives both motors from 15.6 kHz PWM on TCA1                                             |
| JGA25 gear motors with Hall encoders         | Drive. 1220 counts per wheel turn, measured over five turns of each wheel                |
| 1.8" ST7735R LCD (SPI)                       | Shows one full-screen image for each robot state                                         |
| 4 × AA pack and 9 V battery                  | Motor supply and logic supply                                                            |
| Printed shell and blade                      | A white shell with a window for the LCD, and a flat blade with angled wings              |
| LSM6DSOX IMU and an ultrasonic module        | Fitted, but not used by the final firmware                                               |

The pin map is in [firmware/PINOUT.md](firmware/PINOUT.md), and the UART route and telemetry formats are in [firmware/src/uart/PROTOCOL.md](firmware/src/uart/PROTOCOL.md).

## Repository layout

| Path                      | Contents                                                                              |
| ------------------------- | ------------------------------------------------------------------------------------- |
| [firmware/](firmware/)    | AVR128DB48 firmware in bare-metal C (an MPLAB X project), with on-target diagnostics in `firmware/tests` |
| [WebServer/](WebServer/)  | ESP32-C3 Arduino sketch: HTTP route upload, UART bridge, pose telemetry and the live dashboard |
| [app/](app/)              | Expo / React Native (TypeScript) phone app: marker detection, SAM 3, the planner and the upload |
| [docs/](docs/)            | The project website (GitHub Pages). Its interactive planner runs the app's own planner code, bundled for the browser |
| [DEVELOPMENT_LOG.md](DEVELOPMENT_LOG.md) | The original proposal, both sprint reviews and the MVP report                 |

## Build and run

**Firmware.** Open `firmware/` in MPLAB X v6.20 with XC8 v3.10 and the AVR-Dx DFP 2.4.286, then build and flash the Curiosity Nano over USB. [firmware/README.md](firmware/README.md) covers the command-line build. The production image builds with no warnings and uses 49.3 % of flash and 56.4 % of RAM. The diagnostics in `firmware/tests` build with `make -C firmware/tests`, and [firmware/tests/README.md](firmware/tests/README.md) describes them.

**ESP32 bridge.** Copy `WebServer/secrets.example.h` to `WebServer/secrets.h` and enter your Wi-Fi name and password. Git ignores `secrets.h`. Then build and flash `WebServer/WebServer.ino` with the Arduino ESP32 core. The bridge answers at `http://deskdozer.local/`, which redirects to the dashboard. It serves:

- `POST /commands`, which takes a route. It answers 409 while the robot is still running the previous route.
- `GET /pose`, which returns the latest pose
- `GET /dashboard`, the live dashboard

[WebServer/README.md](WebServer/README.md) has the details.

**Phone app.**

```sh
cd app
npm ci
cp .env.example .env.local   # add your Roboflow API key for SAM 3
npm start                    # or: npm run ios
```

On the Route Preview screen, enter the ESP32's IP address and press Send to ESP32. The Roboflow key is embedded in the app bundle, so the detection call should move behind a server before the app is distributed.

**Website.** GitHub Pages serves `docs/` from `main /docs`. After editing a file in `docs/partials`, run `node docs/tools/assemble.mjs` to rebuild `docs/index.html`.

## Final Report

### 1. Video

- [Two-object push](https://www.youtube.com/watch?v=q12KEWNQSCA): the robot, with its shell off, moves a paper cup and then a small white cup across a floor work area marked with tape.
- [Phone app](https://www.youtube.com/watch?v=w0UQLZMr3Ac): a screen recording of the app. It shows the photo of the work area, the planned routes with the GO_TO command list, and the send step.

### 2. Images

| Finished robot | Open build |
| --- | --- |
| <img src="docs/assets/photos/shell-top-tight-1200.jpg" alt="Finished robot in its printed shell, top view, with the LCD showing the WAITING screen" width="380" /> | <img src="docs/assets/photos/build-top-rot-1133.jpg" alt="Open build from above, showing the breadboard with the Curiosity Nano and ESP32-C3, the supply board and the battery pack" width="380" /> |
| **Blade, front view** | **Phone app, planned routes** |
| <img src="docs/assets/photos/build-three-quarter-1200.jpg" alt="Open build from the front right, showing the blade with angled wings, a wheel and the LCD" width="380" /> | <img src="docs/assets/photos/video-app-poster-660.jpg" alt="The app's path planning screen, with the approach route in blue and the push in yellow" width="180" /> |

### 3. Results

The demo video shows the full pipeline moving two objects in sequence. The demos run on a floor work area marked with tape, not on a desk, and the final build has no cliff sensors.

The design changed a lot after the proposal:

- **Planning** moved from the AVR to the phone. The app uses a 1 cm grid, where the proposal used 50 mm cells.
- **Objects** are found by SAM 3 and dragged into place, instead of being tapped one at a time.
- **Pushes** are one straight segment per object, instead of up to two.
- **Localization** uses the wheel encoders only.
- **Sensors and controls** were cut from the final build. The cliff sensors, the blade force sensor, gyro fusion, the STOP button and the per-wheel PI loop were all left out. That prototype firmware stayed on its branch.

We did not run the proposal's formal validation trials on the final build. Of the 26 requirements, 3 are partly met, 13 are built but were not measured, 3 are not met and 7 were descoped with the cut sensors. Each row below gives the measured result where one exists.

#### 3.1 Software Requirements Specification (SRS) Results

| ID | Requirement | Status | Evidence |
| -- | ----------- | ------ | -------- |
| SRS-01 | Control task every 10 ms ± 1 ms | Not measured | The final firmware runs control from a 100 Hz timer tick. The prototype firmware held 6146 idle periods between 9.980 and 10.018 ms on a bare Nano. Timing during a run was not captured. |
| SRS-02 | Each wheel within ±10 % of commanded speed in 300 ms | Not met | Wheel speed is set open loop from PWM duty. The prototype PI loop settled in at most 280 ms with at most 6 % overshoot over 500 simulated steps, but it was not merged. |
| SRS-03 | 500 mm drive within 15 mm, 90° turn within ±5° | Not measured | The controller stops when odometry puts the robot within 5 mm of a CAPTURE or push target (10 mm for other waypoints) and within 0.1 rad (5.7°) of the heading. That heading tolerance is looser than the ±5° spec. No ruler trials were recorded. |
| SRS-04 | Object positions within 30 mm, destinations within 20 mm | Not measured | SAM 3 detection and drag-to-place are built. The photo is rotated and cropped but not perspective-corrected, so accuracy depends on shooting from straight above. |
| SRS-05 | Planner answers within 2 s | Not measured | Planning now runs on the phone. At the MVP, the earlier planner's slowest searches over 40 random layouts were 0.9, 1.2 and 3.3 s for 1, 2 and 3 objects, so the 3-object case failed. The final planner was not benchmarked. |
| SRS-06 | Flag blade contact within 100 ms | Descoped | No blade force sensor in the final build. |
| SRS-07 | Short brake within 5 ms of a cliff | Descoped | No cliff sensors in the final build. The interrupt-driven brake exists only in the prototype firmware. |
| SRS-08 | Four blocks placed in 8 of 10 trials, then return HOME | Partial | The demo shows two objects pushed in sequence. Return to HOME was not built, and no 10-trial run was recorded. |
| SRS-09 | ACK/NAK for every task packet | Not met | The final route upload checks sync bytes and value ranges, but has no checksum and sends no reply. The prototype firmware ACKed 100 of 100 valid packets within 13.9 ms and NAKed 20 of 20 corrupted ones over USB. |
| SRS-10 | App shows robot state within 1 s | Partial | The robot shows its state on its LCD, and the ESP32 dashboard shows pose and state by polling every 100 ms. The phone app does not show status. Latency was not measured. |
| SRS-11 | Stop on overload or stall within 600 ms | Partial | While seeking or pushing, the robot stops and abandons the route if fewer than 20 encoder counts occur in any 1.5 s window, or if a waypoint takes over 45 s. The push check is new and untested on the robot. There is no force-based overload detection, and a stall takes up to 1.5 s to detect, not 600 ms. |
| SRS-12 | STOP button brakes within 100 ms | Descoped | No button input in the final build. |
| SRS-13 | Status packet at least every 500 ms during a run | Not measured | During a run, the AVR sends a 34-byte pose packet with an XOR checksum about every 200 ms. It sends none while waiting for a route. |

#### 3.2 Hardware Requirements Specification (HRS) Results

| ID | Requirement | Status | Evidence |
| -- | ----------- | ------ | -------- |
| HRS-01 | Drive at 100 mm/s or faster | Not met | The final firmware caps travel at 40 mm/s, and its full-duty speed was not measured. The MVP robot, which used different motors, averaged 150 mm/s over five stopwatch runs of 1 m. |
| HRS-02 | Push at 60 mm/s or faster | Not measured | The firmware caps pushing at 70 mm/s. |
| HRS-03 | Cliff lead distance of at least 35 mm | Descoped | No cliff sensors. |
| HRS-04 | Blade 160 × 45 mm, gap of 3 mm or less | Not measured | The final blade is a flat printed plate with angled wings. |
| HRS-05 | Blade force readings separate from 0 to 5 N | Descoped | No force sensor. |
| HRS-06 | Forward distance within ±15 mm | Descoped | An ultrasonic module is mounted in the blade but not read. |
| HRS-07 | Heading drift of 1° or less in 30 s | Descoped | The IMU was wired and checked with a standalone diagnostic, but is not used for heading. |
| HRS-08 | 99 of 100 packets delivered at 3 m | Not measured | Routes were delivered over Wi-Fi in the demos. At the MVP, a logic analyzer confirmed 8.68 µs bits on the UART line, which matches 115200 baud. |
| HRS-09 | 5 V rail within 4.75 to 5.25 V | Not measured | Power changed to a 4 × AA motor pack and a 9 V logic battery. |
| HRS-10 | Motors off during reset and boot | Not measured | |
| HRS-11 | 30 minutes without a brownout | Not measured | |
| HRS-12 | Fits in 165 × 220 × 110 mm | Not measured | |
| HRS-13 | Weighs 1.0 kg or less | Not measured | |

#### 3.3 Bench measurements

- **Encoder resolution.** Five turns of each output wheel gave 6154 and 6041 counts, or 1231 and 1208 per turn. The firmware uses 1220. The datasheet implied 816, which did not match the installed motors.
- **Motor PWM.** At the MVP, a logic analyzer measured a 64.05 µs period against the expected 64.0 µs (15.6 kHz), with a high time of 255 of 256 counts at full duty.
- **Memory.** The production firmware uses 49.3 % of flash and 56.4 % of RAM. It also compiles with no warnings when `-Wextra` is added to the project's `-Wall`.

### 4. Conclusion

**What we learned.**

- **Put the computation where the memory is.** A 1 cm grid over the 120 × 100 cm board has 12,000 cells, which is at least 12 KB at one byte per cell before any search state. The AVR has 16 KB of RAM, and the route buffers in the final firmware already take 9 KB. Running the planner on the phone also let the website use the exact same planner code.
- **Measure instead of trusting the datasheet.** The encoder count per wheel turn came out at 1220, not the 816 the datasheet implied. That difference would have scaled every odometry distance.
- **Bring up one peripheral at a time, and make the system observable.** In the final week we brought up the motors, the encoders, the IMU and then the ESP32 link on their own. We then added pose telemetry and a live dashboard to debug the whole system.

Hardware delays set the schedule. The motors and IR sensor arrived late and had to be reordered, and the blade was not printed in time for the MVP demo.

**Next steps.** In order of priority:

1. Merge the prototype safety firmware: the cliff brake, contact and overload sensing, and the STOP button.
2. Close the wheel-speed loop and fuse the gyro into the heading.
3. Add a checksum and ACK to the route upload.
4. Correct perspective in the photo.
5. Show robot status in the app.
6. Run the formal SRS and HRS trials, and test the new push stall check on the robot.

## References

- Microchip [AVR128DB48](https://www.microchip.com/en-us/product/AVR128DB48) datasheet, MPLAB X IDE and XC8 compiler
- [TB6612FNG motor driver breakout](https://www.adafruit.com/product/2448) and [1.8" ST7735R display](https://www.adafruit.com/product/358), Adafruit
- A. Nash, K. Daniel, S. Koenig and A. Felner, "Theta\*: Any-Angle Path Planning on Grids," AAAI 2007
- Meta SAM 3 (Segment Anything with Concepts), used through [Roboflow](https://roboflow.com)'s hosted API
- [Expo](https://expo.dev) and React Native, [Arduino ESP32 core](https://github.com/espressif/arduino-esp32), [cJSON](https://github.com/DaveGamble/cJSON), [three.js](https://threejs.org) (MIT, vendored in `docs/vendor`)

## License

The code is released under the [MIT license](LICENSE). The robot's LCD state screens show Powerpuff Girls characters as noncommercial fan art for a student project. The characters belong to their rights holders, are not covered by the MIT license, and this project is not affiliated with or endorsed by them.
