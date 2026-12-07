# DeskDozer AVR firmware

Firmware for the AVR128DB48 Curiosity Nano that drives DeskDozer. It receives a
route of `GO_TO` commands from the ESP32-C3 over UART, follows it with encoder
odometry, shows its state on the LCD and streams its pose back to the ESP32.

## What it does

- **State machine.** `main.c` runs three states from `robot/state.h`:
  - `WAITING` blocks until a complete route packet arrives, then starts the route.
  - `SEEKING` drives to each waypoint, forward or in reverse, whichever needs the
    smaller turn. Arriving at a `CAPTURE` waypoint switches to `PUSHING`.
  - `PUSHING` drives forward only, with its own speed limits, until a `RELEASE`
    waypoint returns it to `SEEKING`.
  - The end of the route returns to `WAITING`.
- **Encoder odometry.** Each wheel encoder interrupts on both edges of one channel
  and samples the other for direction (1220 counts per wheel turn, measured on the
  robot). Every tick, the left and right distances update the pose of the axle
  midpoint (x, y and heading).
- **Control loop.** TCB0 gives a 100 Hz tick. On each tick a proportional
  controller turns in place until the robot faces the waypoint, then drives toward
  it with a bounded heading correction. Speed is proportional to the remaining
  distance and clamped to fixed limits. Wheel PWM (TCA1 split mode, about 15.6 kHz)
  is open loop. Gains and limits live in `src/constants.h`.
- **Abort on timeout or stall.** Every waypoint, seeking or pushing, stops the
  motors and drops the rest of the route if it takes longer than 45 s or the
  encoders show the wheels have nearly stopped for 1.5 s.
- **Route receiver.** Routes arrive on USART2 as a sync marker, a command count and
  9-byte commands. A packet cut short (no byte within 200 ms) is discarded, and the
  receiver searches for the next sync marker.
- **LCD.** The ST7735R display shows one full-screen sprite per state and redraws
  only when the state changes.
- **Pose telemetry.** The AVR sends a 34-byte pose packet to the ESP32 about 5 times
  a second while driving, and again when a route arrives and when each waypoint
  starts and ends. The ESP32 shows it on a live
  browser dashboard.
- **Debug console.** `printf` goes to the Curiosity Nano USB serial port at
  115200 8N1.

## Source layout

| Path | Contents |
| --- | --- |
| `src/main.c` | Setup, 100 Hz timebase, odometry, seek and push controllers, state machine |
| `src/constants.h` | Wheel geometry, tolerances, controller gains, timeouts |
| `src/timebase.h` | 100 Hz tick interface |
| `src/processor/` | CPU clock (`F_CPU`, 4 MHz) |
| `src/motor/` | TB6612FNG PWM and direction outputs, encoder interrupts |
| `src/robot/` | Robot state and the stored route (up to 500 commands) |
| `src/uart/` | USART2 link to the ESP32: route packet parser and pose telemetry ([PROTOCOL.md](src/uart/PROTOCOL.md)) |
| `src/display/` | ST7735R driver on SPI0 and the state sprites |
| `src/debug_uart/` | USART3 `printf` console on the USB serial port |
| `tests/` | Standalone hardware diagnostics with their own Makefile ([tests/README.md](tests/README.md)) |
| `nbproject/`, `Makefile` | MPLAB X project files |

Pin assignments are in [PINOUT.md](PINOUT.md).

## Building

The production image is built with MPLAB X v6.20, XC8 v3.10 and the AVR-Dx DFP
2.4.286.

1. In MPLAB X, choose **File > Open Project** and open the `firmware/` folder.
2. Make sure the project uses XC8 v3.10 and the AVR-Dx_DFP 2.4.286 pack. Install
   the pack from the pack manager if MPLAB X asks for it.
3. Choose **Production > Build Main Project**. The image is
   `dist/default/production/firmware.production.hex`.

Command line builds go through the MPLAB generated `nbproject/Makefile-default.mk`.
It expects variables such as `MP_CC` (the `xc8-cc` path), `MP_CC_DIR` (the folder
that holds `avr-objcopy`) and `DFP_DIR` (the pack folder), which come from
`nbproject/Makefile-local-default.mk` and other files that MPLAB X writes when it
opens the project. Those files are machine specific and not in the repo, so open the
project in MPLAB X once before running `make` in `firmware/`, or pass the variables
on the command line:

```sh
make build \
  MP_CC=/Applications/microchip/xc8/v3.10/bin/xc8-cc \
  MP_CC_DIR=/Applications/microchip/xc8/v3.10/bin \
  DFP_DIR=/Applications/microchip/mplabx/v6.20/packs/Microchip/AVR-Dx_DFP/2.4.286
```

## Flashing

Connect the Curiosity Nano over USB. Either:

- in MPLAB X, choose **Production > Make and Program Device Main Project**, or
- copy `firmware.production.hex` onto the `CURIOSITY` drive the Nano shows over USB.

Open the Nano's USB serial port at 115200 8N1 to see the debug console.

## More detail

- [PINOUT.md](PINOUT.md): every MCU pin the firmware uses
- [src/uart/PROTOCOL.md](src/uart/PROTOCOL.md): route and pose packet formats, controller behavior
- [tests/README.md](tests/README.md): hardware diagnostics for the UART link, IMU, motors and encoders
