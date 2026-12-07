# ESP32-C3 Wi-Fi bridge

This Arduino sketch runs on a SparkFun Pro Micro ESP32-C3 and links the phone app to the AVR128DB48 robot controller.

- It takes a route from the app as JSON over HTTP, checks every command, and forwards it to the AVR as a binary packet over UART.
- It reads pose telemetry packets from the AVR and serves the latest pose at `/pose` and on a live browser dashboard at `/dashboard`.

| File | Purpose |
| --- | --- |
| `WebServer.ino` | HTTP server, route validation, UART packet framing and pose parsing |
| `dashboard_html.h` | The live dashboard page, stored in flash |
| `secrets.example.h` | Template for your Wi-Fi credentials |
| `secrets.h` | Your Wi-Fi credentials. You create it, and git ignores it |

## Setup

1. Copy `secrets.example.h` to `secrets.h` in this folder.
2. In `secrets.h`, set `WIFI_SSID` and `WIFI_PASSWORD` for a 2.4 GHz network. The sketch stops with a compile error if `secrets.h` is missing.

The board does not host its own access point. The phone and the ESP32 must join the same network, and that network must let devices reach each other.

## Build and flash

The sketch needs only the Arduino ESP32 core (`esp32:esp32` from Espressif). Wi-Fi, WebServer, ESPmDNS and cJSON all ship with the core, so there are no extra libraries to install. It was last compiled with core 3.3.12, with no warnings at `--warnings all`.

**Arduino IDE 2.** Install the "esp32 by Espressif Systems" core in Boards Manager, select **SparkFun Pro Micro - ESP32C3**, open `WebServer/WebServer.ino`, and upload.

**arduino-cli.** From the repository root:

```sh
arduino-cli core install esp32:esp32
arduino-cli compile --fqbn esp32:esp32:sparkfun_pro_micro_esp32c3 WebServer
arduino-cli upload  --fqbn esp32:esp32:sparkfun_pro_micro_esp32c3 -p <serial-port> WebServer
arduino-cli monitor -p <serial-port> -c baudrate=115200
```

After boot, the USB serial monitor (115200 baud) prints the IP address and the mDNS address.

## Network behavior

- **Address.** The board registers the mDNS name `deskdozer`, so a browser on the same network can open `http://deskdozer.local/`. Some networks block mDNS, so the IP address printed on the serial monitor is the fallback. The phone app's Route Preview screen asks for that IPv4 address.
- **Connecting.** If Wi-Fi has not connected within 20 seconds of boot, the board restarts and tries again. After it connects, it reconnects on its own if the network drops.
- **No authentication.** Anyone on the network can call these endpoints. Use a network you trust.

## HTTP endpoints

| Method and path | What it does |
| --- | --- |
| `GET /` | Redirects (302) to `/dashboard` |
| `GET /dashboard` | Live pose page. It polls `/pose` every 100 ms |
| `GET /pose` | Latest pose from the AVR as JSON |
| `POST /commands` | Validates a route and forwards it to the AVR |
| `POST /motion-test` | Debug builds only. Sends a fixed two-target route |

Any other path or method returns `404` with `{"error":"Not found"}`.

### POST /commands

Send the route as JSON with `Content-Type: application/json`. A form content type such as `application/x-www-form-urlencoded`, which is the curl default for `-d`, is parsed as form fields and is rejected.

```json
{"commands":[{"xCm":40.0,"yCm":30.0,"eventType":1},{"xCm":80.0,"yCm":30.0,"eventType":2}]}
```

- `commands` holds 1 to 500 GO_TO commands, in order. 500 matches `PATH_CAPACITY` in the AVR firmware.
- `xCm` and `yCm` are the target for the robot's center in board centimeters, origin top left, X right, Y down. Each must be a finite number that fits in a 32-bit float.
- `eventType` is `0` (NONE), `1` (CAPTURE: start pushing the object after arrival) or `2` (RELEASE: stop pushing after arrival).

Every command is checked before any byte goes to the AVR, so a bad request never sends a partial route.

| Status | Body | Meaning |
| --- | --- | --- |
| `200` | `{"forwarded":N}` | The packet was written and the UART flushed. This does not confirm that the AVR accepted the route. |
| `400` | Plain text | The body is not a `commands` array, the count is out of range, or a command has a bad field |
| `409` | `{"error":"..."}` | The robot is still running a route, so the new route was not sent |

**When 409 is returned.** The AVR reads a new route only while it is idle in WAITING. While it runs a route it does not read the UART, so a route sent then would be lost. During a route it sends a pose about every 200 ms with operation SEEKING or PUSHING. When the route ends it redraws its LCD, sends one WAITING pose right before it starts listening, and then goes quiet until the next route. So the bridge returns 409 only when the latest pose is fresh (under 1 second old) and its operation is not WAITING. If no pose has arrived since the ESP32 booted, or the latest pose is stale, the AVR is most likely waiting and the route is sent. A route sent in the few milliseconds after another route, before the AVR's first SEEKING pose comes back, is not caught by this check.

Example:

```sh
curl -X POST http://deskdozer.local/commands \
  -H 'Content-Type: application/json' \
  -d '{"commands":[{"xCm":40,"yCm":30,"eventType":0}]}'
```

This drives the robot.

### GET /pose

Returns `503` with `{"error":"No AVR pose received yet"}` until the first valid pose packet arrives. After that it returns `200`:

```json
{"xCm":30.000,"yCm":32.000,"headingRad":0.00000,"goal":null,"sequence":12,"operation":0,"ageMs":250,"stale":false}
```

- `goal` is `null`, or `{"index":0,"xCm":...,"yCm":...,"headingRad":...}` for the active GO_TO command. `index` is zero based.
- `operation` is `0` WAITING, `1` SEEKING or `2` PUSHING.
- `stale` is `true` when the last pose is more than 1 second old. This is normal while the robot waits for a route, because the AVR sends nothing then. The dashboard shows that case as "Idle, waiting for a route".
- The pose comes from wheel encoder odometry, so it drifts with wheel slip.

### POST /motion-test (debug builds only)

This endpoint is not compiled by default. To enable it, uncomment `#define DESKDOZER_DEBUG_ENDPOINTS` near the top of `WebServer.ino`. It sends `GO_TO(83, 35)` and then `GO_TO(83, 73)` with no events, and makes the robot drive. The targets assume the AVR's starting pose estimate of (30, 32) cm, so reset the AVR before repeating the test. It returns the same `409` as `/commands` while a route is running, and otherwise `{"forwarded":2}`.

## UART link to the AVR

The bridge uses `Serial1` at 115200 baud, 8 data bits, no parity, 1 stop bit (8N1), on the board's default `TX` and `RX` pins.

| ESP32-C3 pin | AVR128DB48 Curiosity Nano pin | Carries |
| --- | --- | --- |
| GPIO21 (`TX`) | PF5 (USART2 RX, ALT1 route) | Route packets to the AVR |
| GPIO20 (`RX`) | PF4 (USART2 TX, ALT1 route) | Pose telemetry from the AVR |
| GND | GND | Shared ground |

[firmware/PINOUT.md](../firmware/PINOUT.md) has the full AVR pin map.

Packet formats, all little endian. [firmware/src/uart/PROTOCOL.md](../firmware/src/uart/PROTOCOL.md) has the details.

- **Route, ESP32 to AVR.** Sync `A5 5A C3 3D`, a `uint16` command count, then 9 bytes per command: `float32 xCm`, `float32 yCm`, `uint8 eventType`.
- **Pose, AVR to ESP32.** Sync `D6 6D 54`, version `02`, then 30 bytes: `uint16 sequence`, `float32` x, y and heading, `uint16 goalIndex` (65535 for no goal), `float32` goal x, y and heading, `uint8 operation`, and an XOR checksum of the payload. The bridge also accepts the older version 1 packet.
