# DeskDozer phone app

The Expo / React Native (TypeScript) app for [DeskDozer](../README.md), a small robot that pushes objects on a
120 × 100 cm board into the layout you choose. You photograph the board, drag each object to its target, and the
app plans every push and sends the route to the robot's ESP32-C3 over Wi-Fi. The
[project website](https://minpark830.github.io/desk-dozer/) runs this app's planner in the browser.

![The Path Planning step in an earlier build of the app: the robot's approach (dashed blue), the push (yellow) and the GO_TO commands for one object](../docs/assets/photos/video-app-poster-660.jpg)

## How it works

1. **Photo.** Take a top-down photo of the board, or pick one from the library.
2. **Find the board.** Three blue tape markers and one red one mark the corners, with red at the bottom right. The
   app finds them and fits a rotated rectangle, which you can adjust by hand if a marker is missed.
3. **Detect objects.** A crop around the board goes to Meta's SAM 3 segmentation model, hosted on Roboflow, which
   returns an outline for each object. The app drops duplicates, shadows, labels on other objects and the tape
   markers, then rotates and crops the photo to the board and maps each outline onto it.
4. **Arrange.** Drag each outline to its target. Drops that leave the board or overlap another object snap back.
   Undo, Redo and Reset work on the arrangement, and objects can be removed from the list.
5. **Plan.** Objects are planned one at a time, nearest to the robot first. For each one, Theta\* plans an approach
   on a 1 cm grid to a staging pose behind the object, treating the robot as its bounding circle. The robot then
   pushes the object in one straight line to its target. The last run into the staging pose and the push itself are
   checked with the full outlines of the robot and the object. The stepper shows each stage: the selected object,
   the configuration grid of blocked cells and the route found.
6. **Preview.** Route Preview animates every push in order and lists the GO_TO waypoints with their CAPTURE and
   RELEASE events. The playback speed is illustrative.
7. **Send.** Enter the ESP32's IP address and press Send to ESP32. The app POSTs the waypoints as JSON to
   `http://<ip>/commands`. The ESP32 checks them and forwards them to the robot's AVR over UART.

## Setup

You need Node.js and either the Expo Go app or the iOS Simulator.

```sh
cd app
npm ci
cp .env.example .env.local
```

Put a Roboflow API key in `.env.local`:

```sh
EXPO_PUBLIC_ROBOFLOW_API_KEY=your-roboflow-api-key
```

Then start the app:

```sh
npm start      # Expo dev server, open it in Expo Go
npm run ios    # or the iOS Simulator
```

Reload the app after changing `.env.local`. The phone and the ESP32 must be on the same Wi-Fi network.

**API key caveat.** Expo embeds every `EXPO_PUBLIC_` value in the app bundle, so anyone with the bundle can read the
key. This is fine for a class demo on your own phone. Before distributing the app, move the SAM 3 call behind a
server that holds the key.

## Code layout

This app does not use Expo Router. `index.ts` registers `App.tsx` as the only screen, and `App.tsx` moves between
steps with its `step` state.

- `App.tsx`: the root screen. It holds all app state and renders each step.
- `src/photo`: table marker detection, SAM 3 object detection and the straightened arrange image.
- `src/planning`: route planning (approach, push and collision tests), the configuration grid, object measurements
  and the preview animation.
- `src/robot`: the GO_TO command list sent to the ESP32.
- `src/components`: screen pieces such as the boundary editor, object editor, lists and buttons.
- `src`: constants, geometry helpers, table axes and shared types used across the folders above.

The website bundles `src/constants.ts`, `src/geometry.ts`, `src/tableCoordinates.ts` and most of `src/planning` and
`src/robot` through `docs/tools/planner-entry.ts`. After changing any of them, rebuild `docs/js/vendor/planner.js`
with the command at the top of that file.

## Checks

```sh
npx tsc --noEmit
npm run lint
npm run format:check
npx expo export --platform ios
```

## Known limitations

- **No perspective correction.** The board is found as a rotated rectangle, so the photo must be taken from
  directly above. A tilted photo distorts positions and sizes.
- **No robot status in the app.** After Send the app does not hear from the robot. Its live pose is on the ESP32's
  `/dashboard` page in a browser.
- **One order, one push heading.** Objects are planned nearest first and each is pushed in a single straight line.
  The app does not try other orders or headings when a route is not found, so move a target and plan again.
