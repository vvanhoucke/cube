# Bimanual Robot 3-Cube Juggling & In-Juggle Solver Simulation

![Bimanual robot juggling and solving three Rubik's cubes](cube_juggle_midsolve.gif)

A self-contained C++20 rigid-body physics simulation and interactive WebGL2 3D viewer of a bimanual articulated robot maintaining a continuous 3-cube cascade while physically solving all three scrambled 3x3x3 Rubik's cubes in flight/dwell (inspired by [Ravi Fernando's 3-cube juggling solve](https://www.youtube.com/watch?v=K_gHa2x2OQA)).

Zero external dependencies: standard C++20, POSIX sockets, and vanilla HTML5/WebGL2/JS/CSS.

---

## Quick Start

### Build & Launch Interactive 3D Viewer
```bash
./run_viewer.sh
```
This builds `build/cube_juggle`, starts the embedded HTTP/JSON server on `http://127.0.0.1:8080`, and opens the live WebGL2 viewer in your browser. Pass `--no-open` to skip opening the browser, or `--port <N>` / `PORT=<N>` to choose a port.

### Build, Test & Verify
```bash
make all       # Build build/cube_juggle
make test      # Run C++ unit, physics-integrity, and E2E tests
make verify    # Run C++ tests + HTTP/API/viewer smoke verification
```

### Headless Verification Mode
Run an unthrottled full 3-cube solve and cascade audit directly from the CLI:
```bash
./build/cube_juggle --headless --seed 42 --max-time 480 --post-solve 8.0
```
Outputs the JSON telemetry audit (`all_solved`, `drops`, `multiplexes`, `integrity.passed`, etc.) and exits `0` iff all three cubes are solved with `drops == 0`, `multiplexes == 0`, and `integrity.passed == true`.

#### CLI Options
- `--headless` : Run unthrottled headless solve & audit, then exit
- `--port <N>` : HTTP server port in viewer mode (default: `8080`)
- `--seed <N>` : Deterministic scramble seed (default: `42`)
- `--scramble-moves <N>` : Quarter-turns per cube scramble (default: `20`)
- `--max-time <sec>` : Maximum simulation time in `--headless` mode (default: `480.0`)
- `--post-solve <sec>` : Post-solve cascade verification window in `--headless` mode (default: `8.0`)
- `--paused` : Start viewer simulation paused
- `--web-dir <path>` : Override path to static `web/` assets

---

## Physics, Robot & Controller Summary

- **1000 Hz Rigid-Body Physics (`dt = 0.001 s`)**: Symplectic Euler linear/angular integration with exact quaternion exponential map, 26-cubie OBB-vs-capsule/sphere collision detection, and a 14-iteration Projected Gauss-Seidel (PGS) Coulomb friction impulse solver coupled directly to robot joint compliance (`W = J M^{-1} J^T`) and cube layer DOFs.
- **Articulated Bimanual Robot (36 DOFs)**: Two 7-DOF arms (`shoulder_pitch/roll/yaw`, `elbow_pitch`, `forearm_roll`, `wrist_pitch/yaw`) with damped-least-squares Jacobian IK and two 11-DOF 4-fingered hands (3-DOF Thumb, 3-DOF Index, 3-DOF Middle, 2-DOF Ring).
- **26-Cubie Mechanical Cube & Detent**: Six-axis orthogonal layer interlock (`|theta_other| <= 0.035 rad`), conservative magnetic detent (`-k_mag * sin(4 * theta)`), viscous damping, and impulse-clamped Coulomb stiction. Discrete quarter-turns commit strictly through physical finger contact across `±90°` hysteresis thresholds.
- **Siteswap `3` Cascade & Kociemba Solver**: `T_beat = 0.60 s`, `T_dwell = 0.74 s`, `T_flight = 1.06 s` (`T_empty = 0.46 s` empty-hand safety margin preventing multiplexes). An in-memory Kociemba Two-Phase IDA* solver computes concise HTM solutions decomposed into physical QTM turns executed sequentially across Cubes `0 -> 1 -> 2` while wrist-assisted controlled-spin throws orient target faces for the catching hand.
- **Strict Physics Integrity Auditor**: Verifies free-flight Newton-Euler consistency, linear/angular momentum contact impulse accounting, Coulomb friction cone bounds, zero pose snapping, hand-driven contact turns, and joint/FK alignment every millisecond.

---

## Interactive Viewer Controls & HTTP API

### Viewer Controls
- **Playback**: Play/Pause (`Space`), Single Step (`S` / `.`), Speed (`0.25x`–`8x`), Seed + Scramble/Reset (`R`).
- **Camera**: Left-drag to Orbit, Right-drag or Shift+drag to Pan, Scroll to Zoom, or press `1`–`5` for presets (`Front Cascade`, `Left Hand`, `Right Hand`, `Side`, `Top`).
- **Overlays**: Toggle Contact Force Vectors (`F`), Cube Trajectory Trails (`T`), and Studio Floor Grid (`G`).

### Embedded HTTP/JSON Endpoints (`127.0.0.1:<port>`)
- `GET /`, `GET /style.css`, `GET /viewer.js` — Static WebGL2 viewer assets.
- `GET /api/state` — Latest double-buffered robot, 3 × 26 cubie, sticker, and contact state JSON.
- `GET /api/telemetry` — Cascade counters and physics integrity audit JSON.
- `POST /api/control` — Accepts JSON commands (`play`, `pause`, `step`, `reset`, `set_speed`, `scramble`) and returns `400 Bad Request` on invalid payloads.
