# AI Explorer Pro: Autonomous Maze Robot

**An ESP8266 robot that maps its surroundings with ultrasonic sensors, solves mazes with a micromouse-style flood-fill algorithm, and can also be driven by a local LLM over MQTT.**

[![CI](https://github.com/chereches-tudor-30126/esp8266-ai-maze-robot/actions/workflows/ci.yml/badge.svg)](https://github.com/chereches-tudor-30126/esp8266-ai-maze-robot/actions/workflows/ci.yml)

<p align="center"><img src="media/maze_solver_ui.png" alt="Maze solver page of the web UI" width="360"></p>
<p align="center"><em>Maze solver page of the built-in web UI: explored map, exit (red), robot pose and timings.<br>Rendered from a simulated 4x4 run of the solver, not a hardware capture.</em></p>

## What it does

| Mode | Description |
|---|---|
| **Manual** | Drive from a built-in web page (phone or laptop). |
| **Calibration** | Linear-regression-calibrated distance readout, plus buttons to tune the motion model. |
| **360° mapping** | One servo sweep + a fixed rear sensor give a full 360° scan, drawn live on an HTML5 canvas with polar→Cartesian conversion and snap-to-wall cleanup. |
| **Maze solver** | Flood-fill exploration, proof of the shortest route, then a **turn-optimised speed run**. Live map in the browser. |
| **Reactive (baseline)** | "Stop & Look" obstacle avoidance without a map, kept for comparison. |
| **AI Simple / AI 360°** | A local LLM served by [Ollama](https://ollama.com) receives sensor data over MQTT and answers with a motor command. |

## Architecture

```
┌─────────────────────────── ROBOT (ESP8266 / Wemos D1 Mini) ──────────────────────────┐
│  2x HC-SR04 (front on servo turret, rear fixed) · motor driver · Wi-Fi                │
│  Firmware (C++/Arduino): web UI (port 80) · MQTT client · maze solver · reactive mode │
└───────────────┬───────────────────────────────────────────────────────┬───────────────┘
                │ HTTP (browser: control, live map)                      │ MQTT
                ▼                                                        ▼
          phone / laptop                                           MQTT broker
                                                                         │
                                                                         ▼
                                          Python bridge (paho-mqtt) ──► Ollama (local LLM)
```

## The maze solver

The autonomous mode follows the classic competition recipe, implemented in a hardware-independent header ([`include/maze_solver.h`](include/maze_solver.h)):

1. **Search**: flood fill over the walls discovered so far, treating unknown edges as open. If the exit is unknown, the robot heads for the nearest unvisited *boundary* cell (an exit can only be in the outer wall).
2. **Refine**: after finding the exit, explore only cells that could still shorten the route, until the shortest known route is provably the shortest possible.
3. **Return** to the start over known passages.
4. **Speed run**: a time-weighted search over `(cell, heading)` states picks the path with the lowest *time* (turns are expensive for a stop-and-turn robot), and consecutive forward moves are merged into one continuous drive.

Verified on a PC against thousands of random mazes (assertions on every maze: exit reached, never through a wall, known shortest route = true shortest route, valid speed-run path). In the time model used for the tests, the speed run is **3x to 9x faster** than the exploration run and within 1 to 8 % of the best path in the whole maze. Full results, model and honest caveats: [docs/maze-solver.md](docs/maze-solver.md).

```bash
g++ -std=c++11 -O2 -Wall -Wextra -I include test/host/test_maze_solver.cpp -o test_maze && ./test_maze
```

## Sensing highlights

- **Linear calibration** from measurements at known distances: `true = 1.073 * raw - 1.807` cm.
- **Olympic median filter** (5 pings, sorted, middle value) to reject echo spikes.
- **Anti-crosstalk delay** (60 ms between the two sensors) so one sensor never hears the other's burst.
- **Wall-ahead position reset**: with no encoders, every wall measurement re-registers the robot inside its cell.

Details: [docs/sensing-and-mapping.md](docs/sensing-and-mapping.md).

## Quick start

```bash
git clone https://github.com/chereches-tudor-30126/esp8266-ai-maze-robot.git
cd esp8266-ai-maze-robot

cp include/secrets.example.h include/secrets.h     # then edit Wi-Fi and MQTT settings
# review include/config.h: maze size, cell size, motion times
pio run --target upload                            # PlatformIO
```

Then open `http://<robot-ip>` (the IP is printed by the bridge, or visible in your hotspot's device list). For the AI modes:

```bash
pip install -r bridge/requirements.txt
ollama pull mistral
python bridge/ai_bridge.py --model mistral --host <broker> --port <port>
```

Full setup, wiring and first-run checklist: [docs/hardware-and-setup.md](docs/hardware-and-setup.md). MQTT topics, payloads and Ollama: [docs/mqtt-and-llm.md](docs/mqtt-and-llm.md).

## Repository structure

```
.
├── src/main.cpp                  # firmware: web UI, MQTT, sensing, modes, maze controller
├── include/
│   ├── config.h                  # pins and tunables (maze size, motion times, thresholds)
│   ├── secrets.example.h         # copy to secrets.h (git-ignored)
│   └── maze_solver.h             # flood fill + speed-run planner (no Arduino dependency)
├── bridge/                       # Python MQTT <-> Ollama bridge (+ offline tests)
├── test/host/                    # PC simulation of the solver on random mazes
├── docs/                         # maze solver, sensing/mapping, MQTT/LLM, hardware/setup
├── media/                        # photos, GIFs, screenshots
└── platformio.ini
```

## Limitations and next steps

- Motion is **open-loop** (timed), so the maze solver depends on careful calibration of the `TIME_*` constants (the defaults are estimates); wheel encoders and/or an IMU are the natural next upgrade.
- Walls are detected from a single median reading per side.
- Speed run uses the same motor speed as exploration; competition-grade runs would add acceleration profiles, diagonal moves and curved turns.
- LLM modes are an experiment: latency and occasional invalid answers are handled by validation and a safe `stop`, but they do not plan.

## Tech

C++ (Arduino framework, PlatformIO) · ESP8266 · HC-SR04 · MQTT (PubSubClient / paho-mqtt) · Ollama · Python · HTML5 Canvas · BFS flood fill · SPFA / Dijkstra

## License

MIT, see [LICENSE](LICENSE).

Author: **Tudor-Mihai Chereches**, Automation and Applied Informatics, Technical University of Cluj-Napoca (TUC-N).
