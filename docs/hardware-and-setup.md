# Hardware and setup

## Bill of materials

| Part | Notes |
|---|---|
| Wemos D1 Mini (ESP8266, 80 MHz, Wi-Fi 2.4 GHz only) | main controller |
| 2 x HC-SR04 ultrasonic sensors | front sensor on the turret, rear sensor fixed |
| Hobby servo | turret for the front sonar (pulse range 470-2400 µs configured) |
| 4-channel PWM motor driver + 2 DC motors | differential drive |
| Battery pack | motion timing depends on battery level; recalibrate when it changes |

## Pinout (`include/config.h`)

| Function | GPIO |
|---|---|
| Driver enable | 16 |
| Motor inputs IN1 / IN2 / IN3 / IN4 | 2 / 14 / 12 / 13 |
| Front sonar TRIG / ECHO | 15 / 5 |
| Servo | 4 |
| Rear sonar TRIG / ECHO | 0 / 3 |

**GPIO3 is the UART RX pin.** Because the rear sonar echo uses it, `Serial` is never started. Diagnostics go through the web UI and the `robot/status` MQTT topic.

## Wi-Fi

The ESP8266 supports **2.4 GHz only**. A phone hotspot works well: enable *Maximise compatibility* / set the band to 2.4 GHz on iPhone, or *Band: 2.4 GHz* on Android.

## Build and upload

1. Install [PlatformIO](https://platformio.org/install) (VS Code extension or CLI).
2. Copy the credentials template and edit it (the real file is git-ignored):
   ```bash
   cp include/secrets.example.h include/secrets.h
   ```
3. Review `include/config.h` (maze size, cell size, motion times).
4. Upload:
   ```bash
   pio run --target upload
   # several serial devices?  pio run --target upload --upload-port COM4
   ```

## Finding the robot's IP

- Run the Python bridge: it prints `[ROBOT] status: {"ip": "..."}` (published on connect), or
- open the hotspot's connected-devices list, or
- `arp -a` on the laptop connected to the same hotspot.

Open `http://<ip>` in a browser.

## Web UI tour

| Control | What it does |
|---|---|
| Arrow pad + stop | direct manual driving |
| CALIBRATE | reads front and rear distance from the neutral turret position |
| MAPPING | 360° scan on a canvas from 5 selectable start positions |
| MAZE SOLVER | flood-fill exploration and speed run; live map, phase and timings |
| REACTIVE MODE | Stop & Look obstacle avoidance (baseline, no map) |
| AI SIMPLE / AI 360° | commands from the local LLM through MQTT |
| 1 CELL / TURN 90° / TURN 180° | one-shot motion primitives to tune `TIME_*` constants |

## First-run checklist

1. Manual: arrows move the robot as expected, STOP stops it.
2. CALIBRATE with a wall at a known distance: readings within ~1 cm.
3. 1 CELL / TURN 90° / TURN 180°: tune until exact (see [maze-solver.md](maze-solver.md#calibrating-for-your-robot)).
4. MAZE SOLVER in a 2x2 or 3x3 test maze before the full one.
5. AI modes: start Ollama and the bridge first, then press the button; the terminal should print the sensor payload and the command.
