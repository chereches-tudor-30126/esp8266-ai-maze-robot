# MQTT and local-LLM control

## MQTT in one paragraph

MQTT is a lightweight publish/subscribe protocol for IoT. Clients never talk to each other directly: they connect to a **broker**, **publish** messages to **topics** and **subscribe** to the topics they care about. Payloads here are small JSON documents.

## Topics

| Topic | Publisher | Payload |
|---|---|---|
| `robot/sensors` | ESP8266 | `{"front":45.3,"back":120.7}` (AI Simple) or `{"scan":[d0,d30,d60,d90,d120,d150,d180]}` (AI 360) |
| `robot/command` | Python bridge | `{"action":"forward","reason":"front is free"}` with `action` in `forward`, `backward`, `left`, `right`, `stop` |
| `robot/status` | ESP8266 (retained) | `{"ip":"192.168.x.x"}`, sent on connect so you can find the robot's web UI without a serial port |

Broker host, port and credentials are in `include/secrets.h` (robot) and in the bridge's environment variables or arguments.

## Data flow in the two AI modes

```
ESP8266                     Broker                    Python bridge            Ollama (local LLM)
  scan sensors  ── robot/sensors ──►  ───────────────►  build prompt  ───────►  inference
  execute cmd   ◄─ robot/command ──   ◄───────────────  validate JSON ◄───────  answer
```

1. The robot reads its sensors and publishes `robot/sensors`, then waits (timeout `COMMAND_TIMEOUT` = 15 s; on timeout it stops).
2. The bridge builds a prompt for the mode, calls Ollama with `format="json"`, `temperature 0.1`, and extracts the first JSON object from the answer.
3. The command is validated against the allowed action set; **anything invalid becomes `stop`**, so a hallucinating model can never produce an unknown motor command.
4. The robot executes the action for 200 ms, rescans, and the loop repeats. The web UI shows data, command and reason.

| | AI Simple | AI 360 |
|---|---|---|
| Input | front + back distance | 7-angle scan (0°..180°) |
| Latency | low | higher (servo sweep + longer prompt) |
| Fit | corridors, open spaces | complex mazes (more spatial information) |

For guaranteed shortest-path behaviour use the deterministic **maze solver** mode instead: the LLM modes are an experiment in language-model control, not a replacement for planning.

## Ollama setup

1. Install Ollama from <https://ollama.com/download> (Windows: runs as a background service; macOS/Linux: `ollama serve`). It listens on `http://localhost:11434`.
2. Pull a model that responds quickly enough for real-time commands:

| Model | Size | RAM | Speed |
|---|---|---|---|
| `mistral` | 7B | ~8 GB | fast (default) |
| `llama3.1:8b` | 8B | ~8 GB | fast |
| `neural-chat` | 7B | ~8 GB | fast |
| `qwen3-coder:30b` | 30B | 24+ GB | slow |

```bash
ollama pull mistral
ollama run mistral          # optional interactive test
```

3. Install and start the bridge:

```bash
python -m venv venv
venv\Scripts\activate           # Windows   (macOS/Linux: source venv/bin/activate)
pip install -r bridge/requirements.txt
set MQTT_HOST=broker.example.com   # PowerShell: $env:MQTT_HOST="broker.example.com"
python bridge/ai_bridge.py --model mistral --port 1883
```

You should see `[MQTT] connected` and, once the robot boots, `[ROBOT] status: {"ip":"..."}`.
