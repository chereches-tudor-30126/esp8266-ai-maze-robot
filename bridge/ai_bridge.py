#!/usr/bin/env python3
"""
MQTT <-> Ollama bridge for the AI Explorer Pro robot.

The robot publishes its distance readings on `robot/sensors`; this script asks
a local LLM (served by Ollama) what to do and publishes the answer on
`robot/command`. It also prints the robot's IP (published on `robot/status`).

Payloads
  robot -> bridge   {"front": 45.3, "back": 120.7}              (AI Simple mode)
                    {"scan": [d0, d30, d60, d90, d120, d150, d180]}   (AI 360 mode)
  bridge -> robot   {"action": "forward|backward|left|right|stop", "reason": "..."}

Usage
  python ai_bridge.py --model mistral
  MQTT_HOST=broker.example.com MQTT_PORT=1883 python ai_bridge.py
"""
import argparse
import json
import os
import re

TOPIC_SENSORS = "robot/sensors"
TOPIC_COMMAND = "robot/command"
TOPIC_STATUS = "robot/status"

VALID_ACTIONS = {"forward", "backward", "left", "right", "stop"}

PROMPT_SCAN = """You are the brain of a robot inside a maze.
A distance scan (cm) was taken at 7 angles: 0 deg (right), 30, 60, 90 (front), 120, 150, 180 deg (left).
Distances: {dists}
Choose one action: forward, left, right, backward, stop.
Prefer the direction with the most free space; go backward only if every direction is blocked.
Answer ONLY with JSON, for example: {{"action": "forward", "reason": "front is free"}}"""

PROMPT_SIMPLE = """You are the brain of a robot.
Front distance: {front:.1f} cm, rear distance: {back:.1f} cm.
Choose one action: forward, left, right, backward, stop.
If the front is free (> 30 cm) go forward. Otherwise turn away from the obstacle.
Answer ONLY with JSON, for example: {{"action": "forward", "reason": "front is free"}}"""


def stop(reason):
    return {"action": "stop", "reason": reason}


def build_prompt(data):
    """Return the prompt for the sensor payload, or None if the payload is invalid."""
    if "scan" in data:
        dists = data["scan"]
        if not isinstance(dists, list) or len(dists) != 7:
            return None
        return PROMPT_SCAN.format(dists=dists)
    try:
        return PROMPT_SIMPLE.format(front=float(data.get("front", 200)), back=float(data.get("back", 200)))
    except (TypeError, ValueError):
        return None


def parse_llm_answer(text):
    """Extract a validated command from the raw LLM answer.

    LLMs often wrap JSON in markdown fences or add chatter, so the first
    {...} block is extracted. Anything invalid becomes a safe `stop`.
    """
    match = re.search(r"\{.*?\}", text, re.DOTALL)
    if not match:
        return stop("no JSON in LLM answer")
    try:
        cmd = json.loads(match.group(0))
    except json.JSONDecodeError:
        return stop("invalid JSON from LLM")
    action = str(cmd.get("action", "")).strip().lower()
    if action not in VALID_ACTIONS:
        return stop("invalid action: " + action[:20])
    return {"action": action, "reason": str(cmd.get("reason", ""))[:80]}


def decide_with_ollama(sensor_json, model):
    import ollama  # imported lazily so the parsing helpers can be tested without Ollama

    try:
        data = json.loads(sensor_json)
    except json.JSONDecodeError:
        return stop("invalid sensor JSON")
    prompt = build_prompt(data)
    if prompt is None:
        return stop("unexpected sensor payload")
    try:
        response = ollama.chat(
            model=model,
            messages=[{"role": "user", "content": prompt}],
            format="json",
            options={"temperature": 0.1, "num_predict": 80},
        )
        return parse_llm_answer(response["message"]["content"])
    except Exception as exc:  # network / model errors must never move the robot
        return stop("Ollama error: " + str(exc)[:40])


def main():
    import paho.mqtt.client as mqtt

    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--model", default=os.getenv("OLLAMA_MODEL", "mistral"),
                        help="Ollama model (mistral / llama3.1:8b recommended for real-time use)")
    parser.add_argument("--host", default=os.getenv("MQTT_HOST", "localhost"))
    parser.add_argument("--port", type=int, default=int(os.getenv("MQTT_PORT", "1883")))
    parser.add_argument("--user", default=os.getenv("MQTT_USER", ""))
    parser.add_argument("--password", default=os.getenv("MQTT_PASS", ""))
    args = parser.parse_args()

    def on_connect(client, userdata, flags, reason_code, properties):
        if reason_code == 0:
            print("[MQTT] connected to %s:%d" % (args.host, args.port))
            client.subscribe([(TOPIC_SENSORS, 0), (TOPIC_STATUS, 0)])
        else:
            print("[MQTT] connection failed:", reason_code)

    def on_message(client, userdata, msg):
        payload = msg.payload.decode(errors="replace")
        if msg.topic == TOPIC_STATUS:
            print("[ROBOT] status:", payload)
            return
        print("\n[SENSOR]", payload)
        command = decide_with_ollama(payload, args.model)
        print("[AI]    ", command)
        client.publish(TOPIC_COMMAND, json.dumps(command))

    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    if args.user:
        client.username_pw_set(args.user, args.password)
    client.on_connect = on_connect
    client.on_message = on_message

    print("AI Explorer Pro - MQTT/Ollama bridge | model: %s | broker: %s:%d" % (args.model, args.host, args.port))
    try:
        client.connect(args.host, args.port, 60)
    except OSError as exc:
        raise SystemExit("Cannot reach the MQTT broker: %s" % exc)
    try:
        client.loop_forever()
    except KeyboardInterrupt:
        print("\nStopping.")
        client.disconnect()


if __name__ == "__main__":
    main()
