"""Offline tests for the bridge parsing helpers (no broker, no Ollama needed): python -m pytest bridge  or  python bridge/test_bridge.py"""
import os, sys
sys.path.insert(0, os.path.dirname(__file__))
from ai_bridge import build_prompt, parse_llm_answer


def test_plain_json():
    assert parse_llm_answer('{"action":"forward","reason":"free"}') == {"action": "forward", "reason": "free"}


def test_markdown_fenced_and_chatter():
    out = parse_llm_answer('Sure!\n```json\n{"action": "Left", "reason": "more space"}\n```')
    assert out["action"] == "left"


def test_invalid_becomes_stop():
    assert parse_llm_answer("I think we should go ahead")["action"] == "stop"
    assert parse_llm_answer('{"action":"fly"}')["action"] == "stop"
    assert parse_llm_answer('{"action": ')["action"] == "stop"


def test_prompts():
    assert "7 angles" in build_prompt({"scan": [1, 2, 3, 4, 5, 6, 7]})
    assert build_prompt({"scan": [1, 2]}) is None
    assert "Front distance: 45.3" in build_prompt({"front": 45.3, "back": 12})
    assert build_prompt({"front": "abc"}) is None


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn(); print("ok", name)
