"""Message format of the rover contract: the ONLY place that knows it.

/arm/command and /arm/state go through the rover team's navigation/arm_domain_bridge.py
(domain 0 <-> 50). The exact message type/fields are NOT agreed yet - this is our proposal:
std_msgs/String carrying JSON.

  /arm/command  {"id": "t42", "command": "pick" | "stow" | "cancel"}
                a bare string "cancel" / "stow" / "pick" is accepted too
  /arm/state    {"id": "t42", "state": "idle" | "busy" | "done" | "failed" | "cancelled",
                 "stowed": true, "reason": "", "stamp": 1764000000.12}

"stowed" is sent in EVERY message: the rover drives only when it is true.
If the rover team uses other names/types, change parse_command() / format_state() only.
"""
import json
from dataclasses import dataclass

COMMANDS = ("pick", "stow", "cancel")
STATES = ("idle", "busy", "done", "failed", "cancelled")


@dataclass
class Command:
    name: str
    id: str = ""


def parse_command(text):
    """str -> Command. Raises ValueError on anything we do not understand."""
    text = text.strip()
    if text.startswith("{"):
        try:
            obj = json.loads(text)
        except json.JSONDecodeError as e:
            raise ValueError(f"bad JSON: {e}") from e
        name = str(obj.get("command", obj.get("cmd", ""))).strip().lower()
        cid = str(obj.get("id", obj.get("task_id", "")))
    else:
        name, cid = text.lower(), ""
    if name not in COMMANDS:
        raise ValueError(f"unknown command {name!r}, expected one of {COMMANDS}")
    return Command(name, cid)


def format_state(state, stowed, reason="", cid="", stamp=0.0):
    assert state in STATES, state
    return json.dumps({"id": cid, "state": state, "stowed": bool(stowed),
                       "reason": reason, "stamp": round(stamp, 3)}, ensure_ascii=False)
