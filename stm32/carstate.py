"""What the car is doing, read from the text the STM32 prints (stm32/run.py feeds every line).

The STM32 firmware is not changed for the web dashboard. It already prints:
  [M] -> EXPLORE                 mission state changes (mission.c enter())
  [M] spray 1/3 (3000 ms)        each spray
  [M] FIRE OUT (total 1)         ...
  water OK (8400ms left / 12000ms, C = refilled) | pump OFF ...   reply to "?"
  mission EXPLORE | fires out=0 ...                               reply to "?"
stm32/run.py sends "?" every few seconds, so the state is right even after a missed line.

snapshot() goes to the shared value "car" (common/valuebus.py); webbridge/run.py reads it.
"""

from __future__ import annotations

import re

# STM32 mission state (mission.c ms_name) -> web dashboard action (web/labels.py ACTION_LABELS)
ACTIONS = {
    "OFF": "idle", "DONE": "idle",
    "LOOK": "patrol", "EXPLORE": "patrol", "TURN": "patrol",
    "AIM": "extinguish", "APPROACH": "extinguish", "CONFIRM": "extinguish",
    "SPRAY": "extinguish", "CHECK": "extinguish", "FACE": "extinguish",
    "GOTO": "homing", "REFILL": "refill", "PAUSE": "stopped",
}
DEFAULT_CAPACITY_MS = 12000  # pump.c WATER_CAPACITY_MS

ENTER = re.compile(r"^\[M\] -> ([A-Z]+)$")
MISSION_LINE = re.compile(r"^mission ([A-Z]+)\b")
WATER_LEFT = re.compile(r"\((\d+)ms left(?: / (\d+)ms)?")
SPRAY = re.compile(r"^\[M\] spray \d+/\d+ \((\d+) ms\)")
MISSION_OFF = re.compile(r"^\[M\] MISSION OFF \((.*)\)$")


class CarState:
    def __init__(self, max_events: int = 30) -> None:
        self.state = "OFF"
        self.water_left_ms: int | None = None
        self.capacity_ms = DEFAULT_CAPACITY_MS
        self.events: list[dict] = []
        self.seq = 0
        self.max_events = max_events
        self.fire_open = False  # a fire was found and is not finished yet

    def _event(self, kind: str, **data) -> None:
        self.seq += 1
        self.events.append({"seq": self.seq, "kind": kind, **data})
        del self.events[:-self.max_events]

    def _set_state(self, state: str) -> None:
        if state not in ACTIONS or state == self.state:
            return
        if state == "AIM" and not self.fire_open:
            self.fire_open = True
            self._event("fire_found")
        self.state = state

    def feed_line(self, text: str) -> None:
        """One line printed by the STM32 (without the line ending)."""
        found = WATER_LEFT.search(text)
        if found and (text.startswith("water") or " W ran=" in text):
            self.water_left_ms = int(found.group(1))
            if found.group(2):
                self.capacity_ms = int(found.group(2)) or DEFAULT_CAPACITY_MS

        found = ENTER.match(text) or MISSION_LINE.match(text)
        if found:
            self._set_state(found.group(1))
            return
        found = SPRAY.match(text)
        if found:
            self._event("spray", duration_ms=int(found.group(1)))
            return
        found = MISSION_OFF.match(text)
        if found:
            self.state = "OFF"
            self.fire_open = False
            self._event("mission_off", reason=found.group(1))
            return
        if text.startswith("[M] MISSION START"):
            self._event("mission_start")
        elif text.startswith("[M] FIRE OUT"):
            self.fire_open = False
            self._event("fire_out")
        elif text.startswith("[M] still burning after"):
            self.fire_open = False
            self._event("fire_failed")
        elif text.startswith("[M] water EMPTY"):
            self.water_left_ms = 0
            self._event("water_empty")
        elif text.startswith("OK C"):  # C = the water was refilled (cmd.c)
            self.water_left_ms = self.capacity_ms
            self._event("refilled")
        elif text.startswith("[M] Pi link LOST"):
            self._event("link_lost")
        elif text.startswith("[M] Pi link back"):
            self._event("link_back")

    def snapshot(self) -> dict:
        percent = None
        if self.water_left_ms is not None and self.capacity_ms:
            percent = round(100.0 * self.water_left_ms / self.capacity_ms, 1)
        return {
            "state": self.state,
            "action": ACTIONS.get(self.state, "idle"),
            "water_left_ms": self.water_left_ms,
            "water_capacity_ms": self.capacity_ms,
            "water_percent": percent,
            "events": list(self.events),
        }
