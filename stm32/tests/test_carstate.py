"""stm32/carstate.py: the car state the web dashboard sees, read from the STM32 text."""

import unittest

from carstate import CarState


def feed(car, text):
    for line in text.strip().splitlines():
        car.feed_line(line.strip())


class CarStateTest(unittest.TestCase):
    def test_mission_with_one_fire_sprayed_twice(self):
        car = CarState()
        feed(car, """
            [M] MISSION START (home = here, water OK, co raw 500)
            [M] -> LOOK
            [M] -> EXPLORE
            [M] -> AIM
            [M] -> SPRAY
            [M] spray 1/3 (3000 ms)
            done W ran=3000ms total=3000ms water=OK (9000ms left)
            [M] -> CHECK
            [M] -> AIM
            [M] spray 2/3 (3000 ms)
            [M] FIRE OUT (total 1)
            [M] -> GOTO
        """)
        kinds = [e["kind"] for e in car.snapshot()["events"]]
        self.assertEqual(kinds, ["mission_start", "fire_found", "spray", "spray", "fire_out"])  # one fire
        self.assertEqual(car.snapshot()["action"], "homing")
        self.assertEqual(car.snapshot()["water_percent"], 75.0)

    def test_status_reply_sets_state_and_water(self):
        car = CarState()
        feed(car, """
            water EMPTY (0ms left / 12000ms, C = refilled) | pump ON (2000ms left) | sprayed total 12000ms
            mission REFILL | fires out=0 sprays=3 | path 4 pts | front=clear
        """)
        snap = car.snapshot()
        self.assertEqual((snap["state"], snap["action"], snap["water_left_ms"]), ("REFILL", "refill", 0))
        car.feed_line("OK C (water full)")
        self.assertEqual(car.snapshot()["water_percent"], 100.0)
        self.assertEqual(car.snapshot()["events"][-1]["kind"], "refilled")

    def test_mission_off(self):
        car = CarState()
        feed(car, "[M] -> EXPLORE\n[M] MISSION OFF (manual command)")
        self.assertEqual(car.snapshot()["action"], "idle")
        self.assertEqual(car.snapshot()["events"][-1], {"seq": 1, "kind": "mission_off", "reason": "manual command"})


if __name__ == "__main__":
    unittest.main()
