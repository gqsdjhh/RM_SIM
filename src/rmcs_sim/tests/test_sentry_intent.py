import unittest

from rmcs_sim.decision import STRATEGIES, mission
from rmcs_sim.engine import Match
from rmcs_sim.field import free, inside
from rmcs_sim.navigation import route
from rmcs_sim.sentry_intent import INTENTS, ROUTES


class SentryIntentTest(unittest.TestCase):
    def test_strategies_and_single_side(self):
        self.assertEqual(set(STRATEGIES), {"balanced", "guard", "rush", "intent", "return_home"})
        m = Match(strategies={"R": "intent", "B": "guard"})
        self.assertEqual({k for k, r in m.robots.items() if r["mode"] == "intent"}, {"R7"})
        with self.assertRaises(ValueError):
            m.set_strategy("B", "intent")
        with self.assertRaises(ValueError):
            m.set_sentry_intent("B7", "attack-base")
        m.set_strategy("R", "balanced")
        m.set_strategy("B", "intent")
        self.assertEqual({k for k, r in m.robots.items() if r["mode"] == "intent"}, {"B7"})
        m.reset()
        self.assertEqual(m.robots["B7"]["mode"], "intent")
        with self.assertRaises(ValueError):
            m.edit("B3", {"mode": "ros"})

    def test_non_sentries_follow_balanced(self):
        m = Match(strategies={"R": "intent"})
        for number in ("1", "3", "4"):
            before = mission(m, "R" + number, None)
            m.strategies["R"] = "balanced"
            self.assertEqual(before, mission(m, "R" + number, None))
            m.strategies["R"] = "intent"

    def test_all_intents_reachable_and_mirrored(self):
        red = Match(strategies={"R": "intent", "B": "guard"})
        blue = Match(strategies={"B": "intent"})
        for intent in INTENTS:
            red.set_sentry_intent("R7", intent)
            blue.set_sentry_intent("B7", intent)
            self.assertEqual(red.robots["R7"]["mode"], "intent")
            if intent == "supply":
                continue
            for index in range(len(ROUTES[intent])):
                a = red.sites[f"R_intent_{intent}_{index}"]
                b = blue.sites[f"B_intent_{intent}_{index}"]
                self.assertAlmostEqual(a["x"] + b["x"], 28)
                self.assertAlmostEqual(a["y"] + b["y"], 15)
                self.assertTrue(free(a["x"], a["y"]))
                path = route(4.3, 7.5, a)
                self.assertTrue(path)
                self.assertTrue(inside(dict(zip(("x", "y"), path[-1])), a))

    def test_patrol_dwell_uses_simulation_time(self):
        m = Match(strategies={"R": "intent"})
        m.set_sentry_intent("R7", "cruise-at-highland")
        goal = m.ai.decisions["R7"]["goal"]
        m.edit("R7", {"x": goal[0], "y": goal[1]})
        m.refresh()
        m.refresh()
        self.assertEqual(m.intents.progress["R7"]["index"], 0)
        m.tick += 5*m.hz
        m.refresh()
        self.assertEqual(m.intents.progress["R7"]["index"], 1)

    def test_supply_completion_and_timeout_resume(self):
        m = Match(strategies={"R": "intent"})
        m.set_sentry_intent("R7", "cruise-at-home")
        m.edit("R7", {"hp": 80, "allowance": 0})
        m.set_sentry_intent("R7", "supply")
        self.assertEqual(m.intents.selected["R7"], "supply")
        m.robots["R7"].update(hp=350, allowance=80)
        m.refresh()
        self.assertEqual(m.intents.selected["R7"], "cruise-at-home")
        m.robots["R7"].update(hp=80, allowance=0)
        m.set_sentry_intent("R7", "supply")
        target = route(m.robots["R7"]["x"], m.robots["R7"]["y"], m.sites["R_supply"])[-1]
        m.edit("R7", dict(zip(("x", "y"), target)))
        m.tick += 75*m.hz
        m.refresh()
        self.assertEqual(m.intents.selected["R7"], "cruise-at-home")

    def test_switching_clears_old_motion_and_dead_sentry_stops(self):
        m = Match(strategies={"R": "intent"})
        m.ai.drive(m)
        self.assertIn("R7", m.commands)
        m.set_sentry_intent("R7", "attack-base")
        self.assertNotIn("R7", m.commands)
        m.edit("R7", {"hp": 0})
        self.assertNotIn("R7", m.ai.decisions)
        self.assertNotIn("R7", m.commands)
        m.control("play")
        with self.assertRaises(ValueError):
            m.set_strategy("R", "guard")
        m.set_sentry_intent("R7", "attack-outpost")
        self.assertNotIn("R7", m.ai.decisions)
