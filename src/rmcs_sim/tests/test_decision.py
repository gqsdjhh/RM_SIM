import unittest

from rmcs_sim.console import Console
from rmcs_sim.engine import Match
from rmcs_sim.field import free, inside


class DecisionTest(unittest.TestCase):
    def test_sentry_markers_preview_final_positions_only(self):
        m = Match()
        before = m.snapshot()["decisions"]
        for key in ("R7", "B7"):
            goal = before[key]["goal"]
            self.assertNotIn("path", before[key])
            self.assertTrue(free(*goal))
            self.assertTrue(inside(dict(zip(("x", "y"), goal)), m.sites[before[key]["zone"]]))
            self.assertEqual(goal, m.ai.decisions[key]["path"][-1])
        for _ in range(6 * m.hz):
            m.step()
        for key in ("R7", "B7"):
            r = m.robots[key]
            self.assertAlmostEqual(r["x"], before[key]["goal"][0])
            self.assertAlmostEqual(r["y"], before[key]["goal"][1])
            self.assertTrue(inside(r, m.sites[before[key]["zone"]]))

    def test_change_strategy_in_pause_and_reset(self):
        m = Match()
        console = Console(m)
        change = dict(op="strategy", team="R", strategy="rush", episode=m.episode)
        before = m.snapshot()["decisions"]
        console.dispatch({"op": "play"})
        with self.assertRaises(ValueError):
            console.dispatch(change)
        console.dispatch({"op": "pause"})
        for invalid in [dict(team="Z"), dict(strategy="unknown")]:
            with self.assertRaises(ValueError):
                console.dispatch({**change, **invalid})
        console.dispatch(change)
        after = m.snapshot()["decisions"]
        self.assertEqual(after["B7"], before["B7"])
        self.assertNotEqual(after["R7"]["goal"], before["R7"]["goal"])
        self.assertEqual(len({after["R" + n]["goal"] for n in "1347"}), 4)
        console.dispatch({"op": "step"})
        self.assertGreater(m.robots["R7"]["vx"], 0)
        console.dispatch({"op": "reset"})
        self.assertEqual(m.strategies, {"R": "rush", "B": "guard"})
        self.assertEqual(m.snapshot()["decisions"], after)
        with self.assertRaises(ValueError):
            console.dispatch(change)

    def test_takeover_and_elimination_clear_old_orders(self):
        m = Match()
        m.step()
        self.assertFalse(m.command("R7", 1, 0, 0, "ros"))
        for mode in ["manual", "static", "ros"]:
            m.edit("R7", {"mode": mode})
            self.assertNotIn("R7", m.snapshot()["decisions"])
            self.assertNotIn("R7", m.commands)
            m.step()
            self.assertEqual(m.robots["R7"]["vx"], 0)
        m.edit("R7", {"mode": "ai"})
        self.assertIn("R7", m.snapshot()["decisions"])
        m.edit("R7", {"hp": 0})
        self.assertNotIn("R7", m.snapshot()["decisions"])

    def test_sentry_supply_and_infantry_out_of_ammo(self):
        m = Match()
        m.edit("R7", {"hp": 80})
        m.edit("R3", {"allowance": 0})
        self.assertEqual(m.ai.decisions["R7"]["zone"], "R_supply")
        self.assertEqual(m.ai.decisions["R3"]["zone"], "B_outpost")
        for _ in range(10 * m.hz):
            m.step()
        self.assertGreaterEqual(m.robots["R7"]["hp"], 360)
        self.assertNotEqual(m.ai.decisions["R7"]["zone"], "R_supply")
        m.edit("R7", {"allowance": 0})
        self.assertEqual(m.ai.decisions["R7"]["zone"], "R_supply")

    def test_counterattack_and_base_opening(self):
        m = Match(strategies={"R": "guard"})
        m.cfg["hit_probability"] = 0
        self.assertEqual(m.ai.decisions["R7"]["zone"], "R_highland")
        for _ in range(15 * m.hz):
            m.step()
        self.assertEqual(m.ai.decisions["R7"]["zone"], "B_outpost")
        m.positions["B_outpost"]["controller"] = "R"
        m.update_shields()
        m.refresh()
        self.assertEqual(m.ai.decisions["R7"]["zone"], "B_base")

    def test_identical_input_across_speed_and_steps(self):
        m = Match()
        console = Console(m)
        for _ in range(400):
            console.dispatch({"op": "step"})
        expected = m.snapshot()
        self.assertTrue(all(expected["damage"].values()))
        for speed in (1, 4):
            console.dispatch({"op": "reset"})
            console.dispatch({"op": "speed", "value": speed})
            console.dispatch({"op": "play"})
            for _ in range(400 // speed):
                console.advance()
            actual = m.snapshot()
            for field in ("tick", "robots", "positions", "control", "damage", "decisions"):
                self.assertEqual(actual[field], expected[field])
