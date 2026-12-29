import copy
import itertools
import math
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import yaml
from rmcs_sim.console import Console
from rmcs_sim.engine import Match
from rmcs_sim.field import clear, free, inside, read
from rmcs_sim.return_home import (
    RouteScorer,
    enumerate_routes,
    load_parameters,
    nearest_entry,
    topology,
)


class ReturnHomeTest(unittest.TestCase):
    def test_simple_routes_and_accurate_truncation(self):
        graph = {"s": ["a", "b"], "a": ["s", "b", "g"], "b": ["s", "a", "g"], "g": []}
        routes, truncated = enumerate_routes(graph, "s", "g")
        self.assertEqual(len(routes), 4)
        self.assertFalse(truncated)
        self.assertTrue(all(len(r) == len(set(r)) for r in routes))
        self.assertEqual(enumerate_routes(graph, "s", "g", 4), (routes, False))
        self.assertEqual(enumerate_routes(graph, "s", "g", 2), (routes[:2], True))

    def test_new_connections_and_both_sides_walkable(self):
        _, _, paths = topology()
        graph = read("return_home_graph.json")
        self.assertEqual(graph["version"], 2)
        self.assertEqual(set(graph["labels"]), set(graph["points"]))
        self.assertTrue(all(not name.startswith("k") for name in graph["points"]))
        self.assertIn(("TOP_W", "TOP_M"), paths)
        self.assertIn(("R_GATE", "BOTTOM_GATE"), paths)
        for points in paths.values():
            for mirrored in (False, True):
                p = [(28 - x, 15 - y) for x, y in points] if mirrored else points
                self.assertTrue(all(free(*v) for v in p))
                self.assertTrue(all(clear(*a, *b) for a, b in itertools.pairwise(p)))

    def test_arbitrary_pose_joins_visible_segment_without_hidden_routing(self):
        points, _, paths = topology()
        for x in range(28):
            for y in range(15):
                start = (x + 0.55, y + 0.55)
                if not free(*start):
                    continue
                a, b, q = nearest_entry(start, points, paths)
                self.assertTrue(clear(*start, *q))
                self.assertAlmostEqual(
                    math.dist(points[a], q) + math.dist(q, points[b]),
                    math.dist(points[a], points[b]),
                )

    def test_role_weights_support_dead_and_self_exclusion(self):
        config = load_parameters()
        config["enemy_weights"] = {"1": 0.3, "3": 1.0, "4": 1.0, "7": 1.5}
        config["sampling"]["require_line_of_sight"] = False
        own = {"x": 0.0, "y": 0.0, "alive": True}
        scores = {}
        for role in ("1", "3", "4", "7"):
            robots = {"R7": own, "B" + role: {"x": 1.0, "y": 0.0, "alive": True}}
            scores[role] = RouteScorer(config, robots, "R7").score([(0.0, 0.0), (2.0, 0.0)])[
                "score"
            ]
        self.assertLess(scores["1"], scores["3"])
        self.assertEqual(scores["3"], scores["4"])
        self.assertLess(scores["4"], scores["7"])
        robots = {"R7": own, "B7": {"x": 1.0, "y": 0.0, "alive": True}}
        before = RouteScorer(config, robots, "R7").score([(0.0, 0.0), (2.0, 0.0)])
        robots["R3"] = {"x": 1.0, "y": 0.0, "alive": True}
        after = RouteScorer(config, robots, "R7").score([(0.0, 0.0), (2.0, 0.0)])
        self.assertLess(after["score"], before["score"])
        robots["B7"]["alive"] = False
        none = RouteScorer(config, robots, "R7").score([(0.0, 0.0), (2.0, 0.0)])
        self.assertEqual(none["score"], 2.0)
        self.assertEqual(none["enemies"], [])
        self.assertEqual(none["allies"], ["R3"])

    def test_distance_integral_and_los(self):
        config = load_parameters()
        config["enemy_weights"]["7"] = 1.5
        config["sampling"]["influence_radius_m"] = 8.0
        robots = {"B7": {"x": 1.0, "y": 0.0, "alive": True}}
        with patch("rmcs_sim.return_home.clear", return_value=False):
            a = RouteScorer(config, robots, "R7").score([(0.0, 0.0), (2.05, 0.0)])
        self.assertEqual(a["score"], 2.05)
        config["sampling"]["require_line_of_sight"] = False
        a = RouteScorer(config, robots, "R7").score([(0.0, 0.0), (2.0, 0.0)])
        self.assertAlmostEqual(a["exposure"], 1.5 * (2 - 1 / 8))
        self.assertAlmostEqual(a["score"], a["distance_cost"] + a["risk_cost"] + a["peak_cost"])

    def test_single_side_freeze_exit_and_invalidation(self):
        sim = Match(strategies={"B": "intent"})
        original = {key: r["mode"] for key, r in sim.robots.items()}
        sim.set_strategy("R", "return_home")
        self.assertEqual({k for k, r in sim.robots.items() if r["mode"] != "static"}, {"R7"})
        with self.assertRaises(ValueError):
            sim.set_strategy("B", "return_home")
        with self.assertRaises(ValueError):
            sim.set_sentry_intent("B7", "attack-base")
        with self.assertRaises(ValueError):
            sim.edit("B3", {"mode": "ai"})
        sim.plan_home()
        sim.edit("B3", {"hp": 100})
        self.assertIsNone(sim.home.data)
        sim.set_strategy("R", "balanced")
        self.assertEqual({key: r["mode"] for key, r in sim.robots.items()}, original)

    def test_execute_pause_resume_red_and_blue(self):
        for team in ("R", "B"):
            sim = Match(strategies={team: "return_home"})
            start = (24.3, 8.0) if team == "R" else (3.7, 7.0)
            sim.edit(team + "7", dict(zip(("x", "y"), start)))
            for r in sim.robots.values():
                r["auto"] = False
            stationary = {k: (r["x"], r["y"]) for k, r in sim.robots.items() if k != team + "7"}
            sim.plan_home()
            data = sim.home.data
            self.assertFalse(data["truncated"])
            self.assertGreater(data["total"], 100)
            self.assertEqual(
                data["selected_id"],
                min(data["candidates"], key=lambda c: c["score"])["id"],
            )
            self.assertTrue(any("TOP_W" in c["nodes"] for c in data["candidates"]))
            self.assertTrue(any("BOTTOM_E" in c["nodes"] for c in data["candidates"]))
            self.assertTrue(
                any("points" not in c for c in sim.snapshot()["return_home"]["candidates"])
            )
            console = Console(sim)
            sim.control("play")
            console.advance()
            with self.assertRaises(ValueError):
                sim.edit("B3", {"hp": 1})
            sim.control("pause")
            elapsed = data["elapsed_s"]
            for _ in range(5):
                console.advance()
            self.assertEqual(elapsed, data["elapsed_s"])
            sim.control("play")
            for _ in range(2000):
                if not sim.running:
                    break
                console.advance()
            self.assertEqual(data["status"], "arrived")
            self.assertTrue(inside(sim.robots[team + "7"], sim.sites[team + "_supply"]))
            self.assertAlmostEqual(data["distance_travelled"], data["candidates"][0]["distance"])
            self.assertEqual(
                stationary,
                {k: (r["x"], r["y"]) for k, r in sim.robots.items() if k != team + "7"},
            )
            self.assertTrue(all(clear(*a, *b) for a, b in zip(data["trace"], data["trace"][1:])))
            sim.reset()
            self.assertIsNone(sim.home.data)
            self.assertEqual(sim.robots[team + "7"]["mode"], "return_home")

    def test_changed_enemy_position_changes_safest_route(self):
        sim = Match(strategies={"R": "return_home"})
        sim.edit("R7", {"x": 24.3, "y": 8.0})
        for key, robot in sim.robots.items():
            robot.update(alive=key == "R7", auto=False)
        config = load_parameters()
        config["enemy_weights"]["7"] = 10.0
        with patch("rmcs_sim.return_home.load_parameters", return_value=config):
            sim.plan_home()
            original = copy.deepcopy(sim.home.data["candidates"][0])
            sim.robots["B7"].update(alive=True, x=20.15, y=6.15)
            sim.plan_home()
            chosen = sim.home.data["candidates"][0]
            self.assertNotEqual(original["nodes"], chosen["nodes"])
            original_now = next(
                c for c in sim.home.data["candidates"] if c["nodes"] == original["nodes"]
            )
            self.assertLess(chosen["score"], original_now["score"])
            self.assertGreater(chosen["distance"], original["distance"])

    def test_config_reload_and_validation(self):
        config = load_parameters()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "scoring.yaml"
            path.write_text(yaml.safe_dump(config))
            sim = Match(strategies={"R": "return_home"}, return_home_config=str(path))
            sim.plan_home()
            revision = sim.home.data["revision"]
            config["enemy_weights"]["7"] = 3.2
            config["route_search"]["max_paths"] = 1
            path.write_text(yaml.safe_dump(config))
            sim.plan_home()
            self.assertEqual(sim.home.data["parameters"]["enemy_weights"]["7"], 3.2)
            self.assertEqual(sim.home.data["revision"], revision + 1)
            self.assertTrue(sim.home.data["truncated"])
            config["sampling"]["interval_m"] = math.nan
            path.write_text(yaml.safe_dump(config))
            old = copy.deepcopy(sim.home.data)
            with self.assertRaises(ValueError):
                sim.plan_home()
            self.assertEqual(sim.home.data, old)
            path.write_text("[]")
            with self.assertRaises(ValueError):
                load_parameters(path)

    def test_dead_sentry_and_already_home(self):
        sim = Match(strategies={"R": "return_home"})
        sim.edit("R7", {"x": 2.45, "y": 2.95})
        sim.control("play")
        self.assertEqual(sim.home.data["status"], "arrived")
        self.assertFalse(sim.running)
        sim.edit("R7", {"hp": 0})
        with self.assertRaises(ValueError):
            sim.plan_home()


if __name__ == "__main__":
    unittest.main()
