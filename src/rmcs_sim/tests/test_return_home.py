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

    def test_role_weights_dead_and_self_exclusion_and_piecewise_falloff(self):
        config = load_parameters()
        config["scoring"]["distance_weight"] = 1.0
        config["enemy_weights"] = {"1": 0.3, "3": 1.0, "4": 1.0, "7": 1.5}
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

        # Allies are ignored completely and have no effect on score or fields.
        robots = {"R7": own, "B7": {"x": 1.0, "y": 0.0, "alive": True}}
        before = RouteScorer(config, robots, "R7").score([(0.0, 0.0), (2.0, 0.0)])
        robots["R3"] = {"x": 1.0, "y": 0.0, "alive": True}
        after = RouteScorer(config, robots, "R7").score([(0.0, 0.0), (2.0, 0.0)])
        self.assertEqual(after["score"], before["score"])
        self.assertNotIn("allies", after)
        self.assertNotIn("support", after)
        self.assertNotIn("enemy_exposure", after)

        robots["B7"]["alive"] = False
        none = RouteScorer(config, robots, "R7").score([(0.0, 0.0), (2.0, 0.0)])
        self.assertEqual(none["score"], 2.0)
        self.assertEqual(none["enemies"], [])

        # Piecewise linear falloff: 1.0 at 0m, 0.8 at 3m, 0.4 at 4m, 0.0 at >= 5m.
        scorer = RouteScorer(config, {}, "R7")
        self.assertAlmostEqual(scorer.influence(0.0), 1.0)
        self.assertAlmostEqual(scorer.influence(1.5), 0.9)
        self.assertAlmostEqual(scorer.influence(3.0), 0.8)
        self.assertAlmostEqual(scorer.influence(4.0), 0.4)
        self.assertAlmostEqual(scorer.influence(5.0), 0.0)
        self.assertAlmostEqual(scorer.influence(6.0), 0.0)

    def test_distance_integral_never_checks_walls(self):
        config = load_parameters()
        config["enemy_weights"]["7"] = 1.5
        config["sampling"]["influence_radius_m"] = 5.0
        robots = {"B7": {"x": 1.0, "y": 0.0, "alive": True}}
        with patch(
            "rmcs_sim.return_home.clear", side_effect=AssertionError("scoring must not raycast")
        ):
            result = RouteScorer(config, robots, "R7").score([(0.0, 0.0), (2.0, 0.0)])
        # Piecewise integral over 2m symmetric around B7: 2 * int_0^1 1.5 * (1 - 0.2/3 * d) dd = 2.9
        self.assertAlmostEqual(result["exposure"], 2.9)
        self.assertAlmostEqual(
            result["score"], result["distance_cost"] + result["risk_cost"] + result["peak_cost"]
        )

        # Linear falloff remains compatible when explicitly configured.
        linear_cfg = copy.deepcopy(config)
        linear_cfg["sampling"] = {
            "interval_m": 0.2,
            "influence_radius_m": 8.0,
            "distance_falloff": "linear",
        }
        linear_res = RouteScorer(linear_cfg, robots, "R7").score([(0.0, 0.0), (2.0, 0.0)])
        self.assertAlmostEqual(linear_res["exposure"], 1.5 * (2 - 1 / 8))

    def test_enemy_risk_applies_across_an_actual_wall_without_allies(self):
        config = load_parameters()
        point = (4.8, 7.5)
        self.assertTrue(free(*point) and free(8.3, 7.5))
        self.assertFalse(clear(*point, 8.3, 7.5))
        robots = {
            "B3": {"x": 8.3, "y": 7.5, "alive": True},
            "R3": {"x": 8.3, "y": 7.5, "alive": True},
        }
        risk_val, enemies = RouteScorer(config, robots, "R7").risk(point)
        # Distance = 3.5m -> piecewise linear factor = 0.8 * (5.0 - 3.5) / (5.0 - 3.0) = 0.6.
        factor = 0.8 * (5.0 - 3.5) / (5.0 - 3.0)
        self.assertAlmostEqual(risk_val, config["enemy_weights"]["3"] * factor)
        self.assertEqual(enemies, {"B3"})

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
            for bad_bp_m in (0.0, 5.0, -1.0):
                bad = load_parameters()
                bad["sampling"]["breakpoint_m"] = bad_bp_m
                path.write_text(yaml.safe_dump(bad))
                with self.assertRaises(ValueError):
                    load_parameters(path)
            for bad_bp_f in (-0.1, 1.1):
                bad = load_parameters()
                bad["sampling"]["breakpoint_factor"] = bad_bp_f
                path.write_text(yaml.safe_dump(bad))
                with self.assertRaises(ValueError):
                    load_parameters(path)
            bad = load_parameters()
            bad["teammate_weights"] = {"1": 0.2, "3": 1.5, "4": 1.5, "7": 1.0}
            path.write_text(yaml.safe_dump(bad))
            with self.assertRaises(ValueError):
                load_parameters(path)
            bad = load_parameters()
            bad["scoring"]["teammate_discount"] = 0.2
            path.write_text(yaml.safe_dump(bad))
            with self.assertRaises(ValueError):
                load_parameters(path)

    def test_dead_sentry_and_already_home(self):
        sim = Match(strategies={"R": "return_home"})
        sim.edit("R7", {"x": 2.45, "y": 2.95})
        with self.assertRaises(ValueError):
            sim.control("play")
        sim.set_home_calculation(True)
        sim.control("play")
        self.assertEqual(sim.home.data["status"], "arrived")
        self.assertFalse(sim.running)
        sim.edit("R7", {"hp": 0})
        self.assertIsNone(sim.home.data)
        self.assertTrue(sim.home.enabled)
        with self.assertRaises(ValueError):
            sim.plan_home()
        sim.set_home_calculation(False)
        self.assertFalse(sim.home.enabled)

    def test_live_calculation_toggle_edit_and_20hz_dynamic_reroute(self):
        sim = Match(strategies={"R": "return_home"})
        for r in sim.robots.values():
            r["auto"] = False
        console = Console(sim)
        self.assertFalse(sim.home.enabled)
        self.assertFalse(sim.snapshot()["return_home_enabled"])
        with self.assertRaises(ValueError):
            console.dispatch({"op": "home_plan"})

        sim.edit("R7", {"x": 24.3, "y": 8.0})
        for key in ("B1", "B3", "B4", "B7"):
            sim.edit(key, {"hp": 0})
        console.dispatch({"op": "home_enable"})
        self.assertTrue(sim.home.enabled)
        snap = sim.snapshot()
        self.assertTrue(snap["return_home_enabled"])
        self.assertGreater(snap["return_home"]["total"], 100)
        initial_nodes = list(sim.home.data["candidates"][0]["nodes"])
        mid_x, mid_y = sim.home.data["candidates"][0]["points"][
            len(sim.home.data["candidates"][0]["points"]) // 2
        ]

        # Editing while paused automatically recomputes instead of clearing results.
        sim.edit("B7", {"x": mid_x, "y": mid_y, "hp": 400})
        self.assertIsNotNone(sim.home.data)
        self.assertEqual(sim.home.data["status"], "planned")
        self.assertNotEqual(sim.home.data["candidates"][0]["nodes"], initial_nodes)

        # Running at 20 Hz recalculates every step while keeping other robots static.
        stationary = {k: (r["x"], r["y"]) for k, r in sim.robots.items() if k != "R7"}
        console.dispatch({"op": "play"})
        prev_tick = sim.home.data["planned_tick"]
        prev_rev = sim.home.data["revision"]
        for _ in range(10):
            console.advance()
        self.assertEqual(sim.home.data["status"], "executing")
        self.assertEqual(sim.home.data["planned_tick"], prev_tick + 10)
        self.assertGreaterEqual(sim.home.data["revision"], prev_rev + 10)
        self.assertGreater(sim.home.data["distance_travelled"], 0.0)
        self.assertEqual(
            stationary,
            {k: (r["x"], r["y"]) for k, r in sim.robots.items() if k != "R7"},
        )

        # Pausing mid-run and dragging an enemy preserves execution trace and reroutes.
        console.dispatch({"op": "pause"})
        saved_dist = sim.home.data["distance_travelled"]
        saved_trace_len = len(sim.home.data["trace"])
        mid_nodes = list(sim.home.data["candidates"][0]["nodes"])
        pts = sim.home.data["candidates"][0]["points"]
        block_x, block_y = pts[len(pts) // 2]
        sim.edit("B3", {"x": block_x, "y": block_y, "hp": 200})
        self.assertEqual(sim.home.data["status"], "executing")
        self.assertAlmostEqual(sim.home.data["distance_travelled"], saved_dist)
        self.assertGreaterEqual(len(sim.home.data["trace"]), saved_trace_len)
        self.assertNotEqual(sim.home.data["candidates"][0]["nodes"], mid_nodes)

        console.dispatch({"op": "play"})
        for _ in range(2000):
            if not sim.running:
                break
            console.advance()
        self.assertEqual(sim.home.data["status"], "arrived")
        self.assertTrue(inside(sim.robots["R7"], sim.sites["R_supply"]))
        self.assertGreater(sim.home.data["distance_travelled"], saved_dist)

        # Closing stops live calculation, clears display, and clears velocity.
        sim.reset()
        sim.edit("R7", {"x": 24.3, "y": 8.0})
        console.dispatch({"op": "home_enable"})
        console.dispatch({"op": "play"})
        console.advance()
        self.assertIsNotNone(sim.home.data)
        console.dispatch({"op": "home_disable"})
        self.assertFalse(sim.home.enabled)
        self.assertIsNone(sim.home.data)
        self.assertEqual(sim.home.path, [])
        self.assertEqual((sim.robots["R7"]["vx"], sim.robots["R7"]["vy"]), (0.0, 0.0))

    def test_branch_and_bound_and_edge_cache_match_full_scoring(self):
        config = load_parameters()
        for team, start, enemy_pos in [
            ("R", (24.3, 8.0), (9.35, 2.5)),
            ("R", (14.0, 12.0), (14.0, 13.5)),
            ("B", (3.7, 7.0), (18.65, 12.2)),
        ]:
            sim = Match(strategies={team: "return_home"})
            sim.edit(team + "7", {"x": start[0], "y": start[1]})
            enemy = ("B" if team == "R" else "R") + "3"
            sim.edit(enemy, {"x": enemy_pos[0], "y": enemy_pos[1], "hp": 200})
            full = sim.home.plan(sim, team, enumerate_all=True)
            fast = sim.home.plan(sim, team, enumerate_all=False)
            self.assertEqual(fast["candidates"][0]["nodes"], full["candidates"][0]["nodes"])
            self.assertAlmostEqual(fast["candidates"][0]["score"], full["candidates"][0]["score"])
            scorer = RouteScorer(config, sim.robots, team + "7")
            for candidate in full["candidates"][:10]:
                direct = scorer.score(candidate["points"])
                self.assertAlmostEqual(candidate["score"], direct["score"])
                self.assertAlmostEqual(candidate["exposure"], direct["exposure"])
                self.assertAlmostEqual(candidate["peak"], direct["peak"])
                self.assertEqual(candidate["enemies"], direct["enemies"])
                self.assertEqual(candidate["semantic_regions"], direct["semantic_regions"])


if __name__ == "__main__":
    unittest.main()
