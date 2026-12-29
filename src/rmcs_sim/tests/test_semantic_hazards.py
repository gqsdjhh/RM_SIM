import copy
import itertools
import math
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import yaml
from rmcs_sim.engine import Match
from rmcs_sim.field import free
from rmcs_sim.return_home import RouteScorer, load_parameters
from rmcs_sim.semantic_hazards import REGIONS, HazardScorer, hazard_map


class SemanticHazardTest(unittest.TestCase):
    def setUp(self):
        self.parameters = load_parameters()
        self.parameters["semantic_hazards"]["enabled"] = True
        self.parameters["semantic_hazards"]["influence_radius_m"] = 3.0
        self.parameters["enemy_weights"] = {"1": 0.3, "3": 1.5, "4": 1.5, "7": 1.0}
        self.parameters["scoring"].update(
            distance_weight=1.0,
            enemy_exposure_weight=8.0,
            peak_risk_weight=2.0,
        )
        for region in self.parameters["semantic_hazards"]["regions"].values():
            region.update(enemy_multiplier=3.0)

    def scorer(self, enemies=None, controlled="R7"):
        return HazardScorer(self.parameters, enemies or {}, controlled)

    def route_scorer(self, robots=None, controlled="R7"):
        return RouteScorer(self.parameters, robots or {}, controlled)

    def test_pixel_alignment_and_clipping_to_actual_walkable_map(self):
        geometry = hazard_map()
        self.assertEqual(geometry.display["resolution_m"], 0.1)
        self.assertEqual(geometry.display["source_resolution_m"], 0.05)
        self.assertEqual(
            {r["name"]: r["cell_count"] for r in geometry.display["regions"]},
            {"red_hole": 108, "blue_hole": 108, "red_front_hole": 321, "blue_front_hole": 310},
        )
        for (col, row), name in geometry.cells.items():
            self.assertIn(name, REGIONS)
            self.assertTrue(free((col + 0.5) / 10, (149 - row + 0.5) / 10))

    def test_distance_is_to_cell_boundary_and_zero_inside(self):
        geometry = hazard_map()
        config = self.parameters["semantic_hazards"]
        for point, expected in [((9.35, 3.3), 0.1), ((9.35, 4.2), 1.0), ((9.35, 2.5), 0.0)]:
            self.assertAlmostEqual(
                geometry.proximity("red_hole", point, config)["distance_m"], expected
            )
        for point in [(0.5, 0.5), (8.5, 3.2), (10.1, 2.0), (14.0, 14.0), (18.7, 12.4)]:
            for name in REGIONS:
                full = min(
                    math.hypot(
                        max(x1 - point[0], 0.0, point[0] - x2),
                        max(y1 - point[1], 0.0, point[1] - y2),
                    )
                    for x1, y1, x2, y2 in geometry.regions[name]
                )
                self.assertAlmostEqual(geometry.proximity(name, point, config)["distance_m"], full)

    def test_enemy_nearer_hole_has_greater_multiplier_and_score(self):
        path = [(9.35, 3.25), (9.35, 1.55)]
        scores = []
        for y in (7.0, 4.2, 3.3, 2.5):
            scorer = self.route_scorer({"B3": {"alive": True, "x": 9.35, "y": y}})
            scores.append(scorer.score(path)["score"])
        self.assertTrue(all(a < b for a, b in itertools.pairwise(scores)))
        # Beyond 3 m from the hole, the hole multiplier is strictly 1.0.
        far = self.scorer({"B3": {"alive": True, "x": 9.35, "y": 7.0}})
        self.assertEqual(far.multiplier("red_hole", "B3"), 1.0)

    def test_roles_multiple_enemies_dead_allies_and_radius(self):
        robots = {"B" + n: {"alive": True, "x": 9.35, "y": 2.5} for n in ("1", "3", "4", "7")}
        robots["R3"] = {"alive": True, "x": 9.35, "y": 2.5}
        scorer = self.scorer(robots)
        threat = scorer.threats["red_hole"]
        self.assertAlmostEqual(threat["threat"], 4.3)
        self.assertEqual(
            {e["robot_id"]: e["multiplier"] for e in threat["enemies"]},
            {"B1": 3.0, "B3": 3.0, "B4": 3.0, "B7": 3.0},
        )
        self.assertAlmostEqual(scorer.multiplier("red_hole", "B3"), 3.0)
        self.assertEqual(scorer.multiplier("red_hole", "R3"), 1.0)
        robots["B3"]["alive"] = False
        self.assertAlmostEqual(self.scorer(robots).threats["red_hole"]["threat"], 2.8)
        far = self.scorer({"B3": {"alive": True, "x": 25.0, "y": 12.0}})
        self.assertEqual(far.threats["red_hole"]["threat"], 0.0)
        self.assertEqual(far.threats["red_hole"]["enemies"], [])
        self.assertEqual(far.multiplier("red_hole", "B3"), 1.0)

    def test_hole_pressure_never_checks_walls(self):
        robots = {"B3": {"alive": True, "x": 9.35, "y": 4.2}}
        with (
            patch("rmcs_sim.field.clear", side_effect=AssertionError("scoring must not raycast")),
            patch(
                "rmcs_sim.return_home.clear",
                side_effect=AssertionError("scoring must not raycast"),
            ),
        ):
            scorer = self.route_scorer(robots)
            result = scorer.score([(9.35, 3.25), (9.35, 1.55)])
        enemy = scorer.hazards.threats["red_hole"]["enemies"][0]
        self.assertAlmostEqual(enemy["distance_m"], 1.0)
        self.assertAlmostEqual(enemy["distance_factor"], 2.0 / 3.0)
        self.assertAlmostEqual(enemy["multiplier"], 1.0 + 2.0 * (2.0 / 3.0))
        self.assertAlmostEqual(enemy["effective_weight"], 1.5 * enemy["multiplier"])
        self.assertNotIn("visibility", enemy)
        self.assertNotIn("visible_distance_m", enemy)
        self.assertNotIn("semantic_cost", result)
        self.assertAlmostEqual(
            result["score"],
            result["distance_cost"] + result["risk_cost"] + result["peak_cost"],
        )

    def test_empty_hole_adds_zero_extra_cost(self):
        path = [(9.35, 3.25), (9.35, 1.55)]
        empty = self.route_scorer({}).score(path)
        far_enemy = self.route_scorer({"B3": {"alive": True, "x": 9.35, "y": 6.5}}).score(path)
        disabled_cfg = copy.deepcopy(self.parameters)
        disabled_cfg["semantic_hazards"] = {"enabled": False}
        empty_disabled = RouteScorer(disabled_cfg, {}, "R7").score(path)
        far_disabled = RouteScorer(
            disabled_cfg, {"B3": {"alive": True, "x": 9.35, "y": 6.5}}, "R7"
        ).score(path)
        self.assertAlmostEqual(empty["score"], empty["distance_cost"])
        self.assertAlmostEqual(empty["score"], empty_disabled["score"])
        self.assertAlmostEqual(far_enemy["score"], far_disabled["score"])

    def test_outside_route_does_not_trigger_hole_multiplier(self):
        # B3 is inside red_hole, while the path passes near red_hole without entering it.
        robots = {"B3": {"alive": True, "x": 9.35, "y": 2.5}}
        outside_path = [(8.0, 2.5), (8.4, 2.5)]
        enabled = self.route_scorer(robots).score(outside_path)
        disabled_cfg = copy.deepcopy(self.parameters)
        disabled_cfg["semantic_hazards"] = {"enabled": False}
        disabled = RouteScorer(disabled_cfg, robots, "R7").score(outside_path)
        self.assertEqual(enabled["semantic_regions"], [])
        self.assertAlmostEqual(enabled["score"], disabled["score"])

    def test_teammates_do_not_reduce_hole_enemy_risk(self):
        path = [(9.35, 3.25), (9.35, 1.55)]
        enemy_only = self.route_scorer({"B3": {"alive": True, "x": 9.35, "y": 2.5}}).score(path)
        with_allies = self.route_scorer(
            {
                "B3": {"alive": True, "x": 9.35, "y": 2.5},
                "R3": {"alive": True, "x": 9.35, "y": 2.5},
                "R4": {"alive": True, "x": 9.35, "y": 2.5},
            }
        ).score(path)
        self.assertAlmostEqual(with_allies["risk_cost"], enemy_only["risk_cost"])
        self.assertAlmostEqual(with_allies["peak_cost"], enemy_only["peak_cost"])
        self.assertAlmostEqual(with_allies["score"], enemy_only["score"])

    def test_exact_crossing_length_and_sampling_cannot_skip_a_hole(self):
        robots = {"B3": {"alive": True, "x": 9.35, "y": 2.5}}
        direct = self.route_scorer(robots).score([(9.35, 3.25), (9.35, 1.55)])
        subdivided = self.route_scorer(robots).score([(9.35, 3.25), (9.35, 2.5), (9.35, 1.55)])
        self.assertEqual(direct["semantic_regions"], subdivided["semantic_regions"])
        r = direct["semantic_regions"][0]
        self.assertEqual(r["name"], "red_hole")
        self.assertEqual((r["entries"], r["visits"]), (1, 1))
        self.assertAlmostEqual(r["length_m"], 1.2)
        # Even with huge interval_m, segment splitting ensures hole endpoints are sampled.
        self.parameters["sampling"]["interval_m"] = 100.0
        coarse = self.route_scorer(robots).score([(9.35, 3.25), (9.35, 1.55)])
        disabled_cfg = copy.deepcopy(self.parameters)
        disabled_cfg["semantic_hazards"] = {"enabled": False}
        coarse_disabled = RouteScorer(disabled_cfg, robots, "R7").score(
            [(9.35, 3.25), (9.35, 1.55)]
        )
        self.assertGreater(coarse["risk_cost"], coarse_disabled["risk_cost"])
        self.assertGreater(coarse["peak_cost"], coarse_disabled["peak_cost"])
        self.assertAlmostEqual(coarse["semantic_regions"][0]["length_m"], 1.2)

    def test_reentry_start_inside_zero_length_and_boundary_graze(self):
        scorer = self.scorer()
        result = scorer.describe([(9.35, 3.25), (9.35, 2.5), (9.35, 3.25), (9.35, 2.5)])
        r = result["semantic_regions"][0]
        self.assertEqual((r["entries"], r["visits"]), (2, 2))
        self.assertAlmostEqual(r["length_m"], 2.1)
        inside = scorer.describe([(9.35, 2.5), (9.35, 1.55)])["semantic_regions"][0]
        self.assertEqual((inside["entries"], inside["visits"]), (0, 1))
        self.assertTrue(inside["start_inside"])
        # Zero-length path inside an occupied hole still evaluates start-point peak risk.
        zero_occupied = self.route_scorer({"B3": {"alive": True, "x": 9.35, "y": 2.5}}).score(
            [(9.35, 2.5)]
        )
        self.assertAlmostEqual(zero_occupied["exposure"], 0.0)
        self.assertAlmostEqual(zero_occupied["peak"], 1.5 * 3.0)
        self.assertEqual(scorer.describe([(8.5, 3.2), (10.1, 3.2)])["semantic_regions"], [])

    def test_team_color_does_not_exempt_a_region(self):
        path = [(9.35, 3.25), (9.35, 1.55)]
        red = self.route_scorer({"B3": {"alive": True, "x": 9.35, "y": 2.5}}, "R7").score(path)
        blue = self.route_scorer({"R3": {"alive": True, "x": 9.35, "y": 2.5}}, "B7").score(path)
        self.assertAlmostEqual(red["score"], blue["score"])
        self.assertEqual(red["semantic_regions"], blue["semantic_regions"])

    def test_old_yaml_stays_compatible_and_bad_semantic_parameters_fail(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "config.yaml"
            old = copy.deepcopy(self.parameters)
            old.pop("semantic_hazards")
            path.write_text(yaml.safe_dump(old))
            self.assertEqual(load_parameters(path)["semantic_hazards"], {"enabled": False})
            legacy = copy.deepcopy(self.parameters)
            legacy["sampling"]["require_line_of_sight"] = True
            legacy["semantic_hazards"]["require_line_of_sight"] = True
            legacy["semantic_hazards"]["occluded_multiplier"] = 0.2
            path.write_text(yaml.safe_dump(legacy))
            loaded = load_parameters(path)
            self.assertNotIn("require_line_of_sight", loaded["sampling"])
            self.assertNotIn("require_line_of_sight", loaded["semantic_hazards"])
            self.assertNotIn("occluded_multiplier", loaded["semantic_hazards"])
            for field, value in [
                ("influence_radius_m", 0),
                ("enabled", 1),
            ]:
                bad = copy.deepcopy(self.parameters)
                bad["semantic_hazards"][field] = value
                path.write_text(yaml.safe_dump(bad))
                with self.assertRaises(ValueError):
                    load_parameters(path)
            for bad_mult in (0.5, math.nan):
                bad = copy.deepcopy(self.parameters)
                bad["semantic_hazards"]["regions"]["red_hole"]["enemy_multiplier"] = bad_mult
                path.write_text(yaml.safe_dump(bad))
                with self.assertRaises(ValueError):
                    load_parameters(path)
            bad = copy.deepcopy(self.parameters)
            bad["semantic_hazards"]["regions"]["red_fronthole"] = bad["semantic_hazards"][
                "regions"
            ].pop("red_front_hole")
            path.write_text(yaml.safe_dump(bad))
            with self.assertRaises(ValueError):
                load_parameters(path)

    def test_guarding_a_hole_changes_route_to_safer_hole(self):
        sim = Match(strategies={"R": "return_home"})
        sim.edit("R7", {"x": 24.3, "y": 8.0})
        for key, robot in sim.robots.items():
            robot.update(alive=key == "R7", auto=False)
        with patch("rmcs_sim.return_home.load_parameters", return_value=self.parameters):
            sim.plan_home()
            before = copy.deepcopy(sim.home.data["candidates"][0])
            guarded = next(
                r["name"]
                for r in before["semantic_regions"]
                if r["name"] in ("red_hole", "blue_hole")
            )
            region = next(r for r in hazard_map().display["regions"] if r["name"] == guarded)
            x, y = region["label_point"]
            sim.robots["B3"].update(alive=True, x=x, y=y)
            sim.plan_home()
            after = sim.home.data["candidates"][0]
        self.assertNotEqual(before["nodes"], after["nodes"])
        self.assertNotIn(guarded, {r["name"] for r in after["semantic_regions"]})
        self.assertGreater(after["distance"], before["distance"])
        self.assertGreater(sim.home.data["semantic_hazards"]["threats"][guarded]["threat"], 0.0)
