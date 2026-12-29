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
        self.parameters["semantic_hazards"]["require_line_of_sight"] = False
        self.parameters["enemy_weights"] = {"1": 0.3, "3": 1.5, "4": 1.5, "7": 1.0}
        for region in self.parameters["semantic_hazards"]["regions"].values():
            region.update(entry_cost=10.0, exposure_cost_per_m=4.0, enemy_threat_weight=20.0)

    def scorer(self, enemies=None, controlled="R7"):
        return HazardScorer(self.parameters, enemies or {}, controlled)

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

    def test_enemy_nearer_hole_has_greater_threat_and_score(self):
        path = [(9.35, 3.25), (9.35, 1.55)]
        scores = []
        for y in (7.0, 4.2, 3.3, 2.5):
            scorer = self.scorer({"B3": {"alive": True, "x": 9.35, "y": y}})
            scores.append(scorer.score(path)["semantic_cost"])
        self.assertTrue(all(a < b for a, b in itertools.pairwise(scores)))

    def test_roles_multiple_enemies_dead_allies_and_radius(self):
        robots = {"B" + n: {"alive": True, "x": 9.35, "y": 2.5} for n in ("1", "3", "4", "7")}
        robots["R3"] = {"alive": True, "x": 9.35, "y": 2.5}
        scorer = self.scorer(robots)
        threat = scorer.threats["red_hole"]
        self.assertAlmostEqual(threat["threat"], 4.3)
        self.assertEqual(
            {e["robot_id"]: e["contribution"] for e in threat["enemies"]},
            {"B1": 0.3, "B3": 1.5, "B4": 1.5, "B7": 1.0},
        )
        robots["B3"]["alive"] = False
        self.assertAlmostEqual(self.scorer(robots).threats["red_hole"]["threat"], 2.8)
        far = self.scorer({"B3": {"alive": True, "x": 25.0, "y": 12.0}}).threats["red_hole"]
        self.assertEqual(far["threat"], 0.0)
        self.assertEqual(far["enemies"], [])

    def test_visibility_reduces_pressure_but_does_not_erase_baseline(self):
        self.parameters["semantic_hazards"]["require_line_of_sight"] = True
        robots = {"B3": {"alive": True, "x": 9.35, "y": 4.2}}
        with patch("rmcs_sim.semantic_hazards.clear", return_value=True):
            visible = self.scorer(robots)
        with patch("rmcs_sim.semantic_hazards.clear", return_value=False):
            occluded = self.scorer(robots)
        v = visible.threats["red_hole"]["threat"]
        o = occluded.threats["red_hole"]["threat"]
        self.assertAlmostEqual(o / v, 0.2, places=6)
        self.assertEqual(occluded.threats["red_hole"]["enemies"][0]["visibility"], "occluded")
        result = occluded.score([(9.35, 3.25), (9.35, 1.55)])
        self.assertGreater(result["semantic_cost"], 14.8)
        self.parameters["semantic_hazards"]["occluded_multiplier"] = 0.0
        with patch("rmcs_sim.semantic_hazards.clear", return_value=False):
            blocked = self.scorer(robots)
        self.assertAlmostEqual(blocked.score([(9.35, 3.25), (9.35, 1.55)])["semantic_cost"], 14.8)

    def test_exact_crossing_length_and_waypoint_subdivision(self):
        scorer = self.scorer({"B3": {"alive": True, "x": 9.35, "y": 2.5}})
        direct = scorer.score([(9.35, 3.25), (9.35, 1.55)])
        subdivided = scorer.score([(9.35, 3.25), (9.35, 2.5), (9.35, 1.55)])
        self.assertEqual(direct, subdivided)
        self.assertEqual(len(direct["semantic_regions"]), 1)
        r = direct["semantic_regions"][0]
        self.assertEqual(r["name"], "red_hole")
        self.assertEqual((r["entries"], r["visits"]), (1, 1))
        self.assertAlmostEqual(r["length_m"], 1.2)
        self.assertAlmostEqual(r["enemy_cost"], 30.0)
        self.assertAlmostEqual(direct["semantic_cost"], 44.8)
        self.assertEqual(scorer.score([(2.45, 5.0), (3.25, 5.15)])["semantic_cost"], 0.0)

    def test_reentry_start_inside_zero_length_and_boundary_graze(self):
        scorer = self.scorer()
        result = scorer.score([(9.35, 3.25), (9.35, 2.5), (9.35, 3.25), (9.35, 2.5)])
        r = result["semantic_regions"][0]
        self.assertEqual((r["entries"], r["visits"]), (2, 2))
        self.assertAlmostEqual(r["length_m"], 2.1)
        inside = scorer.score([(9.35, 2.5), (9.35, 1.55)])["semantic_regions"][0]
        self.assertEqual((inside["entries"], inside["visits"]), (0, 1))
        self.assertTrue(inside["start_inside"])
        self.assertAlmostEqual(inside["cost"], 2.0)
        self.assertEqual(scorer.score([(9.35, 2.5)])["semantic_cost"], 0.0)
        self.assertEqual(scorer.score([(8.5, 3.2), (10.1, 3.2)])["semantic_cost"], 0.0)

    def test_team_color_does_not_exempt_a_region(self):
        path = [(9.35, 3.25), (9.35, 1.55)]
        red = self.scorer({"B3": {"alive": True, "x": 9.35, "y": 2.5}}, "R7").score(path)
        blue = self.scorer({"R3": {"alive": True, "x": 9.35, "y": 2.5}}, "B7").score(path)
        self.assertEqual(red, blue)

    def test_total_includes_semantics_and_sampling_cannot_skip_a_hole(self):
        self.parameters["sampling"]["interval_m"] = 100.0
        result = RouteScorer(self.parameters, {}, "R7").score([(9.35, 3.25), (9.35, 1.55)])
        self.assertAlmostEqual(
            result["score"],
            result["distance_cost"]
            + result["risk_cost"]
            + result["peak_cost"]
            + result["semantic_cost"],
        )
        self.assertAlmostEqual(result["semantic_regions"][0]["length_m"], 1.2)
        self.parameters["semantic_hazards"] = {"enabled": False}
        disabled = RouteScorer(self.parameters, {}, "R7").score([(9.35, 3.25), (9.35, 1.55)])
        self.assertEqual(disabled["semantic_cost"], 0.0)
        self.assertAlmostEqual(disabled["score"], 1.7)

    def test_old_yaml_stays_compatible_and_bad_semantic_parameters_fail(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "config.yaml"
            old = copy.deepcopy(self.parameters)
            old.pop("semantic_hazards")
            path.write_text(yaml.safe_dump(old))
            self.assertEqual(load_parameters(path)["semantic_hazards"], {"enabled": False})
            for field, value in [
                ("influence_radius_m", 0),
                ("occluded_multiplier", 1.1),
                ("enabled", 1),
                ("require_line_of_sight", "yes"),
            ]:
                bad = copy.deepcopy(self.parameters)
                bad["semantic_hazards"][field] = value
                path.write_text(yaml.safe_dump(bad))
                with self.assertRaises(ValueError):
                    load_parameters(path)
            bad = copy.deepcopy(self.parameters)
            bad["semantic_hazards"]["regions"]["red_hole"]["entry_cost"] = math.nan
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

    def test_guarding_a_hole_changes_route_with_other_enemy_costs_disabled(self):
        sim = Match(strategies={"R": "return_home"})
        sim.edit("R7", {"x": 24.3, "y": 8.0})
        for key, robot in sim.robots.items():
            robot.update(alive=key == "R7", auto=False)
        self.parameters["scoring"].update(enemy_exposure_weight=0.0, peak_risk_weight=0.0)
        for weights in self.parameters["semantic_hazards"]["regions"].values():
            weights.update(entry_cost=0.0, exposure_cost_per_m=0.0, enemy_threat_weight=100.0)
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
