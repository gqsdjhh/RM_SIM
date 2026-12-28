import math
import unittest

from rmcs_sim.engine import SCENES, Match
from rmcs_sim.field import GRID, clear, free, read


def step(sim, n):
    for _ in range(n):
        sim.step()


def stationary_match(**kwargs):
    """Keep team decisions out of isolated rule tests."""
    m = Match(**kwargs)
    for key, r in m.robots.items():
        if r["mode"] == "ai":
            m.edit(key, {"mode": "static"})
    return m


def arrange_duel(m):
    m.edit("R7", {"mode": "static", "x": 12.3, "y": 10.65, "yaw": 0.0})
    m.edit("B3", {"mode": "static", "x": 15.0, "y": 10.65, "yaw": math.pi})


class ArenaTest(unittest.TestCase):
    def test_map_and_start(self):
        self.assertEqual(sum(x.count(".") for x in GRID), 28414)
        self.assertEqual(GRID, [x[::-1] for x in GRID[::-1]])
        # Both removed wall sections must allow movement and line of sight.
        for x, y in ((5.0, 10.35), (9.05, 12.05)):
            self.assertTrue(free(x, y))
            self.assertTrue(clear(x, y - 0.5, x, y + 0.5))
            self.assertTrue(free(28 - x, 15 - y))
            self.assertTrue(clear(28 - x, 15 - y - 0.5, 28 - x, 15 - y + 0.5))
        self.assertFalse(free(13.0, 13.95))
        self.assertFalse(free(15.0, 1.05))
        self.assertFalse(free(14.0, 7.5))
        self.assertFalse(free(28.0, 5.0))
        self.assertFalse(free(2.0, -1.0))
        self.assertEqual(set(SCENES), {"start"})
        m = Match()
        self.assertEqual(m.scenario, "start")
        self.assertEqual(m.tick, 0)
        self.assertEqual(len(m.robots), 8)
        self.assertTrue(all(r["mode"] == "ai" for r in m.robots.values()))
        self.assertTrue(all(free(r["x"], r["y"]) for r in m.robots.values()))
        for n in "1347":
            red, blue = m.robots["R" + n], m.robots["B" + n]
            self.assertAlmostEqual(red["x"] + blue["x"], 28)
            self.assertAlmostEqual(red["y"] + blue["y"], 15)
        with self.assertRaises(ValueError):
            m.reset("unknown")

    def test_edit_is_atomic(self):
        m = stationary_match()
        arrange_duel(m)
        before = m.snapshot()
        for fields in [
            {"x": 14, "y": 7.5, "hp": 3},
            {"hp": 401},
            {"allowance": -1},
            {"allowance": 2.2},
            {"yaw": math.nan},
            {"mode": "bad"},
        ]:
            with self.assertRaises(ValueError):
                m.edit("R7", fields)
            self.assertEqual(m.snapshot(), before)
        m.edit("R7", {"allowance": 0})
        m.step()
        self.assertEqual(m.robots["R7"]["shots"], 0)

    def test_boundary_and_wrap(self):
        m = Match()
        m.cfg["structures"] = False
        m.edit("R7", {"x": 12.3, "y": 10.65, "yaw": math.radians(10)})
        m.edit("B3", {"x": 15.0, "y": 10.65, "yaw": math.radians(-179)})
        self.assertEqual(m.target("R7"), "B3")
        self.assertEqual(m.target("B3"), "R7")
        m.edit("R7", {"yaw": math.radians(10.001)})
        self.assertEqual(m.target("R7"), "")

    def test_wall_and_range(self):
        self.assertFalse(clear(11.0, 7.5, 17.0, 7.5))
        m = Match()
        m.edit("R7", {"x": 11.0, "y": 7.5, "yaw": 0.0})
        m.edit("B3", {"x": 17.0, "y": 7.5})
        self.assertEqual(m.target("R7"), "")
        arrange_duel(m)
        self.assertEqual(m.target("R7"), "B3")
        m.cfg["range_m"] = 2.5
        self.assertEqual(m.target("R7"), "")

    def test_no_target_type_priority(self):
        m = Match()
        m.edit("R7", {"x": 12.4, "y": 11.4, "yaw": 0})
        m.edit("B3", {"x": 14.4, "y": 11.5})
        self.assertEqual(m.target("R7"), "B_outpost")
        m.edit("R7", {"yaw": math.atan2(0.1, 2)})
        self.assertEqual(m.target("R7"), "B3")
        m.edit("B3", {"x": 14.4, "y": 11.4})
        m.edit("R7", {"yaw": 0.0})
        self.assertEqual(m.target("R7"), "B3")

    def test_simultaneous_kill_and_hit(self):
        m = stationary_match()
        arrange_duel(m)
        m.cfg["hit_probability"] = 1.0
        for k in ("R7", "B3"):
            m.edit(k, {"hp": 10})
        m.step()
        for k in ("R7", "B3"):
            self.assertEqual(m.robots[k]["hp"], 0)
            self.assertEqual(m.robots[k]["hits"], 1)
            self.assertEqual(m.damage[k[0]], 10)
        step(m, 10)
        self.assertEqual(m.robots["R7"]["shots"], 1)

    def test_no_ammo_for_heavy(self):
        m = stationary_match()
        m.edit("B3", {"x": 15.0, "y": 10.65})
        m.edit("R1", {"allowance": 50, "auto": True, "x": 12.3, "y": 10.65})
        m.step()
        self.assertFalse(m.robots["R1"]["auto"])
        self.assertEqual(m.robots["R1"]["shots"], 0)

    def test_seed_and_rate(self):
        m = Match()
        arrange_duel(m)
        step(m, 20)
        a = m.robots["R7"].copy()
        self.assertEqual(a["shots"], 5)
        self.assertEqual(a["allowance"], 295)
        m.reset()
        arrange_duel(m)
        step(m, 20)
        self.assertEqual(a, m.robots["R7"])

    def test_command_clamp_timeout_and_mode(self):
        m = stationary_match(ros_robots=["R7"])
        self.assertFalse(m.command("R3", 1.0, 0.0, 0.0))
        self.assertTrue(m.command("R7", 100.0, 100.0, 2.0))
        m.step()
        r = m.robots["R7"]
        self.assertAlmostEqual(math.hypot(r["vx"], r["vy"]), 3.0)
        self.assertAlmostEqual(r["yaw"], math.radians(18.0))
        step(m, 5)
        self.assertEqual(r["vx"], 0.0)
        m.edit("R7", {"mode": "manual"})
        self.assertFalse(m.command("R7", 1.0, 0.0, 0.0))
        self.assertTrue(m.command("R7", 1.0, 0.0, 0.0, "manual"))
        with self.assertRaises(ValueError):
            m.command("R7", math.inf, 0.0, 0.0, "manual")

    def test_no_wall_tunneling(self):
        m = stationary_match(ros_robots=["R7"])
        m.edit("R7", {"x": 11.0, "y": 7.5})
        m.cfg["max_speed_mps"] = 200.0
        self.assertTrue(m.command("R7", 120.0, 0.0, 0.0))
        m.step()
        self.assertAlmostEqual(m.robots["R7"]["x"], 11.0)
        self.assertTrue(m.robots["R7"]["blocked"])

    def test_freeze_retreat_capture_and_score(self):
        m = stationary_match()
        m.edit("R7", {"x": 16.75, "y": 12.05, "auto": False})
        p = m.positions["B_outpost"]
        step(m, 50)
        self.assertEqual(p["progress"], 0.5)
        m.edit("B7", {"x": 16.9, "y": 7.5})
        step(m, 15)
        self.assertTrue(p["contested"])
        self.assertEqual(p["progress"], 0.5)
        m.edit("R7", {"x": 13.0, "y": 10.7})
        step(m, 20)
        self.assertEqual(p["progress"], 0.3)
        m.edit("B7", {"x": 19.6, "y": 9.6})
        m.edit("R7", {"x": 16.75, "y": 12.05})
        step(m, 70)
        self.assertEqual(p["controller"], "R")
        self.assertFalse(m.positions["B_base"]["shield"])
        self.assertEqual(m.score["R"], 0)
        step(m, 20)
        self.assertEqual(m.score["R"], 1)
        m.edit("R7", {"hp": 0})
        step(m, 100)
        self.assertEqual(p["controller"], "B")
        self.assertTrue(m.positions["B_base"]["shield"])

    def test_rebuild_and_base(self):
        m = stationary_match()
        m.cfg["hit_probability"] = 1.0
        self.assertTrue(m.positions["B_base"]["shield"])
        m.edit("R7", {"x": 12.4, "y": 11.4, "yaw": 0})
        p = m.positions["B_outpost"]
        p["hp"] = 20
        m.step()
        self.assertEqual((p["owner"], p["hp"]), ("R", 500))
        self.assertFalse(m.positions["B_base"]["shield"])
        m.edit("R7", {"x": 23.8, "y": 7.5, "yaw": 0})
        m.positions["B_base"]["hp"] = 20
        step(m, 5)
        self.assertIn("红方胜", m.result)
        self.assertFalse(m.running)

    def test_supply_bank(self):
        m = stationary_match()
        step(m, 65 * m.hz)
        m.edit("R7", {"x": 2.1, "y": 1.7, "hp": 80, "allowance": 12})
        step(m, 20)
        self.assertEqual(m.robots["R7"]["hp"], 120)
        self.assertEqual(m.robots["R7"]["allowance"], 112)
        step(m, 20)
        self.assertEqual(m.robots["R7"]["allowance"], 112)

    def test_tiebreak_and_end(self):
        c = read("config.json")
        c["duration_s"] = 1
        m = Match("start", cfg=c)
        m.score["B"] = 1
        m.damage["R"] = 500
        m.positions["B_base"]["hp"] = 9000
        step(m, 100)
        self.assertIn("蓝方胜", m.result)
        self.assertEqual(m.tick, 20)
        self.assertEqual(m.remaining, 0.0)
        m.reset()
        step(m, 20)
        self.assertEqual(m.result, "平局")

    def test_double_base_and_outpost_score(self):
        m = stationary_match()
        m.edit("R7", {"x": 16.75, "y": 12.05, "auto": False})
        m.edit("R3", {"x": 23.9, "y": 7.5, "auto": False})
        for n in "1347":
            m.edit("B" + n, {"hp": 0})
        step(m, 100)
        self.assertEqual(m.positions["B_base"]["controller"], "R")
        step(m, 19)
        self.assertEqual(m.score["R"], 0)
        m.step()
        self.assertEqual(m.score["R"], 4)

    def test_external_robot_selection_survives_reset(self):
        m = Match("start", ros_robots=["B7", "R4"])
        m.reset()
        self.assertEqual({k for k, v in m.robots.items() if v["mode"] == "ros"}, {"B7", "R4"})

    def test_polygon_occupation_excludes_old_circle(self):
        m = stationary_match()
        # West of the blue outpost was inside the old 1.55 m disk.
        point = {"x": 15.85, "y": 11.35}
        self.assertTrue(free(point["x"], point["y"]))
        from rmcs_sim.field import inside
        self.assertFalse(inside(point, m.sites["B_outpost"]))
        self.assertFalse(inside(point, m.sites["B_highland"]))
        m.edit("R7", {**point, "auto": False})
        step(m, 100)
        self.assertEqual(m.positions["B_outpost"]["progress"], 0)
        m.edit("R7", {"x": 16.75, "y": 12.05})
        step(m, 100)
        self.assertEqual(m.positions["B_outpost"]["controller"], "R")

    def test_crossing_highland_does_not_capture(self):
        from rmcs_sim.field import inside
        m = stationary_match()
        for team, point, enemy in (
            ("R", (8.65, 7.5), "B"),
            ("B", (19.35, 7.5), "R"),
        ):
            self.assertTrue(free(*point))
            self.assertTrue(inside({"x": point[0], "y": point[1]}, m.sites[team + "_crossing_highland"]))
            m.edit(enemy + "7", {"x": point[0], "y": point[1], "auto": False})
        step(m, 120)
        for team in ("R", "B"):
            for kind in ("base", "outpost"):
                self.assertEqual(m.positions[team + "_" + kind]["count"], 0)
                self.assertEqual(m.positions[team + "_" + kind]["controller"], team)
