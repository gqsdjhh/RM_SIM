import unittest

from rmcs_sim.field import clear, free, inside, read
from rmcs_sim.navigation import route


class NavigationTest(unittest.TestCase):
    def test_all_spawn_routes_and_rotational_symmetry(self):
        starts = read("scenarios.json")["start"]["red"]
        for name, zone in read("config.json")["sites_red"].items():
            opposite = dict(zone, x=28 - zone["x"], y=15 - zone["y"])
            if "polygon" in zone:
                opposite["polygon"] = [[28-x, 15-y] for x,y in zone["polygon"]]
            for number, (rx, ry, _) in starts.items():
                for side, start in (("R", (rx, ry)), ("B", (28 - rx, 15 - ry))):
                    with self.subTest(robot=side + number, zone=name):
                        x, y = start
                        path = route(x, y, zone)
                        mirrored = route(28 - x, 15 - y, opposite)
                        self.assertEqual(len(path), len(mirrored))
                        for (u, v), (a, b) in zip(path, mirrored):
                            self.assertAlmostEqual(u, 28 - a)
                            self.assertAlmostEqual(v, 15 - b)
                            self.assertTrue(free(u, v) and clear(x, y, u, v))
                            self.assertTrue(free(a, b) and clear(28 - x, 15 - y, a, b))
                            x, y = u, v
                        self.assertTrue(inside({"x": x, "y": y}, zone))
                        if path:
                            # Leave enough room for the follower to stop a little early.
                            for delta in (-0.15, 0.15):
                                self.assertTrue(inside({"x": x + delta, "y": y}, zone))
                                self.assertTrue(inside({"x": x, "y": y + delta}, zone))

    def test_occupied_and_unreachable_goals(self):
        supply = read("config.json")["sites_red"]["supply"]
        self.assertEqual(route(supply["x"], supply["y"], supply), [])
        self.assertEqual(route(14, 7.5, supply), [])
        self.assertEqual(route(4.3, 7.5, {"x": 14, "y": 7.5, "radius": 0.2}), [])

    def test_path_does_not_mutate_shared_navigation_data(self):
        zone = read("config.json")["sites_red"]["highland"]
        path = route(17, 7.5, zone)
        self.assertGreater(len(path), 1)
        expected = path.copy()
        path.pop()
        self.assertEqual(route(17, 7.5, zone), expected)
