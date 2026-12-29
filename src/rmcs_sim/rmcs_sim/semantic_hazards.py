"""Semantic choke-point geometry, enemy proximity and exact route intersections."""

import itertools
import math
from functools import lru_cache

from .field import GRID, clear, read

REGIONS = ("red_hole", "blue_hole", "red_front_hole", "blue_front_hole")


def validate_parameters(config):
    if not isinstance(config, dict) or type(config.get("enabled")) is not bool:
        raise ValueError("semantic_hazards.enabled 必须为布尔值")
    if config == {"enabled": False}:
        return
    if set(config) != {
        "enabled",
        "influence_radius_m",
        "require_line_of_sight",
        "occluded_multiplier",
        "regions",
    }:
        raise ValueError("危险区配置字段不完整或包含未知字段")
    radius = config["influence_radius_m"]
    multiplier = config["occluded_multiplier"]
    if type(radius) not in (int, float) or not math.isfinite(radius) or radius <= 0:
        raise ValueError("危险区影响半径必须为有限正数")
    if (
        type(multiplier) not in (int, float)
        or not math.isfinite(multiplier)
        or not 0 <= multiplier <= 1
    ):
        raise ValueError("遮挡系数必须为 0 到 1 的有限数值")
    if type(config["require_line_of_sight"]) is not bool:
        raise ValueError("危险区视线开关必须为布尔值")
    regions = config["regions"]
    if not isinstance(regions, dict) or set(regions) != set(REGIONS):
        raise ValueError("危险区必须包括 red_hole、blue_hole、red_front_hole、blue_front_hole")
    for values in regions.values():
        if not isinstance(values, dict) or set(values) != {
            "entry_cost",
            "exposure_cost_per_m",
            "enemy_threat_weight",
        }:
            raise ValueError("每个危险区必须配置进入、暴露、敌方威胁三项代价")
        if any(
            type(v) not in (int, float) or not math.isfinite(v) or v < 0 for v in values.values()
        ):
            raise ValueError("危险区代价必须为有限非负数")


class HazardMap:
    def __init__(self, asset):
        self.width, self.height = asset["width"], asset["height"]
        self.resolution = asset["resolution_m"]
        if (self.width, self.height, self.resolution, asset["origin"], asset["row_origin"]) != (
            280,
            150,
            0.1,
            [0.0, 0.0],
            "top_left",
        ):
            raise ValueError("危险区栅格与当前仿真坐标不一致")
        self.segment_cache = {}
        names = [region["name"] for region in asset["regions"]]
        if len(names) != len(REGIONS) or set(names) != set(REGIONS):
            raise ValueError("危险区域名称不完整或重复")
        self.cells = {}
        self.regions = {}
        self.display = {k: v for k, v in asset.items() if k != "regions"}
        self.display["regions"] = []
        for region in asset["regions"]:
            name = region["name"]
            bounds = []
            active = set()
            for row, start, end in region["runs"]:
                if not 0 <= row < self.height or not 0 <= start <= end < self.width:
                    raise ValueError("危险区栅格越界: " + name)
                for col in range(start, end + 1):
                    if GRID[row][col] != ".":
                        continue
                    if (col, row) in self.cells:
                        raise ValueError("危险区发生重叠")
                    self.cells[col, row] = name
                    active.add((col, row))
                    bounds.append((col / 10, (149 - row) / 10, (col + 1) / 10, (150 - row) / 10))
            if not bounds:
                raise ValueError("危险区没有可通行部分: " + name)
            self.regions[name] = bounds
            runs = []
            for row, group in itertools.groupby(
                sorted(active, key=lambda p: (p[1], p[0])), key=lambda p: p[1]
            ):
                cols = [p[0] for p in group]
                start = previous = cols[0]
                for col in cols[1:]:
                    if col != previous + 1:
                        runs.append([row, start, previous])
                        start = col
                    previous = col
                runs.append([row, start, previous])
            centers = [((x1 + x2) / 2, (y1 + y2) / 2) for x1, y1, x2, y2 in bounds]
            mean = (
                sum(p[0] for p in centers) / len(centers),
                sum(p[1] for p in centers) / len(centers),
            )
            label_point = min(centers, key=lambda p: math.dist(p, mean))
            self.display["regions"].append(
                {k: region[k] for k in ("name", "label", "short_label", "color")}
                | {"runs": runs, "cell_count": len(bounds), "label_point": label_point}
            )
        if set(self.regions) != set(REGIONS):
            raise ValueError("危险区域名称不完整或重复")

    def at(self, point):
        return self.cells.get((math.floor(point[0] * 10), 149 - math.floor(point[1] * 10)))

    def pieces(self, a, b):
        """Exact half-open cell traversal; results preserve outside gaps and visit order."""
        key = (a, b)
        if key in self.segment_cache:
            return self.segment_cache[key]
        length = math.dist(a, b)
        if length < 1e-10:
            return ()
        dx, dy = b[0] - a[0], b[1] - a[1]
        ts = [0.0, 1.0]
        for start, end, delta in ((a[0], b[0], dx), (a[1], b[1], dy)):
            if abs(delta) < 1e-12:
                continue
            for i in range(math.floor(min(start, end) * 10) + 1, math.ceil(max(start, end) * 10)):
                t = (i / 10 - start) / delta
                if 1e-10 < t < 1 - 1e-10:
                    ts.append(t)
        ts = sorted(set(ts))
        result = []
        for ta, tb in itertools.pairwise(ts):
            if tb - ta < 1e-12:
                continue
            mid = (ta + tb) / 2
            name = self.at((a[0] + mid * dx, a[1] + mid * dy))
            distance = length * (tb - ta)
            if result and result[-1][0] == name:
                result[-1] = (name, result[-1][1] + distance)
            else:
                result.append((name, distance))
        if len(self.segment_cache) >= 4096:
            self.segment_cache.clear()
        self.segment_cache[key] = tuple(result)
        return self.segment_cache[key]

    def proximity(self, name, point, config):
        candidates = []
        for x1, y1, x2, y2 in self.regions[name]:
            nearest = (max(x1, min(x2, point[0])), max(y1, min(y2, point[1])))
            # Closed rectangles give an exact distance; ray endpoints stay inside free cells.
            interior = (
                max(x1 + 1e-7, min(x2 - 1e-7, point[0])),
                max(y1 + 1e-7, min(y2 - 1e-7, point[1])),
            )
            candidates.append((math.dist(point, nearest), interior, ((x1 + x2) / 2, (y1 + y2) / 2)))
        candidates.sort()
        distance = candidates[0][0]
        radius = config["influence_radius_m"]
        factor = max(0.0, 1 - distance / radius)
        if not factor or not config["require_line_of_sight"]:
            return {
                "distance_m": distance,
                "visible_distance_m": None,
                "visibility": "unchecked" if factor else "out_of_range",
                "distance_factor": factor,
                "influence": factor,
            }
        visible_distance = None
        for d, interior, center in candidates:
            if d >= radius:
                break
            if visible_distance is not None and d >= visible_distance:
                break
            for target in (interior, center):
                target_distance = math.dist(point, target)
                if target_distance < radius and clear(*point, *target):
                    visible_distance = min(
                        visible_distance if visible_distance is not None else radius,
                        target_distance,
                    )
        visible_factor = (
            0.0 if visible_distance is None else max(0.0, 1 - visible_distance / radius)
        )
        influence = max(factor * config["occluded_multiplier"], visible_factor)
        return {
            "distance_m": distance,
            "visible_distance_m": visible_distance,
            "visibility": "visible" if visible_distance is not None else "occluded",
            "distance_factor": factor,
            "influence": influence,
        }


@lru_cache(maxsize=1)
def hazard_map():
    return HazardMap(read("semantic_hazards.json"))


class HazardScorer:
    def __init__(self, parameters, robots, controlled):
        self.config = parameters.get("semantic_hazards", {"enabled": False})
        self.map = hazard_map() if self.config["enabled"] else None
        self.threats = {}
        if self.map is None:
            return
        for name in REGIONS:
            enemies = []
            for key, robot in sorted(robots.items()):
                if key[0] == controlled[0] or not robot["alive"]:
                    continue
                proximity = self.map.proximity(name, (robot["x"], robot["y"]), self.config)
                if not proximity["distance_factor"]:
                    continue
                weight = parameters["enemy_weights"][key[1]]
                enemies.append(
                    dict(
                        robot_id=key,
                        weight=weight,
                        contribution=weight * proximity["influence"],
                        **proximity,
                    )
                )
            self.threats[name] = {
                "threat": sum(e["contribution"] for e in enemies),
                "enemies": enemies,
            }

    def snapshot(self):
        return {
            "enabled": self.map is not None,
            "threats": self.threats,
            "map": self.map.display if self.map else None,
        }

    def score(self, points):
        if self.map is None:
            return {"semantic_cost": 0.0, "semantic_regions": []}
        previous = self.map.at(points[0])
        first = True
        totals = {}
        for a, b in itertools.pairwise(points):
            for name, length in self.map.pieces(tuple(a), tuple(b)):
                if name is not None:
                    record = totals.setdefault(
                        name,
                        {
                            "name": name,
                            "length_m": 0.0,
                            "entries": 0,
                            "visits": 0,
                            "start_inside": name == self.map.at(points[0]),
                        },
                    )
                    if first or previous != name:
                        record["visits"] += 1
                        if not (first and previous == name):
                            record["entries"] += 1
                    record["length_m"] += length
                previous = name
                first = False
        regions = []
        for name in REGIONS:
            if name not in totals:
                continue
            result = totals[name]
            weights = self.config["regions"][name]
            threat = self.threats[name]["threat"]
            result.update(
                threat=threat,
                entry_cost=result["entries"] * weights["entry_cost"],
                exposure_cost=result["length_m"] * weights["exposure_cost_per_m"],
                enemy_cost=result["visits"] * threat * weights["enemy_threat_weight"],
            )
            result["cost"] = result["entry_cost"] + result["exposure_cost"] + result["enemy_cost"]
            regions.append(result)
        return {"semantic_cost": sum(r["cost"] for r in regions), "semantic_regions": regions}
