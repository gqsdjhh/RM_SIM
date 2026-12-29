"""Semantic choke-point geometry, enemy proximity and exact route intersections."""

import itertools
import math
from functools import lru_cache

from .field import GRID, read

REGIONS = ("red_hole", "blue_hole", "red_front_hole", "blue_front_hole")
REGION_INDEX = {name: index + 1 for index, name in enumerate(REGIONS)}


def validate_parameters(config):
    if not isinstance(config, dict) or type(config.get("enabled")) is not bool:
        raise ValueError("semantic_hazards.enabled 必须为布尔值")
    if config == {"enabled": False}:
        return
    if set(config) != {
        "enabled",
        "influence_radius_m",
        "regions",
    }:
        raise ValueError("危险区配置字段不完整或包含未知字段")
    radius = config["influence_radius_m"]
    if type(radius) not in (int, float) or not math.isfinite(radius) or radius <= 0:
        raise ValueError("危险区影响半径必须为有限正数")
    regions = config["regions"]
    if not isinstance(regions, dict) or set(regions) != set(REGIONS):
        raise ValueError("危险区必须包括 red_hole、blue_hole、red_front_hole、blue_front_hole")
    for values in regions.values():
        if not isinstance(values, dict) or set(values) != {"enemy_multiplier"}:
            raise ValueError("每个危险区必须配置 enemy_multiplier")
        multiplier = values["enemy_multiplier"]
        if type(multiplier) not in (int, float) or not math.isfinite(multiplier) or multiplier < 1.0:
            raise ValueError("危险区敌人倍率必须为大于等于 1 的有限数")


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
        self.pieces_cache = {}
        names = [region["name"] for region in asset["regions"]]
        if len(names) != len(REGIONS) or set(names) != set(REGIONS):
            raise ValueError("危险区域名称不完整或重复")
        self.cells = {}
        self.regions = {}
        self.boundary_regions = {}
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
            self.regions[name] = tuple(bounds)
            # An external point's closest boundary point always lies on a cell missing at least one neighbor.
            self.boundary_regions[name] = tuple(
                (col / 10, (149 - row) / 10, (col + 1) / 10, (150 - row) / 10)
                for col, row in active
                if not all(
                    nb in active
                    for nb in ((col - 1, row), (col + 1, row), (col, row - 1), (col, row + 1))
                )
            )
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

    def segments(self, a, b):
        """Exact half-open cell traversal; returns ((region_name_or_None, sub_a, sub_b), ...)."""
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
        merged = []
        for ta, tb in itertools.pairwise(ts):
            if tb - ta < 1e-12:
                continue
            mid = (ta + tb) / 2
            name = self.at((a[0] + mid * dx, a[1] + mid * dy))
            if merged and merged[-1][0] == name:
                merged[-1] = (name, merged[-1][1], tb)
            else:
                merged.append((name, ta, tb))
        result = tuple(
            (
                name,
                a if ta == 0.0 else (a[0] + ta * dx, a[1] + ta * dy),
                b if tb == 1.0 else (a[0] + tb * dx, a[1] + tb * dy),
            )
            for name, ta, tb in merged
        )
        if len(self.segment_cache) >= 4096:
            self.segment_cache.clear()
            self.pieces_cache.clear()
        self.segment_cache[key] = result
        self.pieces_cache[key] = tuple((name, math.dist(sa, sb)) for name, sa, sb in result)
        return result

    def pieces(self, a, b):
        """Exact half-open cell traversal; results preserve outside gaps and visit order."""
        key = (a, b)
        if key not in self.pieces_cache:
            self.segments(a, b)
        return self.pieces_cache.get(key, ())

    def proximity(self, name, point, config):
        # Distance to the union of walkable cell rectangles, including their boundaries.
        if self.at(point) == name:
            distance = 0.0
        else:
            px, py = point
            distance = min(
                math.hypot(max(x1 - px, 0.0, px - x2), max(y1 - py, 0.0, py - y2))
                for x1, y1, x2, y2 in self.boundary_regions[name]
            )
        factor = max(0.0, 1 - distance / config["influence_radius_m"])
        return {"distance_m": distance, "distance_factor": factor, "influence": factor}


@lru_cache(maxsize=1)
def hazard_map():
    return HazardMap(read("semantic_hazards.json"))


class HazardScorer:
    def __init__(self, parameters, robots, controlled):
        self.config = parameters.get("semantic_hazards", {"enabled": False})
        self.map = hazard_map() if self.config["enabled"] else None
        self.threats = {}
        self.multipliers = {}
        self.multiplier_table = {}
        if self.map is None:
            return
        for name in REGIONS:
            max_mult = self.config["regions"][name]["enemy_multiplier"]
            enemies = []
            region_mults = {}
            for key, robot in sorted(robots.items()):
                if key[0] == controlled[0] or not robot["alive"]:
                    continue
                proximity = self.map.proximity(name, (robot["x"], robot["y"]), self.config)
                if not proximity["distance_factor"]:
                    continue
                weight = parameters["enemy_weights"][key[1]]
                multiplier = 1.0 + (max_mult - 1.0) * proximity["distance_factor"]
                region_mults[key] = multiplier
                enemies.append(
                    dict(
                        robot_id=key,
                        weight=weight,
                        multiplier=multiplier,
                        effective_weight=weight * multiplier,
                        contribution=weight * proximity["influence"],
                        **proximity,
                    )
                )
            self.multipliers[name] = region_mults
            self.threats[name] = {
                "threat": sum(e["contribution"] for e in enemies),
                "enemies": enemies,
            }
        for key, robot in robots.items():
            if key[0] == controlled[0] or not robot["alive"]:
                continue
            self.multiplier_table[key] = (
                1.0,
                *(self.multipliers[name].get(key, 1.0) for name in REGIONS),
            )
        self._region_meta = {
            name: {
                "threat": self.threats[name]["threat"],
                "enemy_multiplier": self.config["regions"][name]["enemy_multiplier"],
                "amplified_enemies": len(self.threats[name]["enemies"]),
            }
            for name in REGIONS
        }

    def multiplier(self, region, robot_id):
        if self.map is None or region is None:
            return 1.0
        return self.multipliers.get(region, {}).get(robot_id, 1.0)

    def snapshot(self):
        return {
            "enabled": self.map is not None,
            "threats": self.threats,
            "map": self.map.display if self.map else None,
        }

    def describe_pieces(self, start_point, piece_sequences):
        if self.map is None or not piece_sequences:
            return {"semantic_regions": []}
        start_region = self.map.at(start_point)
        previous = start_region
        first = True
        totals = {}
        for pieces in piece_sequences:
            if not pieces:
                continue
            for name, length in pieces:
                if name is not None:
                    record = totals.get(name)
                    if record is None:
                        record = {
                            "name": name,
                            "length_m": 0.0,
                            "entries": 0,
                            "visits": 0,
                            "start_inside": name == start_region,
                        }
                        totals[name] = record
                    if first or previous != name:
                        record["visits"] += 1
                        if not (first and previous == name):
                            record["entries"] += 1
                    record["length_m"] += length
                previous = name
                first = False
        if not totals:
            return {"semantic_regions": []}
        regions = []
        region_meta = self._region_meta
        for name in REGIONS:
            result = totals.get(name)
            if result is None:
                continue
            result.update(region_meta[name])
            regions.append(result)
        return {"semantic_regions": regions}

    def describe(self, points):
        if self.map is None:
            return {"semantic_regions": []}
        return self.describe_pieces(
            points[0],
            (self.map.pieces(tuple(a), tuple(b)) for a, b in itertools.pairwise(points)),
        )
