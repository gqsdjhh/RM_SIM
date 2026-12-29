"""Topology-based return-home enumeration, scoring and exact polyline execution."""

import copy
import heapq
import itertools
import math
from functools import lru_cache
from pathlib import Path

from .field import ROOT, clear, free, inside, read
from .semantic_hazards import REGION_INDEX, HazardScorer, validate_parameters

_SEGMENT_SAMPLE_CACHE = {}
_PARAM_CACHE = {}
_ROUTE_CACHE = {}


def load_parameters(filename=None):
    import yaml

    if filename:
        path = Path(filename)
    else:
        path = ROOT.parents[2] / "config/return_home_scoring.yaml"
        if not path.exists():
            from ament_index_python.packages import get_package_share_directory

            path = Path(get_package_share_directory("rmcs_sim")) / "config/return_home_scoring.yaml"
    try:
        raw = path.read_text()
    except OSError as error:
        raise ValueError(f"无法加载回家评分参数: {error}") from error
    cache_key = (str(path), raw)
    cached = _PARAM_CACHE.get(cache_key)
    if cached is not None:
        return copy.deepcopy(cached)
    try:
        data = yaml.safe_load(raw)
    except yaml.YAMLError as error:
        raise ValueError(f"无法加载回家评分参数: {error}") from error
    # Discard obsolete visibility settings from older YAML files.
    if isinstance(data, dict):
        for section in ("sampling", "semantic_hazards"):
            if isinstance(data.get(section), dict):
                data[section].pop("require_line_of_sight", None)
                if section == "semantic_hazards":
                    data[section].pop("occluded_multiplier", None)
    required = {
        "route_search": {"max_paths", "merge_edges"},
        "scoring": {
            "distance_weight",
            "enemy_exposure_weight",
            "peak_risk_weight",
        },
        "display": {"top_routes"},
        "enemy_weights": {"1", "3", "4", "7"},
    }
    if (
        not isinstance(data, dict)
        or "version" not in data
        or set(data) - {"version", *required, "sampling", "semantic_hazards"}
        or any(
            not isinstance(data.get(k), dict) or set(data[k]) != keys
            for k, keys in required.items()
        )
    ):
        raise ValueError("回家评分参数字段不完整或包含未知字段")
    if data["version"] != 1:
        raise ValueError("不支持的回家评分配置版本")
    if set(data["enemy_weights"]) != {"1", "3", "4", "7"}:
        raise ValueError("评分角色必须包括字符串车号 1、3、4、7")
    if not isinstance(data.get("sampling"), dict):
        raise ValueError("回家评分参数字段不完整或包含未知字段")
    falloff = data["sampling"].get("distance_falloff")
    if falloff == "linear":
        expected_sampling = {"interval_m", "influence_radius_m", "distance_falloff"}
    elif falloff == "piecewise_linear":
        expected_sampling = {
            "interval_m",
            "influence_radius_m",
            "distance_falloff",
            "breakpoint_m",
            "breakpoint_factor",
        }
    else:
        raise ValueError("当前仅支持 linear 或 piecewise_linear 距离衰减")
    if set(data["sampling"]) != expected_sampling:
        raise ValueError("回家评分参数字段不完整或包含未知字段")
    values = list(data["enemy_weights"].values()) + list(data["scoring"].values())
    if any(type(v) not in (float, int) or not math.isfinite(v) or v < 0 for v in values):
        raise ValueError("评分权重必须为有限非负数")
    for field in ("interval_m", "influence_radius_m"):
        v = data["sampling"][field]
        if type(v) not in (float, int) or not math.isfinite(v) or v <= 0:
            raise ValueError("评分采样距离必须为有限正数")
    if falloff == "piecewise_linear":
        bp_m = data["sampling"]["breakpoint_m"]
        bp_f = data["sampling"]["breakpoint_factor"]
        if (
            type(bp_m) not in (float, int)
            or not math.isfinite(bp_m)
            or not (0 < bp_m < data["sampling"]["influence_radius_m"])
        ):
            raise ValueError("breakpoint_m 必须为 (0, influence_radius_m) 内的有限数")
        if (
            type(bp_f) not in (float, int)
            or not math.isfinite(bp_f)
            or not (0 <= bp_f <= 1)
        ):
            raise ValueError("breakpoint_factor 必须为 [0, 1] 内的有限数")
    limit = data["route_search"]["max_paths"]
    if limit is not None and (type(limit) is not int or limit < 1):
        raise ValueError("max_paths 必须为空或正整数")
    if data["route_search"]["merge_edges"] is not False:
        raise ValueError("当前仅支持逐边执行")
    if data["scoring"]["distance_weight"] <= 0:
        raise ValueError("距离权重必须大于零")
    if type(data["display"]["top_routes"]) is not int or data["display"]["top_routes"] < 1:
        raise ValueError("top_routes 必须为正整数")
    # Older custom YAML files keep their previous scoring until this section is added.
    data.setdefault("semantic_hazards", {"enabled": False})
    validate_parameters(data["semantic_hazards"])
    if len(_PARAM_CACHE) >= 32:
        _PARAM_CACHE.clear()
    _PARAM_CACHE[cache_key] = copy.deepcopy(data)
    return data


@lru_cache(maxsize=1)
def _topology_raw():
    return read("return_home_graph.json")


@lru_cache(maxsize=1)
def topology():
    graph = _topology_raw()
    points = {name: tuple(p) for name, p in graph["points"].items()}
    adjacent = {name: [] for name in points}
    paths = {}
    for name, point in points.items():
        if not free(*point):
            raise ValueError("拓扑标点落入障碍: " + name)
    for edge in graph["edges"]:
        a, b = edge["from"], edge["to"]
        if not clear(*points[a], *points[b]):
            raise ValueError("拓扑边穿过障碍，请重新标点: " + a + " -> " + b)
        adjacent[a].append(b)
        adjacent[b].append(a)
        paths[a, b] = [points[a], points[b]]
        paths[b, a] = [points[b], points[a]]
    return points, adjacent, paths


def nearest_entry(start, points, paths):
    """Attach to a visible segment, including its two directions without backtracking."""
    choices = []
    for a, b in paths:
        if a >= b:
            continue
        x, y = points[a]
        u, v = points[b]
        dx, dy = u - x, v - y
        scale = max(
            0.0, min(1.0, ((start[0] - x) * dx + (start[1] - y) * dy) / (dx * dx + dy * dy))
        )
        q = (x + scale * dx, y + scale * dy)
        choices.append((math.dist(start, q), a, b, q))
    for _, a, b, q in sorted(choices):
        if free(*q) and clear(*start, *q):
            return a, b, q
    raise ValueError("当前位置无法接入标注路网，请补充该区域的节点和连接")


def enumerate_routes(adjacent, start, goal, limit=None):
    results = []
    path, seen = [start], {start}
    truncated = False

    def visit(node):
        nonlocal truncated
        if node == goal:
            if limit is not None and len(results) >= limit:
                truncated = True
                return True
            results.append(path.copy())
            return False
        for neighbor in adjacent[node]:
            if neighbor not in seen:
                seen.add(neighbor)
                path.append(neighbor)
                stop = visit(neighbor)
                path.pop()
                seen.remove(neighbor)
                if stop:
                    return True
        return False

    visit(start)
    return results, truncated


def _segment_samples(hazard_map_obj, a, b, interval_m):
    """Return cached ((region_idx, length, ds, sample_points_tuple), ...) for a straight segment."""
    canonical = (a, b) if a <= b else (b, a)
    key = (canonical[0], canonical[1], interval_m, hazard_map_obj is not None)
    cached = _SEGMENT_SAMPLE_CACHE.get(key)
    if cached is not None:
        return cached
    sa_orig, sb_orig = canonical
    if hazard_map_obj is None:
        length = math.dist(sa_orig, sb_orig)
        if length < 1e-10:
            result = ()
        else:
            count = max(1, math.ceil(length / interval_m))
            ds = length / count
            dx, dy = sb_orig[0] - sa_orig[0], sb_orig[1] - sa_orig[1]
            pts = (sa_orig,) + tuple(
                (sa_orig[0] + dx * i / count, sa_orig[1] + dy * i / count)
                for i in range(1, count)
            ) + (sb_orig,)
            result = ((0, length, ds, pts),)
    else:
        entries = []
        for region, sa, sb in hazard_map_obj.segments(sa_orig, sb_orig):
            length = math.dist(sa, sb)
            if length < 1e-10:
                continue
            count = max(1, math.ceil(length / interval_m))
            ds = length / count
            dx, dy = sb[0] - sa[0], sb[1] - sa[1]
            pts = (sa,) + tuple(
                (sa[0] + dx * i / count, sa[1] + dy * i / count)
                for i in range(1, count)
            ) + (sb,)
            entries.append((REGION_INDEX[region] if region is not None else 0, length, ds, pts))
        result = tuple(entries)
    if len(_SEGMENT_SAMPLE_CACHE) >= 4096:
        _SEGMENT_SAMPLE_CACHE.clear()
    _SEGMENT_SAMPLE_CACHE[key] = result
    return result


def find_best_route(graph, start, goal, join_metrics, edge_metrics, scoring_weights):
    """Find the provably optimal simple route using reverse Dijkstra lower bound + Branch & Bound."""
    w_d = scoring_weights["distance_weight"]
    w_e = scoring_weights["enemy_exposure_weight"]
    w_p = scoring_weights["peak_risk_weight"]

    # Build reverse adjacency with exact non-negative base cost (distance_cost + risk_cost).
    reverse_adj = {}
    for u, neighbors in graph.items():
        if u == start:
            continue
        for v in neighbors:
            if v == start:
                continue
            dist, exp = edge_metrics[u, v][0][:2]
            reverse_adj.setdefault(v, []).append((u, w_d * dist + w_e * exp))

    h = {goal: 0.0}
    next_hop = {}
    heap = [(0.0, goal)]
    while heap:
        cost_v, v = heapq.heappop(heap)
        if cost_v > h.get(v, math.inf):
            continue
        for u, w_uv in reverse_adj.get(v, ()):
            cand = cost_v + w_uv
            if cand < h.get(u, math.inf):
                h[u] = cand
                next_hop[u] = v
                heapq.heappush(heap, (cand, u))

    best = None
    # Seed upper bound from greedy base-cost Dijkstra paths.
    for first in graph.get(start, ()):
        if first not in h:
            continue
        path = [start, first]
        seen = {start, first}
        dist, exp, peak, _ = join_metrics[first][0]
        cur = first
        while cur != goal:
            nxt = next_hop.get(cur)
            if nxt is None or nxt in seen:
                break
            e_dist, e_exp, e_peak, _ = edge_metrics[cur, nxt][0]
            dist += e_dist
            exp += e_exp
            if e_peak > peak:
                peak = e_peak
            path.append(nxt)
            seen.add(nxt)
            cur = nxt
        if cur == goal:
            cand = (w_d * dist + w_e * exp + w_p * peak, dist, path)
            if best is None or cand < best:
                best = cand

    if best is None:
        return None

    seen = {start}
    path = [start]

    def dfs(node, cur_dist, cur_exp, cur_base, cur_peak):
        nonlocal best
        neighbors = []
        for nxt in graph.get(node, ()):
            if nxt in seen or nxt not in h:
                continue
            if node == start:
                e_dist, e_exp, e_peak, _ = join_metrics[nxt][0]
                next_dist = e_dist
                next_exp = e_exp
                next_base = w_d * e_dist + w_e * e_exp
                next_peak = e_peak
            else:
                e_dist, e_exp, e_peak, _ = edge_metrics[node, nxt][0]
                next_dist = cur_dist + e_dist
                next_exp = cur_exp + e_exp
                next_base = cur_base + w_d * e_dist + w_e * e_exp
                next_peak = e_peak if e_peak > cur_peak else cur_peak
            lb = next_base + w_p * next_peak + h[nxt]
            if lb <= best[0] + 1e-12:
                neighbors.append((next_base + h[nxt], nxt, next_dist, next_exp, next_base, next_peak))
        neighbors.sort(key=lambda item: item[0])
        for _, nxt, next_dist, next_exp, next_base, next_peak in neighbors:
            if next_base + w_p * next_peak + h[nxt] > best[0] + 1e-12:
                continue
            path.append(nxt)
            if nxt == goal:
                score = next_base + w_p * next_peak
                cand = (score, next_dist, path.copy())
                if cand < best:
                    best = cand
            else:
                seen.add(nxt)
                dfs(nxt, next_dist, next_exp, next_base, next_peak)
                seen.remove(nxt)
            path.pop()

    dfs(start, 0.0, 0.0, 0.0, 0.0)
    return best[2]


class RouteScorer:
    def __init__(self, parameters, robots, controlled):
        self.parameters = parameters
        self.robots = {k: dict(r) for k, r in robots.items()}
        self.controlled = controlled
        self.samples = {}
        self.hazards = HazardScorer(parameters, self.robots, controlled)
        sampling = parameters["sampling"]
        self.radius = sampling["influence_radius_m"]
        self.falloff = sampling["distance_falloff"]
        self.interval_m = sampling["interval_m"]
        self._is_piecewise = self.falloff == "piecewise_linear"
        if self._is_piecewise:
            bp_m = sampling["breakpoint_m"]
            bp_f = sampling["breakpoint_factor"]
            self._breakpoint_m = bp_m
            self._near_slope = (1.0 - bp_f) / bp_m
            self._far_inv = bp_f / (self.radius - bp_m)
            self._inv_radius = 0.0
        else:
            self._breakpoint_m = 0.0
            self._near_slope = 0.0
            self._far_inv = 0.0
            self._inv_radius = 1.0 / self.radius
        self._segment_cache = {}

        active = []
        enemy_weights = parameters["enemy_weights"]
        mult_table = self.hazards.multiplier_table
        controlled_team = controlled[0]
        for robot_id in sorted(self.robots):
            robot = self.robots[robot_id]
            if not robot["alive"] or robot_id[0] == controlled_team:
                continue
            bit = 1 << len(active)
            base_w = enemy_weights[robot_id[1]]
            mults = mult_table.get(robot_id, (1.0, 1.0, 1.0, 1.0, 1.0))
            weights = tuple(base_w * m for m in mults)
            active.append((bit, robot_id, robot["x"], robot["y"], weights))
        self._active_enemies = tuple(active)
        self._enemy_ids = tuple(item[1] for item in active)

    def influence(self, distance):
        if distance >= self.radius:
            return 0.0
        if self._is_piecewise:
            if distance <= self._breakpoint_m:
                return 1.0 - distance * self._near_slope
            return (self.radius - distance) * self._far_inv
        return 1.0 - distance * self._inv_radius

    def risk(self, point, region=None):
        key = (*tuple(round(v, 7) for v in point), region)
        if key in self.samples:
            return self.samples[key]
        enemy = 0.0
        enemies = set()
        enemy_weights = self.parameters["enemy_weights"]
        controlled_team = self.controlled[0]
        for robot_id, robot in self.robots.items():
            if not robot["alive"] or robot_id[0] == controlled_team:
                continue
            distance = math.dist(point, (robot["x"], robot["y"]))
            if distance >= self.radius:
                continue
            mult = self.hazards.multiplier(region, robot_id)
            enemy += enemy_weights[robot_id[1]] * mult * self.influence(distance)
            enemies.add(robot_id)
        self.samples[key] = (enemy, enemies)
        return self.samples[key]

    def score_segment(self, a, b):
        """Score a straight segment using AABB enemy culling and cached subsegment samples."""
        key = (a, b) if a <= b else (b, a)
        cached = self._segment_cache.get(key)
        if cached is not None:
            return cached

        ax, ay = a
        bx, by = b
        radius = self.radius
        min_x = (ax if ax < bx else bx) - radius
        max_x = (ax if ax > bx else bx) + radius
        min_y = (ay if ay < by else by) - radius
        max_y = (ay if ay > by else by) + radius

        nearby_enemies = [
            item
            for item in self._active_enemies
            if min_x <= item[2] <= max_x and min_y <= item[3] <= max_y
        ]

        if not nearby_enemies:
            dist = math.hypot(bx - ax, by - ay)
            result = (dist if dist >= 1e-10 else 0.0, 0.0, 0.0, 0)
            self._segment_cache[key] = result
            return result

        subsegments = _segment_samples(self.hazards.map, a, b, self.interval_m)
        if not subsegments:
            result = (0.0, 0.0, 0.0, 0)
            self._segment_cache[key] = result
            return result

        is_pw = self._is_piecewise
        bp_m = self._breakpoint_m
        near_slope = self._near_slope
        far_inv = self._far_inv
        inv_radius = self._inv_radius
        hypot = math.hypot
        distance = exposure = peak = 0.0
        enemy_mask = 0

        for ridx, length, ds, pts in subsegments:
            distance += length
            prev_e = 0.0
            half_ds = ds * 0.5
            for idx, (px, py) in enumerate(pts):
                enemy = 0.0
                for bit, _, rx, ry, weights in nearby_enemies:
                    d = hypot(px - rx, py - ry)
                    if d < radius:
                        if is_pw:
                            inf = 1.0 - d * near_slope if d <= bp_m else (radius - d) * far_inv
                        else:
                            inf = 1.0 - d * inv_radius
                        enemy += weights[ridx] * inf
                        enemy_mask |= bit
                if enemy > peak:
                    peak = enemy
                if idx > 0:
                    exposure += half_ds * (prev_e + enemy)
                prev_e = enemy

        result = (distance, exposure, peak, enemy_mask)
        self._segment_cache[key] = result
        return result

    def summarize(self, start_point, distance, exposure, peak, enemy_mask, piece_sequences):
        if distance < 1e-10:
            region = self.hazards.map.at(start_point) if self.hazards.map is not None else None
            peak, start_enemies = self.risk(start_point, region)
            enemies = sorted(start_enemies)
        else:
            enemy_ids = self._enemy_ids
            enemies = [rid for i, rid in enumerate(enemy_ids) if enemy_mask & (1 << i)]
        weights = self.parameters["scoring"]
        distance_cost = distance * weights["distance_weight"]
        risk_cost = exposure * weights["enemy_exposure_weight"]
        peak_cost = peak * weights["peak_risk_weight"]
        semantic_regions = (
            self.hazards.describe_pieces(start_point, piece_sequences)["semantic_regions"]
            if piece_sequences
            else []
        )
        return {
            "semantic_regions": semantic_regions,
            "distance": distance,
            "exposure": exposure,
            "peak": peak,
            "enemies": enemies,
            "distance_cost": distance_cost,
            "risk_cost": risk_cost,
            "peak_cost": peak_cost,
            "score": distance_cost + risk_cost + peak_cost,
        }

    def score(self, points):
        distance = exposure = peak = 0.0
        enemy_mask = 0
        pts = [tuple(p) for p in points]
        for a, b in itertools.pairwise(pts):
            d, e, pk, em = self.score_segment(a, b)
            distance += d
            exposure += e
            if pk > peak:
                peak = pk
            enemy_mask |= em
        hmap = self.hazards.map
        piece_sequences = (
            (hmap.pieces(a, b) for a, b in itertools.pairwise(pts))
            if hmap is not None
            else ()
        )
        return self.summarize(
            pts[0],
            distance,
            exposure,
            peak,
            enemy_mask,
            piece_sequences,
        )


class ReturnHomeTest:
    def __init__(self, config_path=None):
        self.config_path = config_path
        self.enabled = False
        self.data = None
        self.path = []
        self.saved_modes = {}
        self.revision = 0

    def activate(self, sim, team):
        self.saved_modes = {key: robot["mode"] for key, robot in sim.robots.items()}
        self.enabled = False
        self.invalidate()
        for key, robot in sim.robots.items():
            sim.stop(key)
            sim.ai.forget(key)
            sim.intents.forget(key)
            robot["mode"] = "return_home" if key == team + "7" else "static"

    def deactivate(self, sim):
        self.enabled = False
        for key, mode in self.saved_modes.items():
            sim.stop(key)
            sim.robots[key]["mode"] = mode
        self.saved_modes.clear()
        self.invalidate()

    def enable(self, sim, team, preserve_execution=False):
        data = self.plan(sim, team, enumerate_all=True, preserve_execution=preserve_execution)
        self.enabled = True
        if sim.running and data["status"] == "planned":
            data["status"] = "executing"
        return data

    def disable(self, sim=None):
        self.enabled = False
        self.invalidate()
        if sim is not None and sim.home_team:
            sim.stop(sim.home_team + "7")

    def preview(self, candidate_id):
        if (
            not self.data
            or type(candidate_id) is not int
            or not any(c["id"] == candidate_id for c in self.data["candidates"])
        ):
            raise ValueError("候选路线编号无效")
        self.data["preview_id"] = candidate_id

    def snapshot(self):
        if not self.data:
            return None
        result = {k: v for k, v in self.data.items() if k != "candidates"}
        result["entry_edge"] = list(result["entry_edge"])
        result["trace"] = list(result["trace"])
        keep = {result["selected_id"], result["preview_id"]}
        limit = result["parameters"]["display"]["top_routes"]
        result["candidates"] = [
            {k: v for k, v in c.items() if k != "points" or c["rank"] <= limit or c["id"] in keep}
            for c in self.data["candidates"]
        ]
        return result

    def invalidate(self):
        self.data = None
        self.path = []

    def plan(self, sim, team, enumerate_all=True, preserve_execution=False):
        config = load_parameters(self.config_path)
        key = team + "7"
        robot = sim.robots[key]
        if not robot["alive"]:
            raise ValueError("被测哨兵必须存活")
        prev = self.data if preserve_execution and self.data else None
        prev_executing = bool(prev and prev["status"] == "executing")
        prev_preview_nodes = None
        if prev is not None and prev["preview_id"] != prev["selected_id"]:
            matched = next((c for c in prev["candidates"] if c["id"] == prev["preview_id"]), None)
            if matched is not None:
                prev_preview_nodes = matched["nodes"]

        start = (robot["x"], robot["y"])
        points, adjacent, paths = topology()
        a, b, entry = nearest_entry(start, points, paths)
        entry_edge = [a, b]
        graph = {name: list(neighbors) for name, neighbors in adjacent.items()}
        joins = {}
        for name in (a, b):
            geometry = [start]
            for point in (entry, points[name]):
                if math.dist(geometry[-1], point) > 1e-8:
                    geometry.append(point)
            joins[name] = geometry
        if math.dist(entry, points[a]) < 1e-8:
            graph["@start"] = [a]
            entry_mode = "a"
        elif math.dist(entry, points[b]) < 1e-8:
            graph["@start"] = [b]
            entry_mode = "b"
        else:
            graph[a].remove(b)
            graph[b].remove(a)
            graph["@start"] = [a, b]
            entry_mode = "both"

        scorer = RouteScorer(config, sim.robots, key)
        hmap = scorer.hazards.map
        at_supply = inside(robot, sim.sites[team + "_supply"])
        if at_supply:
            names, truncated = [["@start"]], False
        else:
            join_metrics = {}
            join_has_hole = {}
            for name in graph["@start"]:
                geom = joins[name]
                jd = je = jp = 0.0
                jem = 0
                jpcs = []
                jhole = False
                for p1, p2 in itertools.pairwise(geom):
                    d, e, pk, em = scorer.score_segment(p1, p2)
                    jd += d
                    je += e
                    if pk > jp:
                        jp = pk
                    jem |= em
                    if hmap is not None:
                        seg_pcs = hmap.pieces(p1, p2)
                        jpcs.extend(seg_pcs)
                        if not jhole and any(rname is not None for rname, _ in seg_pcs):
                            jhole = True
                join_metrics[name] = ((jd, je, jp, jem), tuple(jpcs))
                join_has_hole[name] = jhole

            edge_metrics = {}
            edge_has_hole = {}
            for u, neighbors in graph.items():
                if u == "@start":
                    continue
                pu = points[u]
                for v in neighbors:
                    if v == "@start":
                        continue
                    stats = scorer.score_segment(pu, points[v])
                    pcs = hmap.pieces(pu, points[v]) if hmap is not None else ()
                    edge_metrics[u, v] = (stats, pcs)
                    edge_has_hole[u, v] = any(rname is not None for rname, _ in pcs)

            if enumerate_all:
                goal = team + "_HOME"
                limit = config["route_search"]["max_paths"]
                route_key = (id(points), a, b, entry_mode, goal, limit)
                cached_routes = _ROUTE_CACHE.get(route_key)
                if cached_routes is not None:
                    cached_names, truncated = cached_routes
                    names = [list(route) for route in cached_names]
                else:
                    names, truncated = enumerate_routes(graph, "@start", goal, limit)
                    if len(_ROUTE_CACHE) >= 512:
                        _ROUTE_CACHE.clear()
                    _ROUTE_CACHE[route_key] = (
                        tuple(tuple(route) for route in names),
                        truncated,
                    )
            else:
                best_nodes = find_best_route(
                    graph, "@start", team + "_HOME", join_metrics, edge_metrics, config["scoring"]
                )
                names = [best_nodes] if best_nodes is not None else []
                truncated = False

        join_tail = {name: joins[name][1:] for name in graph["@start"]}
        candidates = []
        for index, nodes in enumerate(names):
            if len(nodes) > 1:
                first_node = nodes[1]
                geometry = [start]
                geometry.extend(join_tail[first_node])
                for node in nodes[2:]:
                    geometry.append(points[node])
                (dist, exp, peak, emask), jpcs = join_metrics[first_node]
                has_hole = join_has_hole[first_node]
                pcs_list = [jpcs]
                for u, v in itertools.pairwise(nodes[1:]):
                    (ed, ee, epk, eem), epcs = edge_metrics[u, v]
                    dist += ed
                    exp += ee
                    if epk > peak:
                        peak = epk
                    emask |= eem
                    if not has_hole and edge_has_hole[u, v]:
                        has_hole = True
                    pcs_list.append(epcs)
                result = scorer.summarize(
                    start, dist, exp, peak, emask, pcs_list if has_hole else ()
                )
            else:
                geometry = [start]
                result = scorer.score(geometry)
            candidates.append(dict(id=index + 1, nodes=nodes, points=geometry, **result))
        if not candidates:
            raise ValueError("当前位置没有可执行的回家路径")
        candidates.sort(key=lambda c: (c["score"], c["distance"], c["nodes"]))
        for rank, candidate in enumerate(candidates, 1):
            candidate["rank"] = rank
        selected = candidates[0]
        preview_id = selected["id"]
        if prev_preview_nodes is not None:
            matched = next((c for c in candidates if c["nodes"] == prev_preview_nodes), None)
            if matched is not None:
                preview_id = matched["id"]
        self.revision += 1
        self.path = list(selected["points"][1:])
        if prev_executing:
            trace = list(prev["trace"])
            if math.dist(trace[-1], start) > 1e-10:
                trace.append(start)
            status = "arrived" if not self.path else "executing"
            elapsed_s = prev["elapsed_s"]
            distance_travelled = prev["distance_travelled"]
            initial_hp = prev["initial_hp"]
            initial_tick = prev["initial_tick"]
            hp_lost = max(0, initial_hp - robot["hp"])
        else:
            trace = [start]
            status = "arrived" if not self.path else "planned"
            elapsed_s = 0.0
            distance_travelled = 0.0
            initial_hp = robot["hp"]
            initial_tick = sim.tick
            hp_lost = 0
        self.data = {
            "revision": self.revision,
            "robot_id": key,
            "entry_point": entry,
            "entry_edge": entry_edge,
            "seed": sim.seed,
            "step_s": sim.dt,
            "episode": sim.episode,
            "planned_tick": sim.tick,
            "status": status,
            "truncated": truncated,
            "candidates": candidates,
            "total": len(candidates),
            "selected_id": selected["id"],
            "preview_id": preview_id,
            "parameters": config,
            "robot_snapshot": {k: dict(r) for k, r in sim.robots.items()},
            "semantic_hazards": scorer.hazards.snapshot(),
            "topology": _topology_raw(),
            "elapsed_s": elapsed_s,
            "distance_travelled": distance_travelled,
            "hp_lost": hp_lost,
            "initial_hp": initial_hp,
            "initial_tick": initial_tick,
            "trace": trace,
        }
        if prev_executing and status == "arrived" and sim.running:
            sim.stop(key)
            sim.running = False
            sim.log("decision", key + " 回家测试 · 已到达补给区")
        return self.data

    def start(self, sim, team):
        if self.data is None:
            if not self.enabled:
                raise ValueError("请先开启实时计算")
            self.plan(sim, team)
        if self.data["status"] == "arrived":
            return
        if not sim.robots[team + "7"]["alive"]:
            raise ValueError("被测哨兵已阵亡")
        if self.data["status"] in ("dead", "finished"):
            raise ValueError("测试已结束，请重新计算路线")
        self.data["status"] = "executing"
        sim.running = True

    def drive(self, sim):
        if not self.data or self.data["status"] != "executing":
            return
        key = self.data["robot_id"]
        robot = sim.robots[key]
        if not robot["alive"]:
            self.data["status"] = "dead"
            sim.stop(key)
            sim.running = False
            return
        while self.path and math.dist((robot["x"], robot["y"]), self.path[0]) < 1e-7:
            self.path.pop(0)
        if not self.path:
            self.data["status"] = "arrived"
            sim.stop(key)
            sim.running = False
            return
        x, y = self.path[0]
        dx, dy = x - robot["x"], y - robot["y"]
        sim.command(key, dx / sim.dt, dy / sim.dt, math.atan2(dy, dx), "return_home")

    def record(self, sim):
        if not self.data or self.data["status"] != "executing":
            return
        r = sim.robots[self.data["robot_id"]]
        p = (r["x"], r["y"])
        length = math.dist(self.data["trace"][-1], p)
        if length:
            self.data["trace"].append(p)
            self.data["distance_travelled"] += length
        self.data["elapsed_s"] += sim.dt
        self.data["hp_lost"] = max(0, self.data["initial_hp"] - r["hp"])
        if not r["alive"]:
            self.data["status"] = "dead"
            sim.running = False
        elif self.path and math.dist(p, self.path[-1]) < 1e-7 and len(self.path) == 1:
            self.path.clear()
            self.data["status"] = "arrived"
            sim.stop(self.data["robot_id"])
            sim.running = False
            sim.log("decision", self.data["robot_id"] + " 回家测试 · 已到达补给区")
        elif sim.result:
            self.data["status"] = "finished"
