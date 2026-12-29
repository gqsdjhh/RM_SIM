"""Topology-based return-home enumeration, scoring and exact polyline execution."""

import copy
import itertools
import math
from functools import lru_cache
from pathlib import Path

from .field import ROOT, clear, free, inside, read
from .semantic_hazards import HazardScorer, validate_parameters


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
        data = yaml.safe_load(path.read_text())
    except (OSError, yaml.YAMLError) as error:
        raise ValueError(f"无法加载回家评分参数: {error}") from error
    required = {
        "route_search": {"max_paths", "merge_edges"},
        "sampling": {
            "interval_m",
            "influence_radius_m",
            "distance_falloff",
            "require_line_of_sight",
        },
        "scoring": {
            "distance_weight",
            "enemy_exposure_weight",
            "teammate_discount",
            "peak_risk_weight",
        },
        "display": {"top_routes"},
        "enemy_weights": {"1", "3", "4", "7"},
        "teammate_weights": {"1", "3", "4", "7"},
    }
    if (
        not isinstance(data, dict)
        or "version" not in data
        or any(
            not isinstance(data.get(k), dict) or set(data[k]) != keys
            for k, keys in required.items()
        )
    ):
        raise ValueError("回家评分参数字段不完整或包含未知字段")
    if data["version"] != 1:
        raise ValueError("不支持的回家评分配置版本")
    for section in ("enemy_weights", "teammate_weights"):
        if set(data[section]) != {"1", "3", "4", "7"}:
            raise ValueError("评分角色必须包括字符串车号 1、3、4、7")
    values = (
        list(data["enemy_weights"].values())
        + list(data["teammate_weights"].values())
        + list(data["scoring"].values())
    )
    if any(type(v) not in (float, int) or not math.isfinite(v) or v < 0 for v in values):
        raise ValueError("评分权重必须为有限非负数")
    for field in ("interval_m", "influence_radius_m"):
        v = data["sampling"][field]
        if type(v) not in (float, int) or not math.isfinite(v) or v <= 0:
            raise ValueError("评分采样距离必须为有限正数")
    limit = data["route_search"]["max_paths"]
    if limit is not None and (type(limit) is not int or limit < 1):
        raise ValueError("max_paths 必须为空或正整数")
    if (
        data["sampling"]["distance_falloff"] != "linear"
        or data["route_search"]["merge_edges"] is not False
    ):
        raise ValueError("当前支持 linear 衰减与逐边执行")
    if type(data["sampling"]["require_line_of_sight"]) is not bool:
        raise ValueError("require_line_of_sight 必须为布尔值")
    if data["scoring"]["distance_weight"] <= 0:
        raise ValueError("距离权重必须大于零")
    if type(data["display"]["top_routes"]) is not int or data["display"]["top_routes"] < 1:
        raise ValueError("top_routes 必须为正整数")
    # Older custom YAML files keep their previous scoring until this section is added.
    data.setdefault("semantic_hazards", {"enabled": False})
    validate_parameters(data["semantic_hazards"])
    return data


@lru_cache(maxsize=1)
def topology():
    graph = read("return_home_graph.json")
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


class RouteScorer:
    def __init__(self, parameters, robots, controlled):
        self.parameters = parameters
        self.robots = copy.deepcopy(robots)
        self.controlled = controlled
        self.samples = {}
        self.hazards = HazardScorer(parameters, self.robots, controlled)

    def risk(self, point):
        key = tuple(round(v, 7) for v in point)
        if key in self.samples:
            return self.samples[key]
        parameters = self.parameters
        radius = parameters["sampling"]["influence_radius_m"]
        enemy = friendly = 0.0
        enemies, allies = set(), set()
        for robot_id, robot in self.robots.items():
            if not robot["alive"] or robot_id == self.controlled:
                continue
            distance = math.dist(point, (robot["x"], robot["y"]))
            if distance >= radius:
                continue
            if parameters["sampling"]["require_line_of_sight"] and not clear(
                *point, robot["x"], robot["y"]
            ):
                continue
            influence = 1 - distance / radius
            if robot_id[0] == self.controlled[0]:
                friendly += parameters["teammate_weights"][robot_id[1]] * influence
                allies.add(robot_id)
            else:
                enemy += parameters["enemy_weights"][robot_id[1]] * influence
                enemies.add(robot_id)
        net = max(0.0, enemy - parameters["scoring"]["teammate_discount"] * friendly)
        self.samples[key] = enemy, friendly, net, enemies, allies
        return self.samples[key]

    def score(self, points):
        distance = exposure = raw_enemy = support = 0.0
        enemies, allies = set(), set()
        previous = self.risk(points[0])
        peak = previous[2]
        enemies.update(previous[3])
        allies.update(previous[4])
        for a, b in itertools.pairwise(points):
            length = math.dist(a, b)
            count = max(1, math.ceil(length / self.parameters["sampling"]["interval_m"]))
            ds = length / count
            distance += length
            for i in range(1, count + 1):
                p = (a[0] + (b[0] - a[0]) * i / count, a[1] + (b[1] - a[1]) * i / count)
                current = self.risk(p)
                exposure += ds * (previous[2] + current[2]) / 2
                raw_enemy += ds * (previous[0] + current[0]) / 2
                support += ds * (previous[1] + current[1]) / 2
                peak = max(peak, current[2])
                enemies.update(current[3])
                allies.update(current[4])
                previous = current
        weights = self.parameters["scoring"]
        distance_cost = distance * weights["distance_weight"]
        risk_cost = exposure * weights["enemy_exposure_weight"]
        peak_cost = peak * weights["peak_risk_weight"]
        semantic = self.hazards.score(points)
        return {
            **semantic,
            "distance": distance,
            "exposure": exposure,
            "enemy_exposure": raw_enemy,
            "support": support,
            "peak": peak,
            "enemies": sorted(enemies),
            "allies": sorted(allies),
            "distance_cost": distance_cost,
            "risk_cost": risk_cost,
            "peak_cost": peak_cost,
            "score": distance_cost + risk_cost + peak_cost + semantic["semantic_cost"],
        }


class ReturnHomeTest:
    def __init__(self, config_path=None):
        self.config_path = config_path
        self.data = None
        self.path = []
        self.saved_modes = {}
        self.revision = 0

    def activate(self, sim, team):
        self.saved_modes = {key: robot["mode"] for key, robot in sim.robots.items()}
        self.invalidate()
        for key, robot in sim.robots.items():
            sim.stop(key)
            sim.ai.forget(key)
            sim.intents.forget(key)
            robot["mode"] = "return_home" if key == team + "7" else "static"

    def deactivate(self, sim):
        for key, mode in self.saved_modes.items():
            sim.stop(key)
            sim.robots[key]["mode"] = mode
        self.saved_modes.clear()
        self.invalidate()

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

    def plan(self, sim, team):
        config = load_parameters(self.config_path)
        key = team + "7"
        robot = sim.robots[key]
        if not robot["alive"]:
            raise ValueError("被测哨兵必须存活")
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
        elif math.dist(entry, points[b]) < 1e-8:
            graph["@start"] = [b]
        else:
            graph[a].remove(b)
            graph[b].remove(a)
            graph["@start"] = [a, b]
        names, truncated = enumerate_routes(
            graph, "@start", team + "_HOME", config["route_search"]["max_paths"]
        )
        candidates = []
        scorer = RouteScorer(config, sim.robots, key)
        if inside(robot, sim.sites[team + "_supply"]):
            names, truncated = [["@start"]], False
        for index, nodes in enumerate(names):
            geometry = [start]
            if len(nodes) > 1:
                geometry += joins[nodes[1]][1:]
                for a, b in itertools.pairwise(nodes[1:]):
                    geometry += paths[a, b][1:]
            result = scorer.score(geometry)
            candidates.append(dict(id=index + 1, nodes=nodes, points=geometry, **result))
        if not candidates:
            raise ValueError("当前位置没有可执行的回家路径")
        candidates.sort(key=lambda c: (c["score"], c["distance"], c["nodes"]))
        for rank, candidate in enumerate(candidates, 1):
            candidate["rank"] = rank
        selected = candidates[0]
        self.revision += 1
        self.path = list(selected["points"][1:])
        self.data = {
            "revision": self.revision,
            "robot_id": key,
            "entry_point": entry,
            "entry_edge": entry_edge,
            "seed": sim.seed,
            "step_s": sim.dt,
            "episode": sim.episode,
            "planned_tick": sim.tick,
            "status": "arrived" if not self.path else "planned",
            "truncated": truncated,
            "candidates": candidates,
            "total": len(candidates),
            "selected_id": selected["id"],
            "preview_id": selected["id"],
            "parameters": config,
            "trace": [start],
            "robot_snapshot": copy.deepcopy(sim.robots),
            "semantic_hazards": scorer.hazards.snapshot(),
            "topology": read("return_home_graph.json"),
            "elapsed_s": 0.0,
            "distance_travelled": 0.0,
            "hp_lost": 0,
            "initial_hp": robot["hp"],
            "initial_tick": sim.tick,
        }
        return self.data

    def start(self, sim, team):
        if self.data is None:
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
