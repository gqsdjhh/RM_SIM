"""Team strategies and per-robot navigation. All timings use simulation ticks."""

import math

from .field import inside
from .navigation import route, spread_goal

STRATEGIES = {"balanced": "均衡推进", "rush": "集中进攻", "guard": "稳守反击", "intent": "intent", "return_home": "回家测试"}
# Retreat early on defense. A higher return threshold prevents oscillation.
RETREAT_HP = {"balanced": 0.35, "rush": 0.20, "guard": 0.45}


def mission(sim, key, previous):
    """Choose an objective using the current score, area ownership and role."""
    team, role = key
    enemy = "B" if team == "R" else "R"
    r = sim.robots[key]
    strategy = sim.strategies[team]
    if strategy == "intent":
        strategy = "balanced"
    supply = team + "_supply"
    hp = r["hp"] / r["max_hp"]
    if hp <= RETREAT_HP[strategy] or (previous == supply and hp < 0.9):
        return supply, "回撤回血", "血量不足，恢复至 90% 后归队"
    if role == "7" and sim.cfg["supply_per_min"] and r["auto"]:
        available = sim.tick // (60 * sim.hz) > r["bank_minute"]
        if not r["allowance"] or (available and r["allowance"] <= 30):
            return supply, "返回补弹", "领取累积弹量" if available else "弹量耗尽，等待整分钟补给"

    home = team + "_outpost"
    front = enemy + "_outpost"
    own_base = team + "_base"
    away_base = enemy + "_base"
    if sim.positions[own_base]["count"] and role in ("1", "4"):
        return own_base, "回防基地", "敌方正在占领我方基地"
    if sim.positions[home]["controller"] != team and role in ("4", "7"):
        return home, "夺回前哨", "我方前哨失控，恢复基地保护"

    # Unarmed heavy robots and spent infantry can still contest and hold zones.
    if role == "1" or (role in ("3", "4") and not r["allowance"]):
        if strategy == "rush" or role == "3":
            return front, "占领敌方前哨", "无火力，协助队友占点"
        return home, "驻守己方前哨", "无火力，阻止敌方独占"

    if not sim.positions[away_base]["shield"]:
        if role == "3" and sim.positions[front]["owner"] != team:
            return front, "巩固前哨", "保持临时控制，掩护队友"
        if role != "4" or strategy == "rush":
            return away_base, "进攻敌方基地", "敌方基地已解除保护"

    if strategy == "guard":
        if role == "4":
            return home, "防守己方前哨", "守住占领区，维持基地保护"
        if role == "7" and sim.tick < 15 * sim.hz:
            return team + "_highland", "防守己方高地", "开局驻守 15 秒，随后反击"
        if role == "3" and sim.tick < 15 * sim.hz:
            return home, "防守己方前哨", "开局巩固防线"
        return front, "反击敌方前哨", "留守步兵 4 号，前压争夺控制度"
    if strategy == "balanced":
        if role == "4" and sim.score[team] >= sim.score[enemy]:
            return team + "_highland", "防守己方高地", "掩护前哨，防止丢分"
        if role == "7":
            return enemy + "_highland", "争夺敌方高地", "从高地控制敌方前哨"
        return front, "争夺敌方前哨", "与高地队友协同占领"
    return front, "集中进攻前哨", "集中全队火力打开基地通路"


def aim(sim, key, r, dx, dy):
    """Track visible threats independently of chassis motion."""
    candidates = sim.targets(key, in_cone=False)
    if not candidates:
        return math.atan2(dy, dx) if dx or dy else r["yaw"]

    def priority(candidate):
        _, distance, target = candidate
        unit = sim.robots.get(target)
        if unit is None:
            return (2, 0, distance, target)
        armed = unit["auto"] and unit["allowance"]
        return (0 if armed else 1, unit["hp"], distance, target)

    target = min(candidates, key=priority)[2]
    p = sim.robots.get(target) or sim.sites[target]
    return math.atan2(p["y"] - r["y"], p["x"] - r["x"])


class DecisionModule:
    def __init__(self):
        self.decisions = {}
        self.waiting_since = {}

    def forget(self, key):
        self.decisions.pop(key, None)
        self.waiting_since.pop(key, None)

    def flank(self, sim, key, zone, path):
        """Break a standoff when the outpost itself blocks the sentry's view."""
        r = sim.robots[key]
        outpost = zone[0] + "_outpost"
        if (
            path or not r["auto"] or not r["allowance"] or r["target_id"]
            or zone not in (outpost, zone[0] + "_highland")
            or not sim.positions[outpost]["contested"]
        ):
            self.waiting_since.pop(key, None)
            return None
        if sim.tick - self.waiting_since.setdefault(key, sim.tick) < 3 * sim.hz:
            return None
        self.waiting_since.pop(key)
        # Both the highland and the outpost count for the same objective.
        for k, enemy in sim.robots.items():
            if k[0] == key[0] or not enemy["alive"]:
                continue
            for area in (outpost, zone[0] + "_highland"):
                if inside(enemy, sim.sites[area]):
                    point = {"x": enemy["x"], "y": enemy["y"], "radius": 0.6}
                    approach = route(r["x"], r["y"], point)
                    if approach:
                        return approach
                    # The rules allow overlapping robot centers. Step aside
                    # within the zone if there is no distance for a shot.
                    offset = [(r["x"], r["y"])]
                    spread_goal(offset, sim.sites[area], [(enemy["x"], enemy["y"])])
                    if len(offset) > 1:
                        return offset[1:]
        return None

    def plan(self, sim):
        """Plan from one complete frame, including before play and after edits."""
        for key, r in sim.robots.items():
            if not r["alive"] or r["mode"] not in ("ai", "intent"):
                self.forget(key)
                continue
            old = self.decisions.get(key, {})
            zone, action, reason = (sim.intents.mission(sim, key) if r["mode"] == "intent"
                                    else mission(sim, key, old.get("zone")))
            position = (r["x"], r["y"])
            if zone != old.get("zone") or r["blocked"]:
                path = route(*position, sim.sites[zone])
                reserved = [
                    d["goal"] for k, d in self.decisions.items()
                    if k != key and k[0] == key[0] and d["zone"] == zone and d["goal"]
                ]
                spread_goal(path, sim.sites[zone], reserved)
            else:
                path = old["path"]
            while path and math.dist(position, path[0]) < 1e-7:
                path.pop(0)
            flanking = False
            if key[1] == "7" and r["mode"] == "ai":
                approach = self.flank(sim, key, zone, path)
                if approach or (path and old.get("flanking") and zone == old["zone"]):
                    path = approach or path
                    flanking = True
                    action, reason = "绕行支援", "前哨争夺僵持，换位寻找射界"
                elif not path and old.get("flanking") and not inside(r, sim.sites[zone]):
                    path = route(*position, sim.sites[zone])
            goal = path[-1] if path else position
            if not path and not inside(r, sim.sites[zone]):
                goal, action, reason = None, "待命", "目标区域不可达"
            if old.get("action") != action:
                sim.log("decision", f"{key} · {action} · {reason}")
            self.decisions[key] = {
                "zone": zone, "action": action, "reason": reason, "goal": goal, "path": path,
                "flanking": flanking,
            }

    def drive(self, sim):
        """Issue bounded commands for all AI vehicles before moving any of them."""
        for key, decision in self.decisions.items():
            r = sim.robots[key]
            path = decision["path"]
            dx = dy = 0.0
            if path:
                dx, dy = path[0][0] - r["x"], path[0][1] - r["y"]
            # Stop exactly on corners, even if the next waypoint is closer
            # than one step. Match.command limits speed and Match.move limits yaw.
            yaw = aim(sim, key, r, dx, dy)
            if r["mode"] == "intent":
                yaw = sim.intents.aim(sim, key, yaw)
            sim.command(key, dx / sim.dt, dy / sim.dt, yaw, r["mode"])
