"""Selectable sentry intents adapted from RMCS lua/intent and map/rmuc.lua."""
import math
from functools import lru_cache

from .field import GRID, clear, inside

INTENTS = {
    "attack-outpost": "进攻前哨站",
    "attack-base": "进攻基地",
    "cruise-at-highland": "高地巡航",
    "cruise-at-home": "守家巡航",
    "cruise-at-them-home": "冲家巡航",
    "supply": "补给",
}
# RMCS red-side reference coordinates. Blue rotates about the field center.
ROUTES = {
    "attack-outpost": [(12.2, 13.3)],
    "attack-base": [(27.7, 6.4)],
    "cruise-at-highland": [(14.7, 12.0), (17.6, 8.0)],
    "cruise-at-home": [(10.5, 4.1), (8.75, 3.7), (9.2, 8.4),
                       (6.8, 10.0), (9.4, 10.1), (12.2, 13.3),
                       (9.4, 10.1), (6.8, 10.0), (9.2, 8.4), (8.75, 3.7)],
    "cruise-at-them-home": [(20.0, 7.8), (21.8, 1.4), (21.8, 6.4)],
}
OPEN_POINTS = [((x + .5) / 10, (149 - y + .5) / 10)
               for y, row in enumerate(GRID) for x, tile in enumerate(row) if tile == "."]


@lru_cache(maxsize=32)
def standing_point(x, y):
    """Project reference points onto the simulation's existing walkable grid."""
    return min(OPEN_POINTS, key=lambda p: (math.dist(p, (x, y)), p))


class SentryIntents:
    def __init__(self):
        self.selected = {team + "7": "cruise-at-highland" for team in ("R", "B")}
        self.previous = dict(self.selected)
        self.progress = {}

    def forget(self, key):
        self.progress.pop(key, None)

    def select(self, key, intent):
        if key not in self.selected or intent not in INTENTS:
            raise ValueError("仅支持 R7、B7 和六种哨兵意图")
        if intent == "supply" and self.selected[key] != "supply":
            self.previous[key] = self.selected[key]
        self.selected[key] = intent
        self.forget(key)

    def add_sites(self, sim):
        for team in ("R", "B"):
            for intent, points in ROUTES.items():
                for index, point in enumerate(points):
                    x, y = standing_point(*point)
                    if intent.startswith("attack-"):
                        building = sim.sites[("B" if team == "R" else "R") +
                                             ("_outpost" if intent == "attack-outpost" else "_base")]
                        # Aim at a real visible building from an accessible firing position.
                        bx, by = building["x"], building["y"]
                        if team == "B":
                            bx, by = 28-bx, 15-by
                        candidates = [p for p in OPEN_POINTS
                                      if math.dist(p, (bx, by)) <= sim.cfg["range_m"]
                                      and clear(*p, bx, by, building["hit_radius"])]
                        if candidates:
                            x, y = min(candidates, key=lambda p: (math.dist(p, point), p))
                    if team == "B":
                        x, y = 28-x, 15-y
                    sim.sites[f"{team}_intent_{intent}_{index}"] = {"x": x, "y": y, "radius": .3}

    def mission(self, sim, key):
        intent = self.selected[key]
        state = self.progress.setdefault(key, {"index": 0, "arrived": None, "started": sim.tick})
        robot = sim.robots[key]
        if intent == "supply":
            zone = key[0] + "_supply"
            if inside(robot, sim.sites[zone]) and state["arrived"] is None:
                state["arrived"] = sim.tick
            ready = robot["hp"] >= min(350, robot["max_hp"]) and robot["allowance"] >= 80
            expired = state["arrived"] is not None and sim.tick-state["arrived"] >= 75*sim.hz
            if ready or expired:
                resume = self.previous[key]
                self.select(key, resume)
                sim.log("decision", key + " 补给完成，恢复" + INTENTS[resume])
                return self.mission(sim, key)
            return zone, "补给", "血量达到 350 且弹量达到 80，或到点等待 75 秒后恢复此前意图"
        zone = f"{key[0]}_intent_{intent}_{state['index']}"
        arrived = inside(robot, sim.sites[zone])
        if arrived and state["arrived"] is None:
            state["arrived"] = sim.tick
        if intent.startswith("cruise-"):
            dwell = state["arrived"] is not None and sim.tick-state["arrived"] >= 5*sim.hz
            timeout = 20 if intent == "cruise-at-highland" else 10
            failed = not arrived and sim.tick-state["started"] >= timeout*sim.hz
            if dwell or failed:
                state.update(index=(state["index"]+1) % len(ROUTES[intent]),
                             arrived=None, started=sim.tick)
                zone = f"{key[0]}_intent_{intent}_{state['index']}"
            return zone, INTENTS[intent], f"巡逻点 {state['index']+1}/{len(ROUTES[intent])}，到点停留 5 秒"
        return zone, INTENTS[intent], "到达射击位置后持续瞄准目标，等待切换意图"

    def aim(self, sim, key, default):
        intent = self.selected[key]
        if intent.startswith("attack-"):
            target = ("B" if key[0] == "R" else "R") + (
                "_outpost" if intent == "attack-outpost" else "_base")
            building = sim.positions[target]
            if building["owner"] != key[0] and building["hp"]:
                site, r = sim.sites[target], sim.robots[key]
                return math.atan2(site["y"]-r["y"], site["x"]-r["x"])
        if not sim.targets(key, in_cone=False):
            moving = sim.robots[key]["vx"] or sim.robots[key]["vy"]
            return sim.robots[key]["yaw"] + sim.dt * (1 / 4.5 if moving else 1.0)
        return default
