"""ROS-independent, fixed-step 2D match. Internal angles and commands use radians."""

import copy
import math
import random
from collections import deque

from .decision import STRATEGIES, DecisionModule
from .field import GRID as GRID  # noqa: PLC0414 - retained public geometry export
from .field import cell as cell  # noqa: PLC0414 - retained public geometry export
from .field import clear, free, inside, read
from .return_home import ReturnHomeTest
from .sentry_intent import INTENTS, SentryIntents

SCENES = read("scenarios.json")
SIDES = ("R", "B")
LABEL = {"R": "红", "B": "蓝"}
NAME = {"base": "基地", "outpost": "前哨"}
MODES = {
    "ai": "自动",
    "static": "静止",
    "manual": "手动",
    "ros": "ROS 2",
    "intent": "哨兵意图",
    "return_home": "回家测试",
}


def other(team):
    return "B" if team == "R" else "R"


def angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def num(x, lo=-1e6, hi=1e6, integer=False):
    if type(x) not in (float, int) or not lo <= x <= hi or (integer and x != int(x)):
        raise ValueError(f"需要 {lo} 到 {hi} 的" + ("整数" if integer else "数值"))
    return int(x) if integer else float(x)


class Match:
    def __init__(
        self,
        scenario="start",
        seed=2027,
        cfg=None,
        ros_robots=(),
        strategies=None,
        return_home_config=None,
    ):
        self.return_home_config = return_home_config
        self.cfg = copy.deepcopy(cfg) if cfg is not None else read("config.json")
        c = self.cfg
        ms = num(c["step_ms"], 10, 100, True)
        if 1000 % ms:
            raise ValueError("step_ms 必须整除 1000")
        self.hz = 1000 // ms
        self.dt = ms / 1000
        num(c["hit_probability"], 0, 1)
        num(c["half_angle_deg"], 0, 180)
        num(c["fire_hz"], 0.01, self.hz)
        num(c["duration_s"], 1, 3600, True)
        for k in (
            "range_m",
            "max_speed_mps",
            "max_yaw_rate_dps",
            "capture_s",
            "command_ttl_ms",
        ):
            num(c[k], 0.01, 10000)
        num(c["damage"], 0, 65535, True)
        num(c["supply_per_min"], 0, 10000, True)
        if set(c["roles"]) != {"1", "3", "4", "7"}:
            raise ValueError("角色编号必须为 1、3、4、7")
        for role in c["roles"].values():
            num(role["hp"], 1, 65535, True)
            num(role["allowance"], 0, 99999, True)
        for kind in NAME:
            num(c["sites_red"][kind]["hp"], 1, 65535, True)
        self.capture_ticks = max(1, round(c["capture_s"] * self.hz))
        self.fire_ticks = math.ceil(self.hz / c["fire_hz"])
        self.ros_robots = frozenset(ros_robots)
        if self.ros_robots - {t + n for t in SIDES for n in c["roles"]}:
            raise ValueError("ros_robots 包含无效编号")
        self.strategies = {"R": "balanced", "B": "guard"}
        if strategies is not None:
            for team, strategy in strategies.items():
                self.validate_strategy(team, strategy)
            self.strategies.update(strategies)
        if list(self.strategies.values()).count("intent") > 1:
            raise ValueError("只允许单方使用 intent 策略")
        if list(self.strategies.values()).count("return_home") > 1:
            raise ValueError("只允许单方使用回家测试")
        self.seq = self.episode = 0
        self.sites = {}
        for team in SIDES:
            for kind, p in c["sites_red"].items():
                z = dict(p)
                if team == "B":
                    z.update(x=28 - p["x"], y=15 - p["y"])
                    if "polygon" in p:
                        z["polygon"] = [
                            [round(28 - x, 4), round(15 - y, 4)] for x, y in p["polygon"]
                        ]
                self.sites[team + "_" + kind] = z
        SentryIntents().add_sites(self)
        self.events = deque(maxlen=512)
        self.reset(scenario, seed)

    def log(self, kind, text):
        self.seq += 1
        self.events.append(
            {
                "seq": self.seq,
                "tick": self.tick,
                "episode": self.episode,
                "kind": kind,
                "text": text,
            }
        )

    @staticmethod
    def validate_strategy(team, strategy):
        if team not in SIDES or strategy not in STRATEGIES:
            raise ValueError("队伍或策略无效")

    def set_strategy(self, team, strategy):
        self.validate_strategy(team, strategy)
        if self.running or self.result:
            raise ValueError("请在开局前或暂停时切换策略")
        if strategy == "intent" and self.strategies[other(team)] == "intent":
            raise ValueError("只允许单方使用 intent，请先切换另一方策略")
        if strategy == "return_home" and self.home_team not in (None, team):
            raise ValueError("只允许单方使用回家测试")
        if self.home_team and team != self.home_team:
            raise ValueError("请先退出另一方回家测试")
        previous = self.strategies[team]
        if previous == strategy:
            return
        if previous == "return_home":
            self.home.deactivate(self)
        self.strategies[team] = strategy
        for key, robot in self.robots.items():
            if key[0] != team:
                continue
            if strategy == "intent":
                robot["mode"] = "intent" if key[1] == "7" else "ai"
            elif previous == "intent":
                robot["mode"] = "ai"
            if robot["mode"] in ("ai", "intent"):
                self.stop(key)
                self.ai.forget(key)
                self.intents.forget(key)
        if strategy == "return_home":
            self.home.activate(self, team)
        self.log("decision", f"{LABEL[team]}方策略 · {STRATEGIES[strategy]}")
        self.ai.plan(self)

    def reset(self, scenario=None, seed=None):
        scenario = scenario or self.scenario
        if scenario not in SCENES:
            raise ValueError("仅支持双方开局 (start)")
        spec = SCENES[scenario]
        self.seed = self.seed if seed is None else num(seed, 0, 2147483647, True)
        self.scenario = scenario
        self.episode += 1
        self.events.clear()
        self.running, self.result, self.speed = False, "", 1
        self.tick = 0
        self.ai = DecisionModule()
        self.intents = SentryIntents()
        self.home = ReturnHomeTest(self.return_home_config)
        self.robots, self.positions, self.rng, self.commands, self.goals = (
            {},
            {},
            {},
            {},
            {},
        )
        self.score = dict.fromkeys(SIDES, 0)
        self.credit = {(team, kind): 0 for team in SIDES for kind in NAME}
        self.damage = dict.fromkeys(SIDES, 0)
        self.tracers = []
        for team in SIDES:
            for kind in NAME:
                key = team + "_" + kind
                self.positions[key] = {
                    "site_id": key,
                    "owner": team,
                    "controller": team,
                    "progress": 0.0,
                    "contested": False,
                    "hp": self.sites[key]["hp"],
                    "shield": kind == "base",
                    "count": 0,
                }
            for n, role in self.cfg["roles"].items():
                key = team + n
                x, y, deg = spec["red"][n]
                if team == "B":
                    x, y, deg = 28 - x, 15 - y, deg + 180
                if not free(x, y):
                    raise ValueError("场景出生点不可达 " + key)
                self.robots[key] = {
                    "robot_id": key,
                    "x": x,
                    "y": y,
                    "vx": 0.0,
                    "vy": 0.0,
                    "yaw": angle(math.radians(deg)),
                    "max_hp": role["hp"],
                    "hp": role["hp"],
                    "allowance": role["allowance"],
                    "alive": True,
                    "mode": ("intent" if n == "7" else "ai")
                    if self.strategies[team] == "intent"
                    else ("ros" if key in self.ros_robots else "ai"),
                    "target_id": "",
                    "shots": 0,
                    "hits": 0,
                    "next_fire": 0,
                    "bank_minute": 0,
                    "blocked": False,
                    "auto": role["armed"],
                }
                self.rng[key] = random.Random(f"{self.seed}/{key}")
        if self.home_team:
            self.home.activate(self, self.home_team)
        self.log("system", spec["title"] + f" · 种子 {self.seed}")
        self.log(
            "decision",
            " · ".join(f"{LABEL[t]}方 {STRATEGIES[self.strategies[t]]}" for t in SIDES),
        )
        self.log("system", "ROS 2 接管 · " + ("、".join(sorted(self.ros_robots)) or "无"))
        self.refresh()

    @property
    def home_team(self):
        return next((t for t in SIDES if self.strategies[t] == "return_home"), None)

    def set_home_calculation(self, enabled):
        if not isinstance(enabled, bool):
            raise ValueError("实时计算开关必须为布尔值")
        if not self.home_team or self.result:
            raise ValueError("请在回家测试未结束时切换实时计算")
        if enabled:
            preserve = bool(self.home.data and self.home.data["status"] == "executing")
            data = self.home.enable(self, self.home_team, preserve_execution=preserve)
            if not preserve:
                self.log("decision", f"回家测试 · 开启实时计算，已评估 {data['total']} 条候选路线")
            else:
                self.log("decision", "回家测试 · 开启实时计算")
        else:
            self.home.disable(self)
            self.log("decision", "回家测试 · 关闭实时计算")

    def plan_home(self):
        if not self.home_team or self.running or self.result:
            raise ValueError("请在回家测试暂停时计算路线")
        data = self.home.plan(self, self.home_team)
        self.log("decision", f"回家测试 · 已评估 {data['total']} 条候选路线")

    @property
    def remaining(self):
        return max(0.0, (self.cfg["duration_s"] * self.hz - self.tick) / self.hz)

    def snapshot(self):
        snap = copy.deepcopy(
            {
                "episode": self.episode,
                "tick": self.tick,
                "remaining_s": self.remaining,
                "running": self.running,
                "speed": self.speed,
                "scenario": self.scenario,
                "strategies": self.strategies,
                "return_home_enabled": self.home.enabled,
                "sentry_intents": self.intents.selected,
                "decisions": {
                    key: {field: d[field] for field in ("action", "reason", "goal", "zone")}
                    for key, d in self.ai.decisions.items()
                },
                "seed": self.seed,
                "result": self.result,
                "robots": self.robots,
                "positions": self.positions,
                "control": self.score,
                "damage": self.damage,
                "logs": list(self.events)[-90:],
                "tracers": self.tracers,
                "goals": self.goals,
            }
        )
        snap["return_home"] = self.home.snapshot()
        return snap

    def set_sentry_intent(self, key, intent):
        if self.home_team:
            raise ValueError("请先退出回家测试再设置哨兵意图")
        if self.result:
            raise ValueError("本局已结束，请先重置")
        if key not in self.intents.selected or intent not in INTENTS:
            raise ValueError("仅支持 R7、B7 和六种哨兵意图")
        if self.strategies[key[0]] != "intent":
            raise ValueError("请先将该方队伍策略切换为 intent")
        self.intents.select(key, intent)
        self.stop(key)
        self.ai.forget(key)
        self.robots[key]["mode"] = "intent"
        self.log("decision", key + " 哨兵意图 · " + INTENTS[intent])
        self.refresh()

    def stop(self, key):
        self.commands.pop(key, None)
        self.robots[key].update(vx=0.0, vy=0.0, blocked=False)

    def edit(self, key, fields):
        r = self.robots[key]
        if self.home_team and self.running:
            raise ValueError("回家测试中请先暂停再编辑")
        if self.result:
            raise ValueError("本局已结束，请先重置")
        if not fields or set(fields) - {
            "x",
            "y",
            "hp",
            "allowance",
            "yaw",
            "mode",
            "auto",
        }:
            raise ValueError("编辑字段不正确")
        x, y = num(fields.get("x", r["x"])), num(fields.get("y", r["y"]))
        if not free(x, y):
            raise ValueError("车心必须位于白色主通路")
        hp = num(fields.get("hp", r["hp"]), 0, r["max_hp"], True)
        ammo = num(fields.get("allowance", r["allowance"]), 0, 99999, True)
        yaw = angle(num(fields.get("yaw", r["yaw"])))
        mode = fields.get("mode", r["mode"])
        auto = fields.get("auto", r["auto"])
        if mode not in MODES or not isinstance(auto, bool):
            raise ValueError("控制方式或自动发射设置错误")
        expected = "return_home" if key == (self.home_team or "") + "7" else "static"
        if self.home_team and mode != expected:
            raise ValueError("回家测试只控制选定一方哨兵，其余车辆保持静止")
        if mode == "return_home" and not self.home_team:
            raise ValueError("请先选择回家测试策略")
        if (
            not self.home_team
            and self.strategies[key[0]] == "intent"
            and mode != ("intent" if key[1] == "7" else "ai")
        ):
            raise ValueError("intent 比赛中哨兵使用意图，其余车辆使用均衡推进")
        if mode == "intent" and self.strategies[key[0]] != "intent":
            raise ValueError("请先选择 intent 队伍策略")
        if mode == "intent" and key[1] != "7":
            raise ValueError("哨兵意图模式只允许 7 号")
        self.stop(key)
        self.ai.forget(key)
        self.intents.forget(key)
        r.update(
            x=x,
            y=y,
            mode=mode,
            alive=hp > 0,
            hp=hp,
            allowance=ammo,
            yaw=yaw,
            auto=auto and self.cfg["roles"][key[1]]["armed"],
        )
        if self.home_team:
            if self.home.enabled:
                if self.robots[self.home_team + "7"]["alive"]:
                    preserve = bool(self.home.data and self.home.data["status"] == "executing")
                    self.home.plan(
                        self, self.home_team, enumerate_all=True, preserve_execution=preserve
                    )
                else:
                    self.home.invalidate()
            else:
                self.home.invalidate()
        self.log("edit", f"{key} · {MODES[mode]}  ({x:.2f}, {y:.2f})  {hp} HP / {ammo} 发")
        self.refresh()

    def command(self, key, vx, vy, yaw, source="ros"):
        r = self.robots[key]
        if (
            source not in ("manual", "ros", "ai", "intent", "return_home")
            or source != r["mode"]
            or not r["alive"]
            or self.result
        ):
            return False
        vx, vy, yaw = num(vx), num(vy), num(yaw)
        scale = max(1.0, math.hypot(vx, vy) / self.cfg["max_speed_mps"])
        ttl = math.ceil(self.cfg["command_ttl_ms"] / self.cfg["step_ms"])
        self.commands[key] = (vx / scale, vy / scale, angle(yaw), self.tick + ttl)
        return True

    def goal(self, key, x, y):
        if key not in self.robots or not free(num(x), num(y)):
            raise ValueError("目标点或编号无效")
        self.goals[key] = [x, y]
        self.log("system", f"{key} 标记目标 ({x:.1f}, {y:.1f})，不执行导航")

    def control(self, action, scenario=None, seed=None):
        if action == "reset":
            self.reset(scenario, seed)
        elif self.result:
            raise ValueError("本局已结束，请先重置")
        elif action in ("play", "pause"):
            if action == "play" and self.home_team:
                self.home.start(self, self.home_team)
            self.running = action == "play"
            if (
                self.home_team
                and self.home.data
                and self.home.data["status"] in ("arrived", "dead", "finished")
            ):
                self.running = False
            if not self.running:
                for key in self.robots:
                    self.stop(key)
            self.log("system", "比赛开始 / 继续" if self.running else "已暂停")
        elif action == "step" and not self.running:
            if self.home_team:
                self.home.start(self, self.home_team)
                if self.home.data["status"] == "arrived":
                    return
            self.step()
            self.running = False
        else:
            raise ValueError("操作无效，单步前请暂停")

    def move(self, key, r):
        cmd = self.commands.get(key)
        if not cmd or self.tick >= cmd[3] or not r["alive"]:
            self.stop(key)
            return
        vx, vy, yaw, _ = cmd
        delta = angle(yaw - r["yaw"])
        rate = math.radians(self.cfg["max_yaw_rate_dps"]) * self.dt
        r["yaw"] = angle(r["yaw"] + max(-rate, min(rate, delta)))
        x, y = r["x"], r["y"]
        a, b = x + vx * self.dt, y + vy * self.dt
        blocked = False
        if not free(a, b) or not clear(x, y, a, b):
            blocked = True
            # Resolve the larger component first, then slide along the wall.
            options = [(a, y), (x, b)]
            if abs(vy) > abs(vx):
                options.reverse()
            a, b = next(((u, v) for u, v in options if free(u, v) and clear(x, y, u, v)), (x, y))
            if not r["blocked"]:
                self.log("move", key + " 接触地图边界")
        r.update(x=a, y=b, vx=(a - x) / self.dt, vy=(b - y) / self.dt, blocked=blocked)

    def targets(self, key, *, in_cone=True):
        """Visible targets for aiming or, restricted to the firing cone, shooting."""
        r, c = self.robots[key], self.cfg
        if not r["alive"] or not r["auto"] or not r["allowance"]:
            return []
        candidates = []

        def consider(k, p, radius=0.0):
            dx, dy = p["x"] - r["x"], p["y"] - r["y"]
            d = math.hypot(dx, dy)
            if d < 1e-8 or d > c["range_m"]:
                return
            err = abs(angle(math.atan2(dy, dx) - r["yaw"]))
            if (not in_cone or err <= math.radians(c["half_angle_deg"]) + 1e-10) and clear(
                r["x"], r["y"], p["x"], p["y"], radius
            ):
                candidates.append((round(err, 10), d, k))

        for k, enemy in self.robots.items():
            if k[0] != key[0] and enemy["alive"]:
                consider(k, enemy)
        if c["structures"]:
            for k, site in self.positions.items():
                if site["owner"] != key[0] and not site["shield"] and site["hp"]:
                    consider(k, self.sites[k], self.sites[k]["hit_radius"])
        return candidates

    def target(self, key):
        candidates = self.targets(key)
        return min(candidates)[2] if candidates else ""

    def refresh(self):
        for key, r in self.robots.items():
            r["target_id"] = self.target(key)
        if not self.result:
            self.ai.plan(self)

    def update_shields(self):
        for t in SIDES:
            out = self.positions[t + "_outpost"]
            self.positions[t + "_base"]["shield"] = out["owner"] == out["controller"] == t

    def capture(self):
        for key, s in self.positions.items():
            zones = [self.sites[key]]
            if key.endswith("outpost"):
                zones.append(self.sites[key[0] + "_highland"])
            elif key[0] + "_fortress" in self.sites:
                zones.append(self.sites[key[0] + "_fortress"])
            teams = {
                k[0]
                for k, r in self.robots.items()
                if r["alive"] and any(inside(r, z) for z in zones)
            }
            s["contested"] = len(teams) == 2
            if s["contested"]:
                continue
            attack = other(s["owner"])
            s["count"] = min(
                self.capture_ticks, max(0, s["count"] + (1 if attack in teams else -1))
            )
            s["progress"] = s["count"] / self.capture_ticks
            before = s["controller"]
            if s["count"] == self.capture_ticks:
                s["controller"] = attack
            elif s["count"] == 0:
                s["controller"] = s["owner"]
            if s["controller"] != before:
                what = "恢复完全控制" if s["controller"] == s["owner"] else "取得临时控制"
                self.log(
                    "zone",
                    LABEL[s["controller"]] + "方" + what + " · " + self.describe(key),
                )
        self.update_shields()

    def describe(self, key):
        return key if key in self.robots else LABEL[key[0]] + "侧" + NAME[key[2:]]

    def resolve_fire(self):
        damage = {}
        for key, r in self.robots.items():
            k = self.target(key)
            if not k or self.tick < r["next_fire"]:
                continue
            r["next_fire"] = self.tick + self.fire_ticks
            r["allowance"] -= 1
            r["shots"] += 1
            hit = self.rng[key].random() < self.cfg["hit_probability"]
            end = self.robots.get(k) or self.sites[k]
            self.tracers.append(
                {
                    "src": key,
                    "dst": k,
                    "start": [r["x"], r["y"]],
                    "end": [end["x"], end["y"]],
                    "hit": hit,
                    "tick": self.tick,
                }
            )
            if hit:
                r["hits"] += 1
                damage[k] = damage.get(k, 0) + self.cfg["damage"]
            self.log(
                "hit" if hit else "miss",
                f"{key} → {self.describe(k)}  "
                + ("命中" if hit else "未命中")
                + f" · 余 {r['allowance']} 发",
            )
        # Resolve every shot from the same snapshot. Eliminated robots can trade hits.
        for k, total in damage.items():
            unit = self.robots.get(k) or self.positions[k]
            actual = min(unit["hp"], total)
            unit["hp"] -= actual
            attacker = other(k[0] if k in self.robots else unit["owner"])
            self.damage[attacker] += actual
            if unit["hp"]:
                continue
            if k in self.robots:
                unit["alive"] = False
                self.stop(k)
                self.ai.forget(k)
                self.log("down", k + " 已阵亡")
            elif k.endswith("outpost"):
                # Destruction without a prior capture is represented as an
                # instantaneous temporary capture followed by transfer.
                unit.update(owner=attacker, controller=attacker, hp=500, count=0, progress=0.0)
                self.log(
                    "zone",
                    self.describe(k) + " 由" + LABEL[attacker] + "方重建 · 500 HP",
                )
            else:
                self.log("down", self.describe(k) + " 被击毁")
        self.update_shields()

    def supply(self):
        for key, r in self.robots.items():
            if not r["alive"] or not inside(r, self.sites[key[0] + "_supply"]):
                continue
            minute = self.tick // (60 * self.hz)
            if key[1] == "7" and minute > r["bank_minute"]:
                delta = (minute - r["bank_minute"]) * self.cfg["supply_per_min"]
                r["allowance"] += delta
                r["bank_minute"] = minute
                self.log("supply", f"{key} 补给 +{delta} 发")
            if self.tick % self.hz == 0 and r["hp"] < r["max_hp"]:
                delta = min(r["max_hp"] - r["hp"], round(0.1 * r["max_hp"]))
                r["hp"] += delta
                self.log("supply", f"{key} 补给 +{delta} HP")

    def score_tick(self):
        # Credit only complete intervals, never retroactively reward the capture tick.
        for kind, points in (("outpost", 1), ("base", 3)):
            a, b = (self.positions[t + "_" + kind]["controller"] for t in SIDES)
            if a == b:
                key = (a, kind)
                self.credit[key] += 1
                whole, self.credit[key] = divmod(self.credit[key], self.hz)
                self.score[a] += points * whole

    def finish(self):
        bases = [self.positions[t + "_base"]["hp"] for t in SIDES]
        if min(bases) and self.remaining > 0:
            return
        tests = (
            [("基地击毁", bases)]
            if not min(bases)
            else [
                ("累计控制度", [self.score[t] for t in SIDES]),
                ("有效伤害", [self.damage[t] for t in SIDES]),
                (
                    "存活机器人总血量",
                    [sum(r["hp"] for k, r in self.robots.items() if k[0] == t) for t in SIDES],
                ),
            ]
        )
        self.result = "平局"
        for reason, (a, b) in tests:
            if a != b:
                self.result = ("红" if a > b else "蓝") + "方胜 · " + reason
                break
        self.running = False
        for key in self.robots:
            self.stop(key)
        self.log("system", "比赛结束 · " + self.result)

    def step(self):
        if self.result:
            return
        self.score_tick()
        self.ai.drive(self)
        self.home.drive(self)
        for key, r in self.robots.items():
            self.move(key, r)
        self.tick += 1
        self.tracers = [t for t in self.tracers if (self.tick - t["tick"]) * self.dt < 0.15]
        self.capture()
        self.supply()
        self.resolve_fire()
        self.finish()
        self.home.record(self)
        if (
            self.home_team
            and self.home.enabled
            and not self.result
            and self.home.data
            and self.home.data["status"] == "executing"
            and self.robots[self.home_team + "7"]["alive"]
        ):
            self.home.plan(
                self, self.home_team, enumerate_all=True, preserve_execution=True
            )
        self.refresh()
