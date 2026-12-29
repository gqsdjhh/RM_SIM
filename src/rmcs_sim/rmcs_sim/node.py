"""ROS 2 adapter. Relative topic names can be isolated by a namespace."""

import json
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from rmcs_sim_interfaces.msg import (
    ControlInput,
    GoalPoint,
    MatchCommand,
    MatchInfo,
    MatchState,
    PositionState,
    RobotCommand,
    RobotInfo,
    RobotState,
    SimEvent,
    TeamInfo,
)

from .console import Console
from .engine import Match, num
from .sentry_intent import INTENTS


def copy_msg(cls, values):
    msg = cls()
    for name, typ in cls.get_fields_and_field_types().items():
        v = values[name]
        setattr(msg, name, float(v) if typ in ("float", "double") else v)
    return msg


class Arena(Node):
    def __init__(self):
        super().__init__("arena", namespace="rm_sim")

        def param(name, default):
            return self.declare_parameter(name, default).value

        cfg = param("config_path", "")
        self.sim = Match(
            param("scenario", "start"),
            param("seed", 2027),
            json.loads(Path(cfg).read_text()) if cfg else None,
            [k.strip() for k in param("ros_robots", "").split(",") if k.strip()],
            return_home_config=param("return_home_config", "") or None,
            strategies={
                "R": param("red_strategy", "balanced"),
                "B": param("blue_strategy", "guard"),
            },
        )
        self.console = Console(self.sim, ros=True)
        self.http = None
        self.last_event = 0
        self.info_pub = self.create_publisher(MatchInfo, "match_info", 1)
        self.state_pub = self.create_publisher(MatchState, "state", 5)
        self.event_pub = self.create_publisher(SimEvent, "events", 100)
        cmd_qos = QoSProfile(depth=16, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(RobotCommand, "cmd", self.command, cmd_qos)
        self.create_subscription(ControlInput, "control", self.control, cmd_qos)
        self.create_subscription(GoalPoint, "goal", self.goal, 10)
        self.create_subscription(MatchCommand, "match_cmd", self.match, 10)
        self.timer = self.create_timer(self.sim.dt, self.on_tick)
        if param("autoplay", False):
            self.sim.control("play")
        port = param("port", 8765)
        if param("web", True):
            self.http = self.console.serve(port)
            actual_port = self.http.server_address[1]
            port_file = Path.home() / ".cache/rm_sim/port"
            port_file.parent.mkdir(parents=True, exist_ok=True)
            port_file.write_text(str(actual_port))
            self.get_logger().info(f"本机仿真控制台  http://127.0.0.1:{actual_port}")
        self.get_logger().info(f"发布 {self.state_pub.topic_name} · {self.sim.hz} Hz")

    def safe(self, fn, *args):
        with self.console.lock:
            try:
                fn(*args)
            except (ValueError, KeyError, TypeError) as e:
                self.get_logger().warning(f"丢弃无效输入 {e}", throttle_duration_sec=2.0)

    def command(self, msg):
        self.safe(self.console.drive, msg.robot_id, msg.vx, msg.vy, msg.yaw, "ros")

    def control(self, msg):
        self.safe(self.apply_control, msg)

    def apply_control(self, msg):
        # Validate the complete batch before updating any robot command.
        strategies = dict(self.sim.strategies)
        for team, group in (("R", msg.red), ("B", msg.blue)):
            if group.strategy:
                self.sim.validate_strategy(team, group.strategy)
                if self.sim.running or self.sim.result:
                    raise ValueError("请在开局或暂停时切换策略")
                strategies[team] = group.strategy
        if list(strategies.values()).count("intent") > 1:
            raise ValueError("只允许单方使用 intent")
        if list(strategies.values()).count("return_home") > 1:
            raise ValueError("只允许单方使用回家测试")
        home_team = next((t for t in ("R", "B") if strategies[t] == "return_home"), None)
        if self.sim.home_team == home_team and home_team:
            other = "B" if home_team == "R" else "R"
            if strategies[other] != self.sim.strategies[other]:
                raise ValueError("请先退出回家测试再更改另一方策略")
        selections = []
        commands = []
        for team, group in (("R", msg.red), ("B", msg.blue)):
            if group.sentry_intent:
                if home_team:
                    raise ValueError("回家测试不接受哨兵意图输入")
                if strategies[team] != "intent":
                    raise ValueError("只能给选定一方的哨兵下发意图")
                if group.sentry_intent not in INTENTS or self.sim.result:
                    raise ValueError("哨兵意图无效或比赛已结束")
                if any(robot.id == 7 for robot in group.robots):
                    raise ValueError("同一批次不能同时给哨兵下发意图和速度")
                selections.append((team + "7", group.sentry_intent))
            seen = set()
            for robot in group.robots:
                if robot.id not in (1, 3, 4, 7) or robot.id in seen:
                    raise ValueError("控制组车号必须为 1、3、4、7，且同队内不能重复")
                seen.add(robot.id)
                commands.append(
                    (team + str(robot.id), num(robot.vx), num(robot.vy), num(robot.yaw))
                )
        # Leave special modes before entering their replacements in this atomic batch.
        for team in sorted(("R", "B"), key=lambda t: t != self.sim.home_team):
            if (
                self.sim.strategies[team] in ("intent", "return_home")
                and strategies[team] != self.sim.strategies[team]
            ):
                self.sim.set_strategy(team, "balanced")
        for team in sorted(("R", "B"), key=lambda t: strategies[t] == "return_home"):
            if self.sim.strategies[team] != strategies[team]:
                self.sim.set_strategy(team, strategies[team])
        for key, intent in selections:
            self.sim.set_sentry_intent(key, intent)
        for command in commands:
            self.console.drive(*command, "ros")

    def goal(self, msg):
        self.safe(self.sim.goal, msg.robot_id, msg.x, msg.y)

    def match(self, msg):
        self.safe(self.console.dispatch, {"op": msg.action, "scenario": msg.scenario or None})

    def on_tick(self):
        with self.console.lock:
            self.console.advance()
            s = self.sim
            info = MatchInfo(episode=s.episode, remaining_s=s.remaining)
            for team, name in (("R", "red"), ("B", "blue")):
                group = TeamInfo(
                    strategy=s.strategies[team],
                    sentry_intent=s.intents.selected[team + "7"]
                    if s.robots[team + "7"]["mode"] == "intent"
                    else "",
                    control=s.score[team],
                    base_hp=s.positions[team + "_base"]["hp"],
                    outpost_hp=s.positions[team + "_outpost"]["hp"],
                )
                group.robots = [
                    RobotInfo(
                        id=number,
                        x=float(s.robots[team + str(number)]["x"]),
                        y=float(s.robots[team + str(number)]["y"]),
                        hp=s.robots[team + str(number)]["hp"],
                        allowance=s.robots[team + str(number)]["allowance"],
                    )
                    for number in (1, 3, 4, 7)
                ]
                setattr(info, name, group)
            msg = MatchState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "rm_field"
            msg.episode, msg.tick, msg.running = s.episode, s.tick, s.running
            msg.remaining_s, msg.result = s.remaining, s.result
            for t, prefix in [("R", "red_"), ("B", "blue_")]:
                setattr(msg, prefix + "control", s.score[t])
                setattr(msg, prefix + "damage", s.damage[t])
                setattr(msg, prefix + "base_hp", s.positions[t + "_base"]["hp"])
                setattr(msg, prefix + "outpost_hp", s.positions[t + "_outpost"]["hp"])
                setattr(msg, prefix + "sentry_allowance", s.robots[t + "7"]["allowance"])
            msg.robots = [copy_msg(RobotState, r) for r in s.robots.values()]
            msg.positions = [copy_msg(PositionState, p) for p in s.positions.values()]
            events = [copy_msg(SimEvent, ev) for ev in s.events if ev["seq"] > self.last_event]
            self.last_event = s.seq
        self.info_pub.publish(info)
        self.state_pub.publish(msg)
        for event in events:
            self.event_pub.publish(event)

    def destroy_node(self):
        if self.http:
            self.http.shutdown()
            self.http.server_close()
        return super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = Arena()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
