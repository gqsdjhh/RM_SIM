"""Run against a dedicated test instance with ros_robots:=R7. Resets the match."""

import time

import rclpy
from rmcs_sim_interfaces.msg import (
    GoalPoint,
    MatchCommand,
    MatchState,
    RobotCommand,
    SimEvent,
)


def run():
    rclpy.init()
    node = rclpy.create_node("rmcs_sim_smoke")
    frames, events = [], []
    node.create_subscription(MatchState, "/rm_sim/state", frames.append, 5)
    node.create_subscription(SimEvent, "/rm_sim/events", events.append, 100)
    match = node.create_publisher(MatchCommand, "/rm_sim/match_cmd", 10)
    cmd = node.create_publisher(RobotCommand, "/rm_sim/cmd", 10)
    goal = node.create_publisher(GoalPoint, "/rm_sim/goal", 10)

    def until(condition, seconds=5):
        start = time.monotonic()
        while not condition():
            rclpy.spin_once(node, timeout_sec=0.05)
            if time.monotonic() - start > seconds:
                raise AssertionError("timed out: " + str(frames[-1:]))

    def robot(key):
        return next(r for r in frames[-1].robots if r.robot_id == key)

    try:
        until(lambda: frames and all(p.get_subscription_count() for p in (match, cmd, goal)))
        assert all(p.get_subscription_count() == 1 for p in (match, cmd, goal))
        ep = frames[-1].episode
        match.publish(MatchCommand(action="reset", scenario="start"))
        until(lambda: frames[-1].episode > ep)
        initial = frames[-1]
        assert len(initial.robots) == 8 and len(initial.positions) == 4
        assert initial.red_base_hp == initial.blue_base_hp == 10000
        assert initial.red_outpost_hp == initial.blue_outpost_hp == 1000
        assert initial.red_sentry_allowance == initial.blue_sentry_allowance == 300
        assert initial.remaining_s == 420.0 and not initial.running
        assert robot("R7").mode == "ros", "Launch the test node with ros_robots:=R7"
        assert all(r.mode == "ai" for r in initial.robots if r.robot_id != "R7")
        x0, y0 = robot("R7").x, robot("R7").y
        match.publish(MatchCommand(action="step"))
        until(lambda: frames[-1].tick == 1)
        assert (robot("R7").x, robot("R7").y) == (x0, y0)
        assert any(r.mode == "ai" and (r.vx or r.vy) for r in frames[-1].robots)
        goal.publish(GoalPoint(robot_id="R7", x=8.2, y=9.45))
        until(lambda: any(e.episode == initial.episode and "R7 标记目标" in e.text for e in events))
        until(lambda: any(e.episode == initial.episode and e.kind == "decision" for e in events))
        match.publish(MatchCommand(action="play"))
        until(lambda: frames[-1].running)
        cmd.publish(RobotCommand(robot_id="R7", vx=1.0, vy=0.5, yaw=0.8))
        until(lambda: robot("R7").x > x0 + 0.10 and robot("R7").y > y0 + 0.05)
        until(lambda: robot("R7").vx == 0.0)
        r = robot("R7")
        assert 0.10 < r.x - x0 <= 0.251 and abs(r.yaw - 0.8) < 0.001
        match.publish(MatchCommand(action="pause"))
        until(lambda: not frames[-1].running)
        match.publish(MatchCommand(action="reset"))
        until(lambda: frames[-1].episode > initial.episode)
        assert frames[-1].tick == 0 and not frames[-1].running
        assert robot("R7").mode == "ros" and robot("B7").mode == "ai"
        print(
            "PASS: state, goal, events, AI, step, play, vx, vy, yaw, TTL, pause, reset",
            len(frames),
            "frames",
            r.x,
            r.y,
            r.yaw,
        )
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    run()
