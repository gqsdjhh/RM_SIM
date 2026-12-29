"""Verify the grouped topics in an isolated ROS domain, without a web server."""
import math
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rmcs_sim_interfaces.msg import ControlInput, MatchInfo, RobotControl, TeamControl

from rmcs_sim.node import Arena


def run():
    rclpy.init(args=["--ros-args", "-p", "web:=false",
                    "-p", "ros_robots:=R1,R3,R4,R7,B1,B3,B4,B7"])
    arena = Arena()
    client = rclpy.create_node("grouped_interface_check")
    executor = SingleThreadedExecutor()
    executor.add_node(arena)
    executor.add_node(client)
    frames = []
    subscription = client.create_subscription(MatchInfo, "/rm_sim/match_info", frames.append, 1)
    publisher = client.create_publisher(ControlInput, "/rm_sim/control", 1)

    def until(condition):
        deadline = time.monotonic() + 5
        while not condition():
            executor.spin_once(timeout_sec=0.01)
            assert time.monotonic() < deadline, "ROS topic timed out"

    try:
        until(lambda: frames and publisher.get_subscription_count() == 1)
        frame = frames[-1]
        for side, team in ((frame.red, "R"), (frame.blue, "B")):
            assert [r.id for r in side.robots] == [1, 3, 4, 7]
            for robot in side.robots:
                source = arena.sim.robots[team + str(robot.id)]
                assert (robot.x, robot.y, robot.hp, robot.allowance) == (
                    source["x"], source["y"], source["hp"], source["allowance"])
            assert side.base_hp == 10000 and side.outpost_hp == 1000
        command = ControlInput(
            red=TeamControl(robots=[RobotControl(id=7, vx=1.0, vy=0.5, yaw=0.8)]),
            blue=TeamControl(robots=[RobotControl(id=4, vx=-1.0, vy=0.0, yaw=-0.5)]))
        publisher.publish(command)
        until(lambda: "R7" in arena.sim.commands and "B4" in arena.sim.commands)
        assert set(arena.sim.commands) == {"R7", "B4"}
        assert arena.sim.commands["R7"][:3] == (1.0, 0.5, 0.8)
        previous = arena.sim.commands.copy()
        invalid = ControlInput(red=TeamControl(robots=[
            RobotControl(id=1, vx=2.0), RobotControl(id=7, vx=math.nan)]))
        try:
            arena.apply_control(invalid)
        except ValueError:
            pass
        else:
            raise AssertionError("Invalid batch accepted")
        assert arena.sim.commands == previous
        duplicate = ControlInput(red=TeamControl(robots=[RobotControl(id=1), RobotControl(id=1)]))
        try:
            arena.apply_control(duplicate)
        except ValueError:
            pass
        else:
            raise AssertionError("Duplicate IDs accepted")
        until(lambda: not arena.sim.commands)
        arena.sim.edit("R7", {"hp": 0, "allowance": 42})
        until(lambda: frames[-1].red.robots[3].hp == 0)
        assert frames[-1].red.robots[3].allowance == 42
        episode = arena.sim.episode
        arena.sim.reset()
        until(lambda: frames[-1].episode > episode)
        assert frames[-1].remaining_s == 420.0
        assert frames[-1].red.robots[3].hp == 400
        publisher.publish(ControlInput(red=TeamControl(strategy="intent", sentry_intent="attack-base")))
        until(lambda: frames[-1].red.strategy == "intent" and frames[-1].red.sentry_intent == "attack-base")
        assert arena.sim.robots["R7"]["mode"] == "intent"
        assert arena.sim.robots["B7"]["mode"] == "ros"
        assert all(arena.sim.robots["R"+n]["mode"] == "ai" for n in ("1", "3", "4"))
        previous = dict(arena.sim.strategies)
        try:
            arena.apply_control(ControlInput(blue=TeamControl(strategy="intent")))
        except ValueError:
            pass
        else:
            raise AssertionError("Two intent teams accepted")
        assert arena.sim.strategies == previous
        publisher.publish(ControlInput(red=TeamControl(strategy="balanced"),
                                       blue=TeamControl(strategy="intent", sentry_intent="cruise-at-home")))
        until(lambda: frames[-1].blue.sentry_intent == "cruise-at-home")
        assert arena.sim.robots["R7"]["mode"] == "ai"
        assert arena.sim.robots["B7"]["mode"] == "intent"
        publisher.publish(ControlInput(red=TeamControl(strategy="return_home")))
        until(lambda: frames[-1].red.strategy == "return_home")
        assert arena.sim.robots["R7"]["mode"] == "return_home"
        assert all(r["mode"] == "static" for k,r in arena.sim.robots.items() if k != "R7")
        before = dict(arena.sim.strategies)
        try:
            arena.apply_control(ControlInput(blue=TeamControl(strategy="return_home")))
        except ValueError:
            pass
        else:
            raise AssertionError("Two home-test teams accepted")
        assert before == arena.sim.strategies
        publisher.publish(ControlInput(red=TeamControl(strategy="balanced"), blue=TeamControl(strategy="return_home")))
        until(lambda: frames[-1].blue.strategy == "return_home")
        assert arena.sim.robots["B7"]["mode"] == "return_home"
        arena.sim.plan_home()
        assert arena.sim.home.data["robot_id"] == "B7"
        print("PASS grouped state, controls, intent switching and single-side return-home handoff")
    finally:
        client.destroy_subscription(subscription)
        executor.shutdown()
        client.destroy_node()
        arena.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    run()
