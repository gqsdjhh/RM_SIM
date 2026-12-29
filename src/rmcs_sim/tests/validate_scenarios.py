"""Offline strategy matches and an isolated, seeded firing sample."""

import itertools
import math

from rmcs_sim.decision import STRATEGIES
from rmcs_sim.engine import Match
from rmcs_sim.field import free


def validate():
    for red, blue in itertools.product(STRATEGIES, repeat=2):
        if red == blue == "intent":
            continue
        m = Match(strategies={"R": red, "B": blue})
        assert m.scenario == "start" and m.tick == 0
        m.control("play")
        for _ in range(m.cfg["duration_s"] * m.hz):
            m.step()
            if m.result:
                break
        print(red, blue, m.tick, m.result, m.score, m.damage)
        assert m.result and not m.running
        assert all(free(r["x"], r["y"]) for r in m.robots.values())
        assert all(m.damage.values())
        assert all(m.robots[key]["shots"] for key in ("R7", "B7"))

    hits, shots = 0, 0
    m = Match()
    for seed in range(1000):
        m.reset(seed=seed)
        for r in m.robots.values():
            r["mode"] = "static"
        m.edit("R7", {"x": 12.3, "y": 10.65, "yaw": 0.0})
        m.edit("B3", {"x": 15.0, "y": 10.65, "yaw": math.pi})
        for _ in range(2 * m.hz):
            m.step()
        for key in ("R7", "B3"):
            hits += m.robots[key]["hits"]
            shots += m.robots[key]["shots"]
    print(f"hits = {hits} / {shots} = {hits / shots:.2%}")
    assert shots == 20000 and abs(hits / shots - 0.20) < 0.01


if __name__ == "__main__":
    validate()
