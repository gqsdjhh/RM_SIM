"""Shared field geometry for movement, navigation and line of sight."""

import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def read(name):
    return json.loads((ROOT / name).read_text(encoding="utf8"))


GRID = read("field.json")


def cell(x, y):
    # World origin is the lower left. A pixel stands for a half-open square.
    return math.floor(x * 10), 149 - math.floor(y * 10)


def free(x, y):
    col, row = cell(x, y)
    return 0 <= col < 280 and 0 <= row < 150 and GRID[row][col] == "."


def inside(r, zone):
    if "polygon" in zone:
        x, y = r["x"], r["y"]
        points = zone["polygon"]
        result = False
        for (ax, ay), (bx, by) in zip(points, points[1:] + points[:1]):
            cross = (x - ax) * (by - ay) - (y - ay) * (bx - ax)
            if abs(cross) <= 1e-9 and min(ax, bx) - 1e-9 <= x <= max(ax, bx) + 1e-9 and min(ay, by) - 1e-9 <= y <= max(ay, by) + 1e-9:
                return True
            if (ay > y) != (by > y) and x < ax + (y - ay) * (bx - ax) / (by - ay):
                result = not result
        return result
    dx, dy = abs(r["x"] - zone["x"]), abs(r["y"] - zone["y"])
    if "radius" in zone:
        return math.hypot(dx, dy) <= zone["radius"]
    return dx <= zone["width"] / 2 and dy <= zone["height"] / 2


def clear(x, y, x1, y1, margin=0.0):
    """Grid traversal. Stop at the near face of a building's hit circle."""
    dx, dy = x1 - x, y1 - y
    d = math.hypot(dx, dy)
    if d <= margin:
        return True
    end = 1.0 - margin / d
    x, y, dx, dy = x * 10, y * 10, dx * 10, dy * 10
    i, j = math.floor(x), math.floor(y)
    sx, sy = (1 if dx > 0 else -1), (1 if dy > 0 else -1)
    ax = abs(1 / dx) if dx else math.inf
    ay = abs(1 / dy) if dy else math.inf
    tx = abs((i + int(dx > 0) - x) / dx) if dx else math.inf
    ty = abs((j + int(dy > 0) - y) / dy) if dy else math.inf

    def open_at(a, b):
        return 0 <= a < 280 and 0 <= b < 150 and GRID[149 - b][a] == "."

    while open_at(i, j):
        if min(tx, ty) >= end:
            return True
        if abs(tx - ty) < 1e-11:
            if not open_at(i + sx, j) or not open_at(i, j + sy):
                return False
            i, j, tx, ty = i + sx, j + sy, tx + ax, ty + ay
        elif tx < ty:
            i, tx = i + sx, tx + ax
        else:
            j, ty = j + sy, ty + ay
    return False
