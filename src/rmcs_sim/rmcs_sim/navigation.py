"""Deterministic paths to the walkable part of each scoring or supply zone."""

from collections import deque
from functools import lru_cache
import math

from .field import GRID, cell, clear, free, inside


_ROWS, _COLS = len(GRID), len(GRID[0])
_CELLS = [None if tile == "." else -1 for row in GRID for tile in row]


def _index(x, y):
    col, row = cell(x, y)
    return row * _COLS + col


def _center(i):
    row, col = divmod(i, _COLS)
    return (col + 0.5) / 10, (_ROWS - row - 0.5) / 10


@lru_cache(maxsize=16)
def _flow(cx, cy, rx, ry, circular, polygon=()):
    """Flood from all suitable standing positions, caching the next hop per cell."""
    # Building centers are solid. Prefer standing 20 cm inside the zone, but
    # use the deepest reachable cells if the open portion is narrower.
    candidates = {}
    for j in range(max(0, int((cy - ry) * 10)), min(_ROWS, int((cy + ry) * 10) + 1)):
        for i in range(max(0, int((cx - rx) * 10)), min(_COLS, int((cx + rx) * 10) + 1)):
            k = (_ROWS - 1 - j) * _COLS + i
            if _CELLS[k] is not None:
                continue
            x, y = _center(k)
            if polygon:
                zone = {"polygon": list(polygon)}
                if not inside({"x": x, "y": y}, zone):
                    continue
                distances = []
                for (ax, ay), (bx, by) in zip(polygon, polygon[1:] + polygon[:1]):
                    vx, vy = bx - ax, by - ay
                    scale = max(0, min(1, ((x-ax)*vx + (y-ay)*vy)/(vx*vx+vy*vy)))
                    distances.append(math.hypot(x-ax-scale*vx, y-ay-scale*vy))
                candidates[k] = min(distances)
                continue
            dx, dy = abs(x - cx), abs(y - cy)
            depth = rx - math.hypot(dx, dy) if circular else min(rx - dx, ry - dy)
            if depth >= 0:
                candidates[k] = depth
    margin = min(0.2, max(candidates.values(), default=0))
    queue = deque(k for k, depth in candidates.items() if depth >= margin)
    parent = _CELLS.copy()
    for k in queue:
        parent[k] = k
    while queue:
        k = queue.popleft()
        # The field has a solid border. Four-way adjacency excludes diagonal
        # shortcuts through corners, just as clear() does for straight lines.
        for neighbor in (k - 1, k + 1, k - _COLS, k + _COLS):
            if parent[neighbor] is None:
                parent[neighbor] = k
                queue.append(neighbor)
    return parent


def _mirror(x, y):
    return round(_COLS / 10 - x, 10), round(_ROWS / 10 - y, 10)


def route(x, y, zone):
    """Return clear waypoints, or [] when already inside or unreachable."""
    if not free(x, y) or inside({"x": x, "y": y}, zone):
        return []
    cx, cy = zone["x"], zone["y"]
    # Rotate opposing goals to share the same field and break ties identically.
    rotate = cx > _COLS / 20
    if rotate:
        cx, cy = _mirror(cx, cy)
    circular = "radius" in zone
    polygon = tuple(tuple(_mirror(u, v) if rotate else (u, v)) for u, v in zone.get("polygon", []))
    if polygon:
        rx = max(abs(u-cx) for u,v in polygon)
        ry = max(abs(v-cy) for u,v in polygon)
    else:
        rx, ry = (zone["radius"],) * 2 if circular else (zone["width"] / 2, zone["height"] / 2)
    parent = _flow(cx, cy, rx, ry, circular, polygon)

    k = _index(x, y)
    if rotate:
        # Exact grid edges can belong to a different cell after rotation.
        other = _index(*_mirror(x, y))
        k = len(parent) - 1 - k
        if parent[other] != -1 and clear(x, y, *_center(len(parent) - 1 - other)):
            k = other
    if parent[k] is None or parent[k] == -1:
        return []
    path = []
    while True:
        path.append(_center(len(parent) - 1 - k if rotate else k))
        if parent[k] == k:
            break
        k = parent[k]

    # Remove intermediate cells. Keep a verified visible point as the lower
    # bound so even a winding path can be simplified with few ray checks.
    result = []
    i = 0
    while i < len(path):
        lo, hi = i, len(path)
        while lo + 1 < hi:
            mid = (lo + hi) // 2
            if clear(x, y, *path[mid]):
                lo = mid
            else:
                hi = mid
        x, y = path[lo]
        result.append((x, y))
        i = lo + 1
    return result


def spread_goal(path, zone, reserved):
    """Separate teammates taking the same route, without crossing obstacles."""
    if not path or not reserved:
        return
    x, y = path[-1]

    def separation(point):
        return min(math.dist(point, goal) for goal in reserved)

    best = separation((x, y))
    if best >= 1.0:
        return
    # Search the same walkable part of the zone in 20 cm increments. Mirror
    # offsets too, so rotating the match does not affect tie breaking.
    direction = 0.2 if zone["x"] < _COLS / 20 else -0.2
    destination = None
    for i in range(-12, 13):
        for j in range(-12, 13):
            u, v = x + direction * i, y + direction * j
            if not inside({"x": u, "y": v}, zone) or not free(u, v):
                continue
            score = min(separation((u, v)), 1.1) - 0.02 * math.hypot(u - x, v - y)
            if score > best and clear(x, y, u, v):
                best, destination = score, (u, v)
    if destination:
        path.append(destination)
