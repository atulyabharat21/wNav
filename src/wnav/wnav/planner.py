"""Occupancy grid + A* + line-of-sight smoothing (no ROS imports)."""
import heapq
import math
import numpy as np
import yaml


def load_map(path):
    with open(path) as f:
        return yaml.safe_load(f)


def build_grid(cfg, extra=(), inflation=None):
    """True = blocked. Obstacles and walls are grown by `inflation`."""
    res = cfg['resolution']
    infl = cfg['inflation'] if inflation is None else inflation
    w, h = cfg['size']
    xs = (np.arange(int(round(w / res))) + 0.5) * res
    ys = (np.arange(int(round(h / res))) + 0.5) * res
    gx, gy = np.meshgrid(xs, ys)          # indexed [row=y, col=x]
    grid = (gx < infl) | (gx > w - infl) | (gy < infl) | (gy > h - infl)
    for cx, cy, sx, sy in list(cfg['shelves']) + list(extra):
        dx = np.maximum(np.abs(gx - cx) - sx / 2, 0)
        dy = np.maximum(np.abs(gy - cy) - sy / 2, 0)
        grid |= np.hypot(dx, dy) < infl
    return grid


def _cell(p, res):
    return int(p[1] / res), int(p[0] / res)


def astar(grid, start, goal):
    h_, w_ = grid.shape
    for r, c in (start, goal):
        if not (0 <= r < h_ and 0 <= c < w_) or grid[r, c]:
            return None

    def h(n):                              # octile distance, admissible
        dr, dc = abs(n[0] - goal[0]), abs(n[1] - goal[1])
        return max(dr, dc) + (math.sqrt(2) - 1) * min(dr, dc)

    moves = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
             (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]
    best, parent = {start: 0.0}, {}
    heap = [(h(start), 0.0, start)]
    while heap:
        _, g, node = heapq.heappop(heap)
        if node == goal:
            out = [node]
            while node in parent:
                node = parent[node]
                out.append(node)
            return out[::-1]
        if g > best[node]:
            continue
        for dr, dc, cost in moves:
            r, c = node[0] + dr, node[1] + dc
            if not (0 <= r < h_ and 0 <= c < w_) or grid[r, c]:
                continue
            if dr and dc and (grid[node[0], c] or grid[r, node[1]]):
                continue                   # no corner cutting
            ng = g + cost
            if ng < best.get((r, c), 1e18):
                best[(r, c)], parent[(r, c)] = ng, node
                heapq.heappush(heap, (ng + h((r, c)), ng, (r, c)))
    return None


def _visible(grid, a, b, res):
    n = int(math.dist(a, b) / (res / 4)) + 1
    for t in np.linspace(0, 1, n + 1):
        r, c = _cell((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])), res)
        if grid[r, c]:
            return False
    return True


def plan(grid, start_xy, goal_xy, res, spacing=0.1):
    """Return an Nx2 dense path in metres, or None."""
    cells = astar(grid, _cell(start_xy, res), _cell(goal_xy, res))
    if cells is None:
        return None
    pts = [tuple(start_xy)] + [((c + 0.5) * res, (r + 0.5) * res)
                               for r, c in cells[1:-1]] + [tuple(goal_xy)]
    short, i = [pts[0]], 0
    while i < len(pts) - 1:                # greedy shortcutting
        j = len(pts) - 1
        while j > i + 1 and not _visible(grid, pts[i], pts[j], res):
            j -= 1
        short.append(pts[j])
        i = j
    dense = []
    for a, b in zip(short[:-1], short[1:]):
        n = max(1, int(math.dist(a, b) / spacing))
        for t in np.linspace(0, 1, n, endpoint=False):
            dense.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
    dense.append(short[-1])
    return np.array(dense)


def path_length(p):
    return float(np.sum(np.hypot(*np.diff(np.asarray(p), axis=0).T)))
