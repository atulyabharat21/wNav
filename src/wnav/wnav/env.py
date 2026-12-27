"""Fast 2-D training environment (Gymnasium). No ROS, no Gazebo."""
import math
import gymnasium as gym
import numpy as np

from wnav import common as C
from wnav.planner import build_grid, load_map, path_length, plan

N_BEAMS = 180
LIDAR_X = 0.15


class WarehouseEnv(gym.Env):
    def __init__(self, map_file, randomize=True, max_boxes=3, safety=False):
        self.cfg = load_map(map_file)
        self.grid = build_grid(self.cfg)
        self.randomize, self.max_boxes, self.safety = randomize, max_boxes, safety
        self.observation_space = gym.spaces.Box(-1.5, 1.5, (C.OBS_DIM,), np.float32)
        self.action_space = gym.spaces.Box(-1.0, 1.0, (2,), np.float32)
        self.beams = np.linspace(-math.pi, math.pi, N_BEAMS, endpoint=False)

    # ---------- world ----------
    def _free_point(self):
        res = self.cfg['resolution']
        rows, cols = np.nonzero(~self.grid)
        i = self.np_random.integers(len(rows))
        return np.array([(cols[i] + 0.5) * res, (rows[i] + 0.5) * res])

    def _set_obstacles(self, boxes):
        w, h = self.cfg['size']
        self.rects = np.array(list(self.cfg['shelves']) + boxes, dtype=float)
        all_r = list(self.rects) + [(w / 2, h / 2, w, h)]     # outer walls
        segs = []
        for cx, cy, sx, sy in all_r:
            x0, x1, y0, y1 = cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2
            segs += [(x0, y0, x1, y0), (x1, y0, x1, y1),
                     (x1, y1, x0, y1), (x0, y1, x0, y0)]
        self.segs = np.array(segs)

    def _random_boxes(self, path):
        """Unmapped boxes placed beside the path, only if it stays passable."""
        boxes = []
        for _ in range(self.np_random.integers(0, self.max_boxes + 1)):
            k = self.np_random.integers(len(path) // 5, max(len(path) * 4 // 5, len(path) // 5 + 1))
            d = path[min(k + 1, len(path) - 1)] - path[k - 1]
            n = np.array([-d[1], d[0]]) / (np.linalg.norm(d) + 1e-9)
            p = path[k] + n * self.np_random.uniform(0.25, 0.55) * self.np_random.choice([-1, 1])
            s = self.np_random.uniform(0.15, 0.3)
            cand = [p[0], p[1], s, s]
            far = min(math.dist(p, path[0]), math.dist(p, path[-1])) > 0.7
            test = build_grid(self.cfg, boxes + [cand], inflation=C.ROBOT_RADIUS + 0.12)
            if far and plan(test, path[0], path[-1], self.cfg['resolution']) is not None:
                boxes.append(cand)
        return boxes

    def _clearance(self):
        x, y = self.pose[:2]
        w, h = self.cfg['size']
        r = self.rects
        dx = np.maximum(np.abs(x - r[:, 0]) - r[:, 2] / 2, 0)
        dy = np.maximum(np.abs(y - r[:, 1]) - r[:, 3] / 2, 0)
        return min(np.hypot(dx, dy).min(), x, w - x, y, h - y) - C.ROBOT_RADIUS

    def _scan(self):
        x, y, yaw = self.pose
        ox, oy = x + LIDAR_X * math.cos(yaw), y + LIDAR_X * math.sin(yaw)
        ang = self.beams + yaw
        dx, dy = np.cos(ang)[:, None], np.sin(ang)[:, None]
        x0, y0, x1, y1 = self.segs.T
        ex, ey = x1 - x0, y1 - y0
        den = dx * ey - dy * ex
        den = np.where(np.abs(den) < 1e-9, 1e-9, den)
        t = ((x0 - ox) * ey - (y0 - oy) * ex) / den
        u = ((x0 - ox) * dy - (y0 - oy) * dx) / den
        t = np.where((t > 0) & (u >= 0) & (u <= 1), t, np.inf)
        r = t.min(axis=1)
        if self.randomize:
            r = r + self.np_random.normal(0, 0.02, r.shape)
            r[self.np_random.random(r.shape) < 0.02] = np.inf
        return r

    def _observe(self):
        self.points = C.scan_points(self._scan(), -math.pi, 2 * math.pi / N_BEAMS, LIDAR_X, 0.0)
        x, y, yaw = self.pose
        self.target = self.carrot.target(x, y)
        return C.make_obs(C.sectors(self.points), (x, y, yaw), self.target, self.goal, self.v, self.w)

    # ---------- gym API ----------
    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        while True:
            a, b = self._free_point(), self._free_point()
            if math.dist(a, b) < 2.0:
                continue
            path = plan(self.grid, a, b, self.cfg['resolution'])
            if path is not None:
                break
        self.path, self.goal = path, b
        self.ideal = path_length(path)
        d = path[min(5, len(path) - 1)] - path[0]
        yaw = math.atan2(d[1], d[0]) + self.np_random.uniform(-1.2, 1.2)
        self.pose = np.array([a[0], a[1], yaw])
        self.v = self.w = 0.0
        self.t = 0
        self.travelled = 0.0
        self.min_clear = 9.0
        self.carrot = C.Carrot(path)
        self._set_obstacles(self._random_boxes(path))
        self.gain = self.np_random.uniform(0.85, 1.1) if self.randomize else 1.0
        self.delay = int(self.np_random.integers(0, 2)) if self.randomize else 0
        self.queue = [(0.0, 0.0)] * self.delay
        self.max_steps = int(self.ideal / 0.2 / C.DT) + 100
        obs = self._observe()
        self.prev = math.dist(self.pose[:2], self.target)
        return obs, {}

    def step(self, action):
        v_cmd, w_cmd = C.action_to_cmd(action)
        if self.safety:
            v_cmd, w_cmd = C.safety_filter(self.points, v_cmd, w_cmd)
        self.queue.append((v_cmd, w_cmd))
        v_cmd, w_cmd = self.queue.pop(0)
        self.v += float(np.clip(v_cmd * self.gain - self.v, -0.1, 0.05))   # 1.0 / 0.5 m/s^2
        self.w += float(np.clip(w_cmd - self.w, -0.4, 0.4))
        x, y, yaw = self.pose
        i0 = self.carrot.i
        x += self.v * math.cos(yaw) * C.DT
        y += self.v * math.sin(yaw) * C.DT
        self.pose = np.array([x, y, C.wrap(yaw + self.w * C.DT)])
        self.travelled += abs(self.v) * C.DT
        self.t += 1
        obs = self._observe()

        clear = self._clearance()
        self.min_clear = min(self.min_clear, clear)
        progress = (self.carrot.i - i0) * 0.1            # metres gained along the path
        head = obs[C.N_SECTORS + 2]                      # cos(heading to carrot)
        reward = 2.0 * progress + 0.03 * head * self.v / C.V_MAX - 0.02
        reward -= 0.25 * max(0.0, 0.2 - clear) / 0.2 + 0.005 * abs(self.w)
        success = math.dist(self.pose[:2], self.goal) < C.GOAL_TOL
        crash = clear <= 0.0
        if success:
            reward += 10.0
        if crash:
            reward -= 15.0
        truncated = self.t >= self.max_steps
        info = {}
        if success or crash or truncated:
            info = {'success': success, 'collision': crash, 'time': self.t * C.DT,
                    'ratio': self.travelled / self.ideal, 'min_clear': self.min_clear}
        return obs, float(reward), success or crash, truncated, info
