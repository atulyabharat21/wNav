"""Code shared by training and the ROS nodes. Keep this the only definition."""
import math
import numpy as np

N_SECTORS = 36
LIDAR_MAX = 4.0          # m, ranges are clipped here
ROBOT_RADIUS = 0.29      # QBot Platform: 570 mm diameter
V_MAX = 0.5              # m/s (QBot nominal is 0.7)
W_MAX = 1.5              # rad/s
LOOKAHEAD = 0.9          # m, carrot distance along the planned path
GOAL_TOL = 0.25          # m
DT = 0.1                 # s, policy period
OBS_DIM = N_SECTORS + 6


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def scan_points(ranges, angle_min, angle_inc, x_off, yaw_off, range_min=0.05):
    """LaserScan -> Nx2 points in the base frame (x forward, y left)."""
    r = np.asarray(ranges, dtype=np.float64)
    a = angle_min + angle_inc * np.arange(r.size) + yaw_off
    ok = np.isfinite(r) & (r > range_min)
    pts = np.stack([x_off + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)
    # drop returns from the robot's own structure
    return pts[np.hypot(pts[:, 0], pts[:, 1]) > 0.2]


def sectors(points):
    """Nearest distance in each of N_SECTORS angular bins over [-pi, pi)."""
    out = np.full(N_SECTORS, LIDAR_MAX)
    if len(points):
        d = np.hypot(points[:, 0], points[:, 1])
        a = np.arctan2(points[:, 1], points[:, 0])
        idx = ((a + math.pi) / (2 * math.pi) * N_SECTORS).astype(int) % N_SECTORS
        np.minimum.at(out, idx, np.minimum(d, LIDAR_MAX))
    return out


def make_obs(sec, pose, carrot, goal, v, w):
    x, y, yaw = pose
    dx, dy = carrot[0] - x, carrot[1] - y
    head = wrap(math.atan2(dy, dx) - yaw)
    goal_d = math.hypot(goal[0] - x, goal[1] - y)
    extra = [min(math.hypot(dx, dy), 2.0) / 2.0, math.sin(head), math.cos(head),
             v / V_MAX, w / W_MAX, min(goal_d, 4.0) / 4.0]
    # exponential proximity: high resolution where it matters (close range)
    near = np.exp(-np.maximum(sec - ROBOT_RADIUS, 0.0) / 0.6)
    return np.concatenate([near, extra]).astype(np.float32)


def action_to_cmd(a, v_max=V_MAX, w_max=W_MAX):
    a = np.clip(a, -1.0, 1.0)
    return float((a[0] + 1.0) / 2.0 * v_max), float(a[1] * w_max)


class Carrot:
    """Moves a look-ahead target forward along a dense path."""

    def __init__(self, path, spacing=0.1):
        self.path = np.asarray(path)
        self.step = int(round(LOOKAHEAD / spacing))
        self.i = 0

    def target(self, x, y):
        window = self.path[self.i:self.i + 25]
        self.i += int(np.argmin(np.hypot(window[:, 0] - x, window[:, 1] - y)))
        return self.path[min(self.i + self.step, len(self.path) - 1)]


def safety_filter(points, v, w, margin=0.12):
    """Deployment guard: no forward motion if something is just ahead."""
    if len(points):
        ahead = ((points[:, 0] > 0.0) & (points[:, 0] < ROBOT_RADIUS + margin)
                 & (np.abs(points[:, 1]) < ROBOT_RADIUS))
        if np.count_nonzero(ahead) >= 2:
            return 0.0, w
    return v, w


def pursuit(pose, carrot, v_max=V_MAX):
    """Non-learned baseline used to debug the pipeline."""
    x, y, yaw = pose
    head = wrap(math.atan2(carrot[1] - y, carrot[0] - x) - yaw)
    w = float(np.clip(2.0 * head, -W_MAX, W_MAX))
    v = v_max * max(0.0, math.cos(head)) ** 2
    return float(v), w


def odom_to_map(x, y, yaw, start):
    """The odom origin is the robot's start pose, given in map coordinates."""
    x0, y0, t0 = start
    c, s = math.cos(t0), math.sin(t0)
    return x0 + c * x - s * y, y0 + s * x + c * y, wrap(yaw + t0)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
