#!/usr/bin/env python3
"""Run the three real nodes with no ROS installed: stub rclpy + 2-D robot.
Checks wiring, frame transforms and control logic (not DDS, TF or Gazebo)."""
import math
import os
import sys
import types
from collections import defaultdict

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)


class Box:                                   # attribute bag standing in for messages
    def __init__(self, *a, **k):
        self.__dict__.update(k)

    def __getattr__(self, n):
        v = [] if n in ('data', 'poses', 'ranges') else Box()
        self.__dict__[n] = v
        return v


CLOCK = [0.0]
SUBS, TIMERS, PARAMS = defaultdict(list), [], {}


class Node:
    def __init__(self, name):
        pass

    def declare_parameter(self, n, d):
        return Box(value=PARAMS.get(n, d))

    def create_subscription(self, t, topic, cb, qos):
        SUBS[topic].append(cb)

    def create_publisher(self, t, topic, qos):
        return Box(publish=lambda m: [cb(m) for cb in SUBS[topic]])

    def create_timer(self, period, cb):
        TIMERS.append([period, CLOCK[0], cb])

    def get_clock(self):
        return Box(now=lambda: Box(nanoseconds=CLOCK[0] * 1e9, to_msg=lambda: 0))

    def get_logger(self):
        return Box(info=lambda *a, **k: None, warn=lambda *a, **k: None,
                   error=lambda m, **k: print('ERROR', m))


def fake(name, **attrs):
    m = types.ModuleType(name)
    m.__dict__.update(attrs)
    sys.modules[name] = m


fake('rclpy')
fake('rclpy.node', Node=Node)
fake('rclpy.qos', qos_profile_sensor_data=1)
for pkg, names in (('geometry_msgs', 'PoseStamped Twist'), ('nav_msgs', 'Odometry Path'),
                   ('sensor_msgs', 'Image Imu LaserScan'), ('std_msgs', 'Float32MultiArray')):
    fake(pkg)
    fake(pkg + '.msg', **{n: type(n, (Box,), {}) for n in names.split()})

from wnav import common as C                          # noqa: E402
from wnav.bind_sensor import BindSensor               # noqa: E402
from wnav.env import WarehouseEnv                     # noqa: E402
from wnav.navigator_node import Navigator             # noqa: E402
from wnav.planner_node import Planner                 # noqa: E402

MAP = os.path.join(ROOT, 'config/warehouse.yaml')
LOG = '/tmp/loopback.csv'


def quat(yaw):
    return Box(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))


def trial(goal, mode, boxes):
    SUBS.clear()
    TIMERS.clear()
    CLOCK[0] = 0.0
    if os.path.exists(LOG):
        os.remove(LOG)
    PARAMS.update(map_file=MAP, mode=mode, model=os.path.join(ROOT, 'models/policy.npz'),
                  log_file=LOG)
    env = WarehouseEnv(MAP, randomize=False)
    env.reset(seed=0)
    cfg = env.cfg
    env._set_obstacles(cfg['surprise_boxes'] if boxes else [])
    BindSensor()
    Planner()
    Navigator()
    cmd = [0.0, 0.0]
    SUBS['/cmd_vel'].append(lambda m: cmd.__setitem__(slice(None), [m.linear.x, m.angular.z]))
    env.pose = np.array(cfg['start'], float)
    x0, y0, t0 = cfg['start']
    v = w = 0.0
    sent, clear, dt = False, 9.0, 0.01
    for k in range(9000):
        CLOCK[0] = k * dt
        if k % 10 == 0:
            x, y, yaw = env.pose
            dx, dy = x - x0, y - y0
            odom = Box(pose=Box(pose=Box(
                position=Box(x=dx * math.cos(t0) + dy * math.sin(t0),
                             y=-dx * math.sin(t0) + dy * math.cos(t0)),
                orientation=quat(yaw - t0))), twist=Box(twist=Box(linear=Box(x=v))))
            scan = Box(ranges=env._scan(), angle_min=-math.pi, angle_increment=2 * math.pi / 180)
            for topic, msg in (('/odom', odom), ('/scan', scan),
                               ('/imu', Box(angular_velocity=Box(z=w)))):
                for cb in SUBS[topic]:
                    cb(msg)
        for t in TIMERS:
            if CLOCK[0] + 1e-9 >= t[1] + t[0]:
                t[1] += t[0]
                t[2]()
        if k == 50 and not sent:
            sent = True
            msg = Box(header=Box(frame_id='map'),
                      pose=Box(position=Box(x=goal[0], y=goal[1])))
            for cb in SUBS['/goal_pose']:
                cb(msg)
        v += np.clip(cmd[0] - v, -1.0 * dt, 0.5 * dt)
        w += np.clip(cmd[1] - w, -4 * dt, 4 * dt)
        px, py, yaw = env.pose
        env.pose = np.array([px + v * math.cos(yaw) * dt, py + v * math.sin(yaw) * dt,
                             C.wrap(yaw + w * dt)])
        clear = min(clear, env._clearance())
        if os.path.exists(LOG):
            break
    result = open(LOG).read().split()[1] if os.path.exists(LOG) else 'no-result'
    print(f'{mode:8s} boxes={boxes!s:5s} goal={goal} -> {result}  min_clear={clear:.2f}')


if __name__ == '__main__':
    for boxes in (False, True):
        for mode in ('pursuit', 'policy'):
            for goal in ((7.0, 5.0), (3.1, 3.0), (4.9, 1.0), (7.2, 0.8)):
                trial(goal, mode, boxes)
