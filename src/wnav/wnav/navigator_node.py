"""Follow /wnav/path with the RL policy (or a pursuit baseline) and log the score."""
import csv
import os

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as SENSOR
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray

from wnav import common as C
from wnav.planner import load_map, path_length
from wnav.policy import NumpyPolicy


class Navigator(Node):
    def __init__(self):
        super().__init__('navigator')
        p = lambda n, d: self.declare_parameter(n, d).value
        self.cfg = load_map(p('map_file', ''))
        self.mode = p('mode', 'policy')
        self.policy = NumpyPolicy(p('model', '')) if self.mode == 'policy' else None
        self.v_max = p('v_max', C.V_MAX)
        self.x_off, self.yaw_off = p('lidar_x', 0.15), p('lidar_yaw', 0.0)
        self.log_file = os.path.expanduser(p('log_file', '~/wnav_runs.csv'))
        self.pos = self.state = self.path = None
        self.points = np.empty((0, 2))
        self.stamp = {}
        self.cmd = (0.0, 0.0)
        self.tick_n = 0
        self.create_subscription(Odometry, p('odom_topic', '/odom'), self.on_odom, SENSOR)
        self.create_subscription(LaserScan, p('scan_topic', '/scan'), self.on_scan, SENSOR)
        self.create_subscription(Float32MultiArray, '/wnav/state', self.on_state, 1)
        self.create_subscription(Path, '/wnav/path', self.on_path, 1)
        self.pub = self.create_publisher(Twist, p('cmd_topic', '/cmd_vel'), 1)
        # 20 Hz output (the QBot driver drops commands quickly), 10 Hz decisions
        self.create_timer(C.DT / 2, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, m):
        q = m.pose.pose
        self.pos = C.odom_to_map(q.position.x, q.position.y, C.yaw_of(q.orientation),
                                 self.cfg['start'])
        self.stamp['odom'] = self.now()

    def on_scan(self, m):
        self.points = C.scan_points(m.ranges, m.angle_min, m.angle_increment,
                                    self.x_off, self.yaw_off)
        self.stamp['scan'] = self.now()

    def on_state(self, m):
        self.state = np.array(m.data)
        self.stamp['state'] = self.now()

    def on_path(self, m):
        self.path = np.array([(s.pose.position.x, s.pose.position.y) for s in m.poses])
        self.carrot = C.Carrot(self.path)
        self.t0, self.travelled, self.last, self.min_range = self.now(), 0.0, None, 9.0
        self.timeout = path_length(self.path) / 0.2 + 15.0

    def send(self, v, w):
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.pub.publish(t)

    def finish(self, result):
        row = [result, self.mode, round(self.now() - self.t0, 1),
               round(path_length(self.path), 2), round(self.travelled, 2),
               round(self.min_range, 2)]
        new = not os.path.exists(self.log_file)
        with open(self.log_file, 'a', newline='') as f:
            w = csv.writer(f)
            if new:
                w.writerow(['result', 'mode', 'time_s', 'planned_m', 'driven_m', 'min_range_m'])
            w.writerow(row)
        self.get_logger().info(f'run finished: {row}')
        self.path, self.cmd = None, (0.0, 0.0)
        self.send(0, 0)

    def tick(self):
        if self.path is None:
            return
        if any(self.now() - self.stamp.get(k, -1e9) > 0.5 for k in ('odom', 'scan', 'state')):
            self.cmd = (0.0, 0.0)
            self.send(0, 0)
            self.get_logger().warn('stale sensor data: stopped', throttle_duration_sec=2.0)
            return
        self.tick_n += 1
        if self.tick_n % 2:
            self.send(*self.cmd)
            return
        x, y, yaw = self.pos
        if self.last is not None:
            self.travelled += float(np.hypot(x - self.last[0], y - self.last[1]))
        self.last = (x, y)
        if len(self.points):
            self.min_range = min(self.min_range, float(np.hypot(*self.points.T).min()))
        goal = self.path[-1]
        if np.hypot(goal[0] - x, goal[1] - y) < C.GOAL_TOL:
            return self.finish('success')
        if self.now() - self.t0 > self.timeout:
            return self.finish('timeout')
        target = self.carrot.target(x, y)
        if self.policy:
            v_s, w_s = self.state[C.N_SECTORS], self.state[C.N_SECTORS + 1]
            obs = C.make_obs(self.state[:C.N_SECTORS], self.pos, target, goal, v_s, w_s)
            v, w = C.action_to_cmd(self.policy(obs))
        else:
            v, w = C.pursuit(self.pos, target)
        v, w = C.safety_filter(self.points, min(v, self.v_max), w)
        self.cmd = (v, w)
        self.send(v, w)


def main():
    rclpy.init()
    node = Navigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.send(0, 0)
