#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist

GOALS = [(7.2, 0.8), (4.9, 1.0), (7.0, 5.0)]
START = (1.0, 0.8)
REPEATS = 5

class BenchRunner(Node):
    def __init__(self):
        super().__init__('bench_runner')
        self.pub = self.create_publisher(PoseStamped, '/goal_pose', 1)
        self.sub = self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.last_nonzero = time.time()

    def on_cmd(self, msg):
        if abs(msg.linear.x) > 1e-3 or abs(msg.angular.z) > 1e-3:
            self.last_nonzero = time.time()

    def send_and_wait(self, x, y):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        self.pub.publish(msg)
        self.last_nonzero = time.time()
        time.sleep(2.0)  # allow planner & navigator to start
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            # navigator publishes (0, 0) on finish/timeout
            if time.time() - self.last_nonzero > 1.5:
                break
        time.sleep(1.0)

def main():
    rclpy.init()
    node = BenchRunner()
    time.sleep(1.0)
    for i in range(REPEATS):
        for gx, gy in GOALS:
            print(f'Run {i+1}/{REPEATS} -> Goal ({gx}, {gy})')
            node.send_and_wait(gx, gy)
            print(f'Returning to start {START}...')
            node.send_and_wait(*START)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
