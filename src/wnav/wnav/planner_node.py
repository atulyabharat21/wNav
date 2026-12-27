"""/goal_pose (map) + odom -> /wnav/path using grid A*."""
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as SENSOR

from wnav import common as C
from wnav.planner import build_grid, load_map, path_length, plan


class Planner(Node):
    def __init__(self):
        super().__init__('planner')
        p = lambda n, d: self.declare_parameter(n, d).value
        self.cfg = load_map(p('map_file', ''))
        self.grid = build_grid(self.cfg)
        self.pos = None
        self.create_subscription(Odometry, p('odom_topic', '/odom'), self.on_odom, SENSOR)
        self.create_subscription(PoseStamped, '/goal_pose', self.on_goal, 1)
        self.pub = self.create_publisher(Path, '/wnav/path', 1)

    def on_odom(self, m):
        q = m.pose.pose
        self.pos = C.odom_to_map(q.position.x, q.position.y, C.yaw_of(q.orientation),
                                 self.cfg['start'])

    def on_goal(self, m):
        if self.pos is None:
            self.get_logger().error('no odometry yet')
            return
        if m.header.frame_id not in ('map', ''):
            self.get_logger().error('send goals in the map frame')
            return
        goal = (m.pose.position.x, m.pose.position.y)
        path = plan(self.grid, self.pos[:2], goal, self.cfg['resolution'])
        if path is None:
            self.get_logger().error('no path: goal/start is inside the inflated area')
            return
        out = Path()
        out.header.frame_id = 'map'
        out.header.stamp = self.get_clock().now().to_msg()
        for x, y in path:
            ps = PoseStamped()
            ps.header = out.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            out.poses.append(ps)
        self.pub.publish(out)
        self.get_logger().info(f'path {path_length(path):.2f} m')


def main():
    rclpy.init()
    node = Planner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
