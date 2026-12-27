"""bindSensor: lidar + odom + IMU (+ camera health) -> /wnav/state at 10 Hz."""
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as SENSOR
from sensor_msgs.msg import Image, Imu, LaserScan
from std_msgs.msg import Float32MultiArray

from wnav import common as C


class BindSensor(Node):
    def __init__(self):
        super().__init__('bind_sensor')
        p = lambda n, d: self.declare_parameter(n, d).value
        self.x_off = p('lidar_x', 0.15)
        self.yaw_off = p('lidar_yaw', 0.0)
        self.data, self.stamp = {}, {}
        self.create_subscription(LaserScan, p('scan_topic', '/scan'), self.on_scan, SENSOR)
        self.create_subscription(Odometry, p('odom_topic', '/odom'),
                                 lambda m: self.put('v', m.twist.twist.linear.x), SENSOR)
        self.create_subscription(Imu, p('imu_topic', '/imu'),
                                 lambda m: self.put('w', m.angular_velocity.z), SENSOR)
        self.create_subscription(Image, p('image_topic', '/camera/image_raw'),
                                 lambda m: self.put('cam', 1.0), SENSOR)
        self.pub = self.create_publisher(Float32MultiArray, '/wnav/state', 1)
        self.create_timer(C.DT, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def put(self, key, value):
        self.data[key], self.stamp[key] = value, self.now()

    def on_scan(self, m):
        pts = C.scan_points(m.ranges, m.angle_min, m.angle_increment, self.x_off, self.yaw_off)
        self.put('sec', C.sectors(pts))

    def tick(self):
        stale = [k for k in ('sec', 'v', 'w') if self.now() - self.stamp.get(k, -1e9) > 0.5]
        if stale:
            self.get_logger().warn(f'waiting for {stale}', throttle_duration_sec=2.0)
            return                      # publish nothing: navigator will stop
        if 'cam' not in self.data:
            self.get_logger().warn('no camera (not needed to drive)', once=True)
        msg = Float32MultiArray()
        msg.data = [float(v) for v in self.data['sec']] + [float(self.data['v']), float(self.data['w'])]
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = BindSensor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
