import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped


class ObstacleStop(Node):
    def __init__(self):
        super().__init__('obstacle_stop')
        # Tunable parameters
        self.declare_parameter('stop_distance', 0.35)   # m
        self.declare_parameter('speed', 0.08)           # m/s
        self.declare_parameter('front_angle', 15.0)     # deg each side

        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan,
                                 qos_profile_sensor_data)
        self.get_logger().info('Obstacle stop node started')

    def front_distance(self, scan):
        half = self.get_parameter('front_angle').value
        best = float('inf')
        for i, r in enumerate(scan.ranges):
            a = math.degrees(scan.angle_min + i * scan.angle_increment) % 360
            if (a <= half or a >= 360 - half) and scan.range_min < r < scan.range_max:
                best = min(best, r)
        return best

    def on_scan(self, scan):
        stop_d = self.get_parameter('stop_distance').value
        speed = self.get_parameter('speed').value

        d = self.front_distance(scan)
        go = d > stop_d

        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = speed if go else 0.0
        self.pub.publish(msg)

        self.get_logger().info(f'front: {d:.2f} m -> {"GO" if go else "STOP"}')

    def stop(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(msg)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = ObstacleStop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.stop()
        node.get_logger().info('Ctrl+C: robot stopped')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()