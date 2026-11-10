#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from ackermann_msgs.msg import AckermannDriveStamped

class SpeedLimiterNode(Node):
    """
    AutoTrack AI - Otonom Hız Sınırlayıcı ROS 2 Düğümü (NFR-04)
    """
    def __init__(self):
        super().__init__('speed_limiter_node')
        
        self.declare_parameter('max_speed', 1.0)
        self.max_speed = self.get_parameter('max_speed').get_parameter_value().double_value

        # Ham otonom komutu dinle
        self.subscription = self.create_subscription(
            AckermannDriveStamped,
            '/drive_raw',
            self.drive_callback,
            10
        )
        # Kırpılmış komutu ackermann_mux'un otonom girişine (/drive) yayınla
        self.publisher = self.create_publisher(
            AckermannDriveStamped,
            '/drive',
            10
        )

        self.get_logger().info(f'Speed Limiter Node Başlatıldı. Maksimum Hız Sınırı: {self.max_speed} m/s')

    def drive_callback(self, msg: AckermannDriveStamped):
        limited_msg = AckermannDriveStamped()
        limited_msg.header = msg.header
        limited_msg.drive = msg.drive

        if msg.drive.speed > self.max_speed:
            limited_msg.drive.speed = self.max_speed
        elif msg.drive.speed < -self.max_speed:
            limited_msg.drive.speed = -self.max_speed

        self.publisher.publish(limited_msg)

def main(args=None):
    rclpy.init(args=args)
    node = SpeedLimiterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
