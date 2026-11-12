#!/usr/bin/env python3
import math
import os
import sys

import rclpy
from rclpy.node import Node
from ackermann_msgs.msg import AckermannDriveStamped

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'common'))
from autotrack_config import load_config  # noqa: E402  (configs/autotrack.yaml, NFR-06)

class SpeedLimiterNode(Node):
    """
    AutoTrack AI - Otonom Hız Sınırlayıcı ROS 2 Düğümü (NFR-04)
    """
    def __init__(self):
        super().__init__('speed_limiter_node')

        # Kanal adlari ve varsayilan hiz siniri ayar dosyasindan (NFR-06)
        cfg = load_config()
        topics = cfg['topics']
        default_max = float(cfg['speed_limiter'].get('max_speed', 0.6))

        self.declare_parameter('max_speed', default_max)
        self.max_speed = self.get_parameter('max_speed').get_parameter_value().double_value

        # Ham otonom komutu dinle
        self.subscription = self.create_subscription(
            AckermannDriveStamped,
            topics['drive_raw'],
            self.drive_callback,
            10
        )
        # Kırpılmış komutu ackermann_mux'un otonom girişine (/drive) yayınla
        self.publisher = self.create_publisher(
            AckermannDriveStamped,
            topics['drive'],
            10
        )

        self.get_logger().info(f'Speed Limiter Node Başlatıldı. Maksimum Hız Sınırı: {self.max_speed} m/s')

    def drive_callback(self, msg: AckermannDriveStamped):
        limited_msg = AckermannDriveStamped()
        limited_msg.header = msg.header
        limited_msg.drive = msg.drive

        # Gecersiz deger (NaN/inf) gelirse guvenli tarafta kal
        if not math.isfinite(msg.drive.speed):
            self.get_logger().warn('Gecersiz hiz (NaN/inf) geldi, 0 yapildi')
            limited_msg.drive.speed = 0.0
        if not math.isfinite(msg.drive.steering_angle):
            limited_msg.drive.steering_angle = 0.0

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
