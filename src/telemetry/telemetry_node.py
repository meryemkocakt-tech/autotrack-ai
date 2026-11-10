#!/usr/bin/env python3
"""
AutoTrack AI - Telemetri dugumu (ROS 2 Foxy kabugu, FR-26)
Sorumlu: Meryem Nur Kocak

Sadece Jetson'da calisir. Kanallari dinler, saniyede 10 kez CSV'ye bir satir yazar.
Dosya: ~/autotrack_logs/run_YYYY-MM-DD_HHMMSS.csv  (klasor: log_dir parametresi)

Not: Bu dosya ros2 bag kaydinin yerine gecmez. ros2 bag her seyi (kamera dahil)
ham olarak saklar; bu dosya ise kucuk, okunabilir bir "ne oldu, neden oldu" ozetidir.
Kamera goruntusu kaydetmedigi icin diske yetisememe sorunu yasamaz.

Calistirma:
  python3 src/telemetry/telemetry_node.py
Sonra ozet:
  python3 src/telemetry/telemetry_summary.py ~/autotrack_logs/<dosya>.csv
"""

import os
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Vector3
from nav_msgs.msg import Odometry
from vision_msgs.msg import Detection2DArray
from ackermann_msgs.msg import AckermannDriveStamped

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from telemetry_core import TelemetryLogger   # noqa: E402


class TelemetryNode(Node):
    def __init__(self):
        super().__init__("telemetry_node")
        self.declare_parameter("log_dir", os.path.expanduser("~/autotrack_logs"))
        self.declare_parameter("rate_hz", 10.0)
        self.declare_parameter("lb_button", 4)

        log_dir = self.get_parameter("log_dir").value
        name = time.strftime("run_%Y-%m-%d_%H%M%S.csv")
        self.log = TelemetryLogger(os.path.join(log_dir, name))
        self.lb = self.get_parameter("lb_button").value

        self.create_subscription(String, "/autotrack/state",
                                 lambda m: self.log.set(state=m.data), 10)
        self.create_subscription(String, "/autotrack/reasons",
                                 lambda m: self.log.set(reasons=m.data), 10)
        self.create_subscription(AckermannDriveStamped, "/drive_raw",
                                 lambda m: self.log.set(speed_cmd=m.drive.speed,
                                                        steering_cmd=m.drive.steering_angle), 10)
        self.create_subscription(AckermannDriveStamped, "/drive",
                                 lambda m: self.log.set(speed_out=m.drive.speed), 10)
        self.create_subscription(Vector3, "/lane_error",
                                 lambda m: self.log.set(lateral_error_m=m.x,
                                                        line_count=int(round(m.z))), 10)
        self.create_subscription(Vector3, "/autotrack/obstacle",
                                 lambda m: self.log.set(obstacle_m=m.x,
                                                        obstacle_valid=m.y > 0.5), 10)
        self.create_subscription(Detection2DArray, "/autotrack/detections", self._det_cb, 10)
        self.create_subscription(Joy, "/joy", self._joy_cb, 10)
        self.create_subscription(Odometry, "/odom",
                                 lambda m: self.log.set(odom_speed_mps=m.twist.twist.linear.x), 10)

        rate = float(self.get_parameter("rate_hz").value)
        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info("Telemetri kaydediliyor: %s" % self.log.path)

    def _det_cb(self, msg: Detection2DArray):
        parts = []
        for d in msg.detections:
            if d.results:
                parts.append("%s:%.2f" % (d.results[0].id, d.results[0].score))
        self.log.set(detections=" ".join(parts))

    def _joy_cb(self, msg: Joy):
        pressed = 0 <= self.lb < len(msg.buttons) and msg.buttons[self.lb] == 1
        self.log.set(manual=pressed)

    def _tick(self):
        self.log.write(self.get_clock().now().nanoseconds * 1e-9)


def main():
    rclpy.init()
    node = TelemetryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.log.close()
        node.get_logger().info("Telemetri dosyasi kapandi: %s" % node.log.path)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
