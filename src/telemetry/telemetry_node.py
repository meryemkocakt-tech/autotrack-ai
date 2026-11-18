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
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Vector3
from nav_msgs.msg import Odometry
from vision_msgs.msg import Detection2DArray
from ackermann_msgs.msg import AckermannDriveStamped

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "common"))
from telemetry_core import TelemetryLogger, RateMeter   # noqa: E402
from sensor_msgs.msg import Image                       # noqa: E402
from autotrack_config import load_config     # noqa: E402


class TelemetryNode(Node):
    def __init__(self):
        super().__init__("telemetry_node")
        cfg = load_config()                      # configs/autotrack.yaml (NFR-06)
        tp = cfg["topics"]
        log_dir = os.path.expanduser(cfg["telemetry"].get("log_dir", "~/autotrack_logs"))
        name = time.strftime("run_%Y-%m-%d_%H%M%S.csv")
        self.log = TelemetryLogger(os.path.join(log_dir, name))
        self.lb = int(cfg["joystick"].get("lb_button", 4))

        self.create_subscription(String, tp["state"],
                                 lambda m: self.log.set(state=m.data), 10)
        self.create_subscription(String, tp["reasons"],
                                 lambda m: self.log.set(reasons=m.data), 10)
        self.create_subscription(AckermannDriveStamped, tp["drive_raw"],
                                 lambda m: self.log.set(speed_cmd=m.drive.speed,
                                                        steering_cmd=m.drive.steering_angle), 10)
        self.create_subscription(AckermannDriveStamped, tp["drive"],
                                 lambda m: self.log.set(speed_out=m.drive.speed), 10)
        # FPS olcerler (FR-26)
        self.rates = {"camera": RateMeter(), "lane": RateMeter(), "detections": RateMeter()}
        # Sensor QoS (BEST_EFFORT): buyuk kamera karesini RELIABLE dinlemek Foxy'de akisi
        # takiyor (12 Kasim). lane_node ve detector_node ile ayni ayar.
        self.create_subscription(Image, tp["camera"],
                                 lambda m: self.rates["camera"].tick(self._now()),
                                 qos_profile_sensor_data)
        self.create_subscription(Vector3, tp["lane_error"], self._lane_cb, 10)
        self.create_subscription(Vector3, tp["obstacle"],
                                 lambda m: self.log.set(obstacle_m=m.x,
                                                        obstacle_valid=m.y > 0.5), 10)
        self.create_subscription(Detection2DArray, tp["detections"], self._det_cb, 10)
        self.create_subscription(Joy, tp["joy"], self._joy_cb, 10)
        # Odometri de sensor QoS ile: 16 Kasim'da odom_speed_mps sutunu tamamen bostu.
        # Yayinci BEST_EFFORT ise RELIABLE dinleyici hic mesaj alamaz; sensor QoS ikisiyle de calisir.
        self.odom_seen = False
        self.cfg_odom = tp["odom"]
        self.start_t = self._now()
        self.create_subscription(Odometry, tp["odom"], self._odom_cb, qos_profile_sensor_data)

        rate = float(cfg["telemetry"].get("rate_hz", 10.0))
        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info("Telemetri kaydediliyor: %s" % self.log.path)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _odom_cb(self, m: Odometry):
        if not self.odom_seen:
            self.odom_seen = True
            self.get_logger().info("Odometri geliyor: %s" % self.cfg_odom)
        self.log.set(odom_speed_mps=m.twist.twist.linear.x)

    def _lane_cb(self, m: Vector3):
        self.rates["lane"].tick(self._now())
        self.log.set(lateral_error_m=m.x, heading_error_rad=m.y, line_count=int(round(m.z)))

    def _det_cb(self, msg: Detection2DArray):
        now = self._now()
        self.rates["detections"].tick(now)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp > 0:                               # taniyici kameranin zamanini koyuyor
            self.log.set(detection_latency_ms=(now - stamp) * 1000.0)
        parts = []
        for d in msg.detections:
            if d.results:
                parts.append("%s:%.2f" % (d.results[0].id, d.results[0].score))
        self.log.set(detections=" ".join(parts))

    def _joy_cb(self, msg: Joy):
        pressed = 0 <= self.lb < len(msg.buttons) and msg.buttons[self.lb] == 1
        self.log.set(manual=pressed)

    def _tick(self):
        now = self._now()
        if not self.odom_seen and now - self.start_t > 10.0 and not getattr(self, "odom_warned", False):
            self.odom_warned = True
            self.get_logger().warn("10 sn'dir odometri yok (%s): arac hizi kaydedilmiyor. "
                                   "Kontrol: ros2 topic list | grep odom" % self.cfg_odom)
        self.log.set(camera_fps=self.rates["camera"].rate(now),
                     lane_fps=self.rates["lane"].rate(now),
                     detections_fps=self.rates["detections"].rate(now))
        self.log.write(now)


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
