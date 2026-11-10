#!/usr/bin/env python3
"""
AutoTrack AI - Karar dugumu (ROS 2 Foxy kabugu)
Sorumlu: Meryem Nur Kocak

Bu dosya sadece Jetson'da (ROS 2 kurulu yerde) calisir. Isi:
  1) Kanallari dinleyip mesajlari acmak ve DecisionCore'a vermek
  2) Saniyede 20 kez DecisionCore'a sorup cikan komutu /drive_raw'a yazmak
  3) Aracin modunu /autotrack/state'e yazmak (telemetri ve debug ekrani icin)

Dinledigi kanallar (bkz. docs/interfaces.md):
  /joy                    sensor_msgs/Joy                (aracin hazir joystick kanali)
  /lane_error             GECICI: geometry_msgs/Vector3  (Sevval)
                          x = lateral_error_m, y = heading_error_deg, z = line_count
  /autotrack/obstacle     GECICI: geometry_msgs/Vector3  (Sevval)
                          x = front_distance_m, y = valid (1/0), z = side_lane_free (1/0)
  /autotrack/detections   vision_msgs/Detection2DArray   (Meryem Betul)
Yayinladigi kanallar:
  /drive_raw              ackermann_msgs/AckermannDriveStamped  -> Esma'nin hiz sinirlayicisi
  /autotrack/state        std_msgs/String   (DRIVE, SLOW_DOWN, ...)
  /autotrack/reasons      std_msgs/String   (kararin sebepleri, "; " ile ayrilmis)

GECICI yazan iki mesaj turu Sevval'le kesinlesince sadece _lane_cb ve
_obstacle_cb degisecek; geri kalan kod ayni kalir.

Calistirma (Jetson'da, ROS ortami acikken, proje klasorunde):
  python3 src/decision/decision_node.py
  # tus numaralari icin:  --ros-args -p lb_button:=4 -p start_button:=7
"""

import os
import sys

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Vector3
from vision_msgs.msg import Detection2DArray
from ackermann_msgs.msg import AckermannDriveStamped
from std_msgs.msg import String

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "control"))   # Esma'nin PID'i

from pid_controller import PIDController            # noqa: E402  (Esma, src/control)
from state_machine import Detection                 # noqa: E402
from decision_core import DecisionCore              # noqa: E402


class DecisionNode(Node):
    def __init__(self):
        super().__init__("decision_node")

        # Joystick tus numaralari aracta kontrol edilecek (ros2 topic echo /joy).
        self.declare_parameter("lb_button", 4)
        self.declare_parameter("start_button", 7)
        self.declare_parameter("rate_hz", 20.0)
        self.declare_parameter("require_obstacle", True)

        self.lb_button = self.get_parameter("lb_button").value
        self.start_button = self.get_parameter("start_button").value
        rate = float(self.get_parameter("rate_hz").value)

        self.core = DecisionCore(
            pid=PIDController(),
            params={"REQUIRE_OBSTACLE": bool(self.get_parameter("require_obstacle").value)},
        )

        self.create_subscription(Joy, "/joy", self._joy_cb, 10)
        self.create_subscription(Vector3, "/lane_error", self._lane_cb, 10)
        self.create_subscription(Vector3, "/autotrack/obstacle", self._obstacle_cb, 10)
        self.create_subscription(Detection2DArray, "/autotrack/detections", self._det_cb, 10)

        self.drive_pub = self.create_publisher(AckermannDriveStamped, "/drive_raw", 10)
        self.state_pub = self.create_publisher(String, "/autotrack/state", 10)
        self.reason_pub = self.create_publisher(String, "/autotrack/reasons", 10)

        self.last_state = None
        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info("Karar dugumu basladi. 'Basla' tusu bekleniyor.")

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ---- mesajlari acma -----------------------------------------------------
    def _button(self, msg: Joy, i: int) -> bool:
        return 0 <= i < len(msg.buttons) and msg.buttons[i] == 1

    def _joy_cb(self, msg: Joy):
        self.core.on_joy(self._now(),
                         self._button(msg, self.lb_button),
                         self._button(msg, self.start_button))

    def _lane_cb(self, msg: Vector3):
        self.core.on_lane(self._now(), msg.x, msg.y, int(round(msg.z)))

    def _obstacle_cb(self, msg: Vector3):
        self.core.on_obstacle(self._now(), msg.x, msg.y > 0.5, msg.z > 0.5)

    def _det_cb(self, msg: Detection2DArray):
        dets = []
        for d in msg.detections:
            if not d.results:
                continue
            r = d.results[0]               # Foxy: results[0].id ve results[0].score
            dets.append(Detection(
                cls=str(r.id), score=float(r.score),
                cx=float(d.bbox.center.x), cy=float(d.bbox.center.y),
                w=float(d.bbox.size_x), h=float(d.bbox.size_y),
            ))
        self.core.on_detections(self._now(), dets)

    # ---- her adim -----------------------------------------------------------
    def _tick(self):
        cmd = self.core.step(self._now())

        self.state_pub.publish(String(data=cmd.state))
        self.reason_pub.publish(String(data="; ".join(cmd.reasons)))
        if cmd.state != self.last_state:
            self.get_logger().info("%s | %s" % (cmd.state, ", ".join(cmd.reasons)))
            self.last_state = cmd.state

        if not cmd.publish:
            return
        out = AckermannDriveStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.drive.speed = float(cmd.speed)
        out.drive.steering_angle = float(cmd.steering)
        self.drive_pub.publish(out)


def main():
    rclpy.init()
    node = DecisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Kapanirken son komut olarak "dur" gonder.
        stop = AckermannDriveStamped()
        node.drive_pub.publish(stop)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
