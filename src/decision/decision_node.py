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
                          x = lateral_error_m, y = heading_error_rad, z = line_count
  /autotrack/obstacle     GECICI: geometry_msgs/Vector3  (Sevval)
                          x = front_distance_m, y = valid (1/0), z = side_lane_free (1/0)
  /autotrack/detections   vision_msgs/Detection2DArray   (Meryem Betul)
  /autotrack/intersection std_msgs/Bool                  (Sevval, FR-18: kavsaga gelindi mi)
Yayinladigi kanallar:
  /drive_raw              ackermann_msgs/AckermannDriveStamped  -> Esma'nin hiz sinirlayicisi
  /autotrack/state        std_msgs/String   (DRIVE, SLOW_DOWN, ...)
  /autotrack/reasons      std_msgs/String   (kararin sebepleri, "; " ile ayrilmis)
  /autotrack/det_notes    std_msgs/String   (her tespite ne yapildi, JSON liste)

GECICI yazan iki mesaj turu Sevval'le kesinlesince sadece _lane_cb ve
_obstacle_cb degisecek; geri kalan kod ayni kalir.

Calistirma (Jetson'da, ROS ortami acikken, proje klasorunde):
  python3 src/decision/decision_node.py
Ayarlar (hizlar, esikler, PID sayilari, tus numaralari, kanal adlari):
  configs/autotrack.yaml

PID sayilarini arac calisirken degistirmek (Esma, test surusleri icin):
  ros2 param set /decision_node Kp 1.2
  ros2 param set /decision_node Kd 0.3
  ros2 param get /decision_node Kp
  ros2 param set /decision_node heading_gain 0.2   (aci hatasinin katkisi, 0 = kapali)
  Baslangic degerleri yine configs/autotrack.yaml'dan gelir. Iyi sayilari
  bulunca yaml'a yazin; ros2 param set ile verilen deger yeniden baslatinca kaybolur.
"""

import json
import math
import os
import sys

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Vector3
from vision_msgs.msg import Detection2DArray
from ackermann_msgs.msg import AckermannDriveStamped
from std_msgs.msg import String, Bool, UInt8
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.msg import SetParametersResult

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "control"))   # Esma'nin PID'i
sys.path.insert(0, os.path.join(HERE, "..", "common"))    # ayar dosyasi okuyucu

from pid_controller import PIDController            # noqa: E402  (Esma, src/control)
from state_machine import Detection, DecisionFSM    # noqa: E402
from decision_core import DecisionCore              # noqa: E402
from bozuk_yol_gecisi import BozukYolGecisi         # noqa: E402
from autotrack_config import load_config            # noqa: E402

RATE_HZ = 20.0
PID_PARAMS = ("Kp", "Ki", "Kd")


class DecisionNode(Node):
    def __init__(self):
        super().__init__("decision_node")

        # Butun sayilar configs/autotrack.yaml'dan (NFR-06)
        cfg = load_config()
        topics = cfg["topics"]
        self.lb_button = int(cfg["joystick"].get("lb_button", 4))
        self.start_button = int(cfg["joystick"].get("start_button", 9))
        self.rb_button = int(cfg["joystick"].get("rb_button", 5))

        self.core = DecisionCore(
            pid=PIDController(**cfg["pid"]),
            fsm=DecisionFSM(cfg["decision"]),
            params=dict(cfg["decision_core"],
                        DS_KOPUNCA_DEVAM=bool(cfg["driver_station"].get("kopunca_devam", False))),
            lane_offset=cfg.get("lane_offset") or {},
            bozuk_yol=BozukYolGecisi(cfg["bozuk_yol_gecisi"], cfg["lane_offset"]),
        )
        if self.core.bozuk_yol.p["enabled"]:
            self.get_logger().info("Bozuk yol gecisi ACIK (donus %.1f m sonra)"
                                   % self.core.bozuk_yol.p["donus_mesafe_m"])

        # PID sayilari ROS parametresi: arac durmadan ros2 param set ile ayarlanir
        for name in PID_PARAMS:
            self.declare_parameter(name, float(getattr(self.core.pid, name)))
        self.declare_parameter("heading_gain", float(self.core.p.get("HEADING_GAIN", 0.0)))
        self.add_on_set_parameters_callback(self._on_pid_params)

        self.create_subscription(Joy, topics["joy"], self._joy_cb, 10)
        self.create_subscription(Vector3, topics["lane_error"], self._lane_cb, 10)
        self.create_subscription(Vector3, topics["obstacle"], self._obstacle_cb, 10)
        self.create_subscription(Detection2DArray, topics["detections"], self._det_cb, 10)
        self.create_subscription(Bool, topics["intersection"],
                                 lambda m: self.core.on_intersection(self._now(), m.data), 10)
        # Bozuk yol ve sagdaki 3. serit: Esma'nin lane_node'u (26 Kasim); Sevval'in gecisi de kullanir
        self.create_subscription(Bool, topics.get("road_damage", "/autotrack/road_damage"),
                                 lambda m: self.core.on_road_damage(self._now(), m.data), 10)
        self.create_subscription(Bool, topics.get("right_lane", "/autotrack/right_lane"),
                                 lambda m: self.core.on_right_lane(self._now(), m.data), 10)
        # Driver Station (laptop): 0 bagli degil, 1 Disable, 2 Enable, 3 Teleop
        self.create_subscription(UInt8, topics.get("ds_control", "/autotrack/ds_control"),
                                 lambda m: self.core.on_ds(self._now(), m.data), 10)
        # Olculen hiz: arac durmusken PID integrali biriktirmesin (19 Kasim)
        self.create_subscription(Odometry, topics["odom"],
                                 lambda m: self.core.on_odom(self._now(), m.twist.twist.linear.x),
                                 qos_profile_sensor_data)

        # ZED gorsel odometri: bozuk yol gecisi konumunu olcer (3 Aralik)
        self.create_subscription(Odometry, topics.get("zed_odom", "/zed2/zed_node/odom"),
                                 self._zed_cb, qos_profile_sensor_data)

        self.drive_pub = self.create_publisher(AckermannDriveStamped, topics["drive_raw"], 10)
        self.state_pub = self.create_publisher(String, topics["state"], 10)
        self.reason_pub = self.create_publisher(String, topics["reasons"], 10)
        # Her tespite karar motorunun ne yaptigi (JSON), Driver Station gosterir (24 Kasim)
        self.notes_pub = self.create_publisher(String, topics.get("det_notes", "/autotrack/det_notes"), 10)
        rate = RATE_HZ

        self.last_state = None
        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info("Karar dugumu basladi. 'Basla' tusu bekleniyor.")

    def _on_pid_params(self, params):
        """ros2 param set ile gelen Kp/Ki/Kd ve heading_gain'i kontrol edip uygular."""
        new = {}
        for p in params:
            if p.name not in PID_PARAMS + ("heading_gain",):
                continue
            try:
                value = float(p.value)
            except (TypeError, ValueError):
                return SetParametersResult(successful=False, reason="%s sayi olmali" % p.name)
            if not math.isfinite(value) or value < 0.0:
                return SetParametersResult(successful=False,
                                           reason="%s 0 veya pozitif olmali" % p.name)
            new[p.name] = value
        if "heading_gain" in new:
            self.core.p["HEADING_GAIN"] = new.pop("heading_gain")
            self.core.pid.reset()
            self.get_logger().info("heading_gain = %.3f" % self.core.p["HEADING_GAIN"])
        if new:
            for name, value in new.items():
                setattr(self.core.pid, name, value)
            # Eski integral/turev yeni sayilarla ani direksiyon sicramasi yapmasin
            self.core.pid.reset()
            self.get_logger().info("PID guncellendi: Kp=%.3f Ki=%.3f Kd=%.3f" % (
                self.core.pid.Kp, self.core.pid.Ki, self.core.pid.Kd))
        return SetParametersResult(successful=True)

    def _zed_cb(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.core.on_pose(self._now(), p.x, p.y, yaw)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ---- mesajlari acma -----------------------------------------------------
    def _button(self, msg: Joy, i: int) -> bool:
        return 0 <= i < len(msg.buttons) and msg.buttons[i] == 1

    def _joy_cb(self, msg: Joy):
        self.core.on_joy(self._now(),
                         self._button(msg, self.lb_button),
                         self._button(msg, self.start_button),
                         self._button(msg, self.rb_button))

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
        self.notes_pub.publish(String(data=json.dumps(self.core.fsm.det_notes)))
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
