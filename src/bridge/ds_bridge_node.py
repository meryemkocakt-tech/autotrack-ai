#!/usr/bin/env python3
"""
AutoTrack AI - Driver Station koprusu (WP7)
Sorumlu: Meryem Nur Kocak

Jetson'da calisir. Aracin kanallarini dinler, laptoptaki Driver Station uygulamasina
HTTP ile gonderir (kamera, durum, batarya) ve uygulamadan gelen Enable/Disable'i
karar dugumune /autotrack/ds_control (UInt8) olarak iletir. Mantik ds_bridge_core.py'de.

Calistirma (Jetson'da, proje klasorunde, source'lar yapilmisken):
    python3 src/bridge/ds_bridge_node.py
Arac olmadan laptopta deneme (ROS gerekmez, sahte veri):
    python3 src/bridge/ds_bridge_node.py --demo
Sonra uygulamada adres: Jetson icin 192.168.137.48, demo icin 127.0.0.1 (port 5805).
"""

import json
import argparse
import math
import os
import random
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "common"))

from ds_bridge_core import Hub, serve, DS_ENABLED, DS_DISABLED, DS_TELEOP   # noqa: E402
from autotrack_config import load_config                                    # noqa: E402

try:
    import cv2
    import numpy as np
except ImportError:          # demo modu kamerasiz da calisir
    cv2 = None
    np = None


def encode_jpeg(bgr, width, quality):
    h, w = bgr.shape[:2]
    if width and w > width:
        bgr = cv2.resize(bgr, (width, int(h * width / w)), interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, int(quality)])
    return (buf.tobytes(), bgr.shape[1], bgr.shape[0]) if ok else (None, 0, 0)


# ---------------------------------------------------------------------------
# Gercek arac: ROS dugumu
# ---------------------------------------------------------------------------
def run_ros(cfg, hub):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, Joy, LaserScan
    from geometry_msgs.msg import Vector3
    from std_msgs.msg import String, UInt8
    from vision_msgs.msg import Detection2DArray
    from ackermann_msgs.msg import AckermannDriveStamped
    from nav_msgs.msg import Odometry
    from perception_helpers import image_to_bgr

    tp = cfg["topics"]
    ds = cfg["driver_station"]
    lb_i = int(cfg["joystick"].get("lb_button", 4))
    start_i = int(cfg["joystick"].get("start_button", 9))
    rb_i = int(cfg["joystick"].get("rb_button", 5))
    cam_period = 1.0 / float(ds.get("camera_fps", 15))
    cam_width = int(ds.get("camera_width", 896))
    cam_quality = int(ds.get("camera_quality", 60))

    class BridgeNode(Node):
        def __init__(self):
            super().__init__("ds_bridge")
            self.last_cam = 0.0
            sd = qos_profile_sensor_data
            self.create_subscription(Image, tp["camera"], self._camera, sd)
            self.create_subscription(LaserScan, tp["lidar"], lambda m: hub.update("lidar"), sd)
            self.create_subscription(Joy, tp["joy"], self._joy, 10)
            self.create_subscription(Vector3, tp["lane_error"], lambda m: hub.update(
                "lane", lateral=m.x, heading=m.y, lines=int(round(m.z))), 10)
            self.create_subscription(Vector3, tp["obstacle"], lambda m: hub.update(
                "obstacle", obstacle_m=m.x, obstacle_valid=m.y > 0.5, side_free=m.z > 0.5), 10)
            self.create_subscription(Detection2DArray, tp["detections"], self._dets, 10)
            self.create_subscription(String, tp.get("det_notes", "/autotrack/det_notes"),
                                     self._notes, 10)
            self.create_subscription(String, tp["state"], lambda m: hub.update("state", state=m.data), 10)
            self.create_subscription(String, tp["reasons"], lambda m: hub.update(
                "reasons", reasons=[r for r in m.data.split("; ") if r]), 10)
            self.create_subscription(AckermannDriveStamped, tp["drive_raw"], lambda m: hub.update(
                "drive_raw", speed_cmd=m.drive.speed, steering_cmd=m.drive.steering_angle), 10)
            self.create_subscription(AckermannDriveStamped, tp["drive"], lambda m: hub.update(
                "drive", speed_out=m.drive.speed), 10)
            self.create_subscription(Odometry, tp["odom"], lambda m: hub.update(
                "odom", odom_speed=m.twist.twist.linear.x), sd)
            self._battery()
            self.ds_pub = self.create_publisher(UInt8, tp.get("ds_control", "/autotrack/ds_control"), 10)
            self.create_timer(0.05, lambda: self.ds_pub.publish(UInt8(data=hub.control.value())))

        def _battery(self):
            # VESC durum mesaji (vesc_msgs) kuruluysa 3S voltajini dinle
            try:
                from vesc_msgs.msg import VescStateStamped
            except ImportError:
                self.get_logger().warn("vesc_msgs yok: batarya gosterilmeyecek")
                return
            self.create_subscription(VescStateStamped, ds.get("battery_topic", "/sensors/core"),
                                     lambda m: hub.update("battery", battery_v=m.state.voltage_input), 10)

        def _joy(self, m):
            b = m.buttons
            hub.update("joy", joy_lb=lb_i < len(b) and b[lb_i] == 1,
                       joy_start=start_i < len(b) and b[start_i] == 1,
                       joy_rb=rb_i < len(b) and b[rb_i] == 1)

        def _dets(self, m):
            out = []
            for d in m.detections:
                if d.results:
                    r = d.results[0]
                    out.append({"cls": str(r.id), "score": round(float(r.score), 2),
                                "cx": d.bbox.center.x, "cy": d.bbox.center.y,
                                "w": d.bbox.size_x, "h": d.bbox.size_y})
            hub.update("detections", detections=out)

        def _notes(self, m):
            try:
                notes = json.loads(m.data)
            except ValueError:
                return
            hub.update("det_notes", det_notes=notes if isinstance(notes, list) else [])

        def _camera(self, m):
            hub.update("camera", src_w=m.width, src_h=m.height)
            now = time.monotonic()
            if now - self.last_cam < cam_period or cv2 is None:
                return
            self.last_cam = now
            try:
                img = image_to_bgr(m.height, m.width, m.encoding, m.data)
                jpeg, w, h = encode_jpeg(img, cam_width, cam_quality)
                if jpeg:
                    hub.frames.put(jpeg, w, h)
            except Exception as e:     # tek bozuk kare kopruyu dusurmesin
                self.get_logger().warn("Kamera karesi cevrilemedi: %r" % (e,))

    rclpy.init()
    node = BridgeNode()
    node.get_logger().info("Driver Station koprusu: http://0.0.0.0:%d" % int(ds.get("port", 5805)))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Kapanirken "uygulama bagli degil" gonder: Enable'daysa karar dugumu durur
        node.ds_pub.publish(UInt8(data=0))
        node.destroy_node()
        rclpy.shutdown()


# ---------------------------------------------------------------------------
# Demo: arac olmadan sahte veri (uygulamayi gelistirmek ve gostermek icin)
# ---------------------------------------------------------------------------
def demo_frame(t, lateral, dets, w=896, h=512):
    img = np.full((h, w, 3), (58, 62, 66), np.uint8)
    noise = np.random.randint(0, 12, (h // 4, w // 4, 1), np.uint8)
    img += cv2.resize(noise, (w, h))[:, :, None]
    horizon = int(h * 0.42)
    cv2.rectangle(img, (0, 0), (w, horizon), (92, 84, 74), -1)
    bend = 140 * math.sin(t * 0.25)
    for side in (-1, 1):
        pts = []
        for i in range(30):
            y = horizon + (h - horizon) * i / 29
            k = (y - horizon) / (h - horizon)
            x = w / 2 + side * (40 + 360 * k) + bend * (1 - k) ** 2 - lateral * 900 * k
            pts.append((int(x), int(y)))
        cv2.polylines(img, [np.array(pts)], False, (235, 235, 235), 7, cv2.LINE_AA)
    for d in dets:
        y1 = int(d["cy"] - d["h"] / 2)
        color = (40, 40, 220) if "stop" in d["cls"] or "red" in d["cls"] else (40, 200, 230)
        cv2.circle(img, (int(d["cx"]), int(d["cy"])), int(d["h"] / 2), color, -1, cv2.LINE_AA)
        cv2.circle(img, (int(d["cx"]), int(d["cy"])), int(d["h"] / 2), (250, 250, 250), 3, cv2.LINE_AA)
        cv2.line(img, (int(d["cx"]), y1 + int(d["h"])), (int(d["cx"]), horizon + 40), (30, 30, 30), 4)
    cv2.putText(img, "DEMO  %s" % time.strftime("%H:%M:%S"), (16, h - 18),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 1, cv2.LINE_AA)
    return img


def run_demo(cfg, hub, port):
    ds = cfg["driver_station"]
    quality = int(ds.get("camera_quality", 60))
    print("DEMO: sahte arac verisi. Uygulamada adres 127.0.0.1, port %d" % port)
    if cv2 is None:
        print("opencv/numpy yok: demo kamerasiz calisacak (pip install opencv-python numpy)")
    t0 = time.monotonic()
    battery = 12.35
    lateral = 0.0
    last_frame = 0.0
    while True:
        t = time.monotonic() - t0
        v = hub.control.value()
        lb = 40 < (t % 90) < 44          # ara sira biri LB'ye basiyor
        sign_on = 20 < (t % 60) < 26
        obstacle = 1.4 - 0.9 * max(0.0, math.sin(t * 0.15)) if (t % 75) > 50 else 10.0
        dets = []
        if sign_on:
            k = ((t % 60) - 20) / 6.0
            dets.append({"cls": "sign_stop", "score": 0.91, "cx": 640 + 120 * k,
                         "cy": 210 - 20 * k, "w": 40 + 50 * k, "h": 40 + 50 * k})
        if lb:
            state, reasons, speed = "MANUAL_OVERRIDE", ["joystick LB basili"], None
        elif v == DS_DISABLED:
            state, reasons, speed = "STOP", ["Driver Station: Disable"], 0.0
        elif v == DS_TELEOP:
            state, reasons, speed = "STOP", ["Driver Station: Teleop modu (joystick LB ile surun)"], 0.0
        elif v != DS_ENABLED:
            state, reasons, speed = "STOP", ["basla komutu bekleniyor"], 0.0
        elif obstacle < 0.5:
            state, reasons, speed = "STOP", ["engel cok yakin (%.2f m)" % obstacle], 0.0
        elif sign_on and dets[0]["h"] > 80:
            state, reasons, speed = "STOP", ["dur levhasi: 3 sn bekleme"], 0.0
        elif obstacle < 1.0:
            state, reasons, speed = "SLOW_DOWN", ["onde engel (%.2f m)" % obstacle], 0.15
        else:
            state, reasons, speed = "DRIVE", ["serit takibi"], 0.30
        moving = bool(speed)
        lateral = 0.9 * lateral + 0.1 * (0.06 * math.sin(t * 0.7) + random.gauss(0, 0.01))
        steering = max(-0.34, min(0.34, -1.5 * lateral)) if moving else 0.0
        if moving:
            battery = max(10.4, battery - 0.00004)
        hub.update("state", state=state)
        hub.update("reasons", reasons=reasons)
        if speed is not None:
            hub.update("drive_raw", speed_cmd=speed, steering_cmd=steering)
            hub.update("drive", speed_out=speed)
        hub.update("odom", odom_speed=(speed or 0.0) * random.uniform(0.9, 1.0))
        hub.update("lane", lateral=lateral, heading=0.2 * math.sin(t * 0.25), lines=2)
        hub.update("obstacle", obstacle_m=obstacle, obstacle_valid=True, side_free=True)
        hub.update("detections", detections=dets)
        hub.update("det_notes", det_notes=[
            {"cls": d["cls"], "score": d["score"], "h": round(d["h"]), "cx": round(d["cx"]), "need_h": 85,
             "status": "react" if d["h"] >= 85 else "far",
             "text": "DUR levhasi: 3 sn bekleniyor" if d["h"] >= 85
                     else "uzak (%d/85 px), henuz tepki yok" % d["h"]} for d in dets])
        hub.update("joy", joy_lb=lb, joy_start=False, joy_rb=(v == DS_ENABLED and not lb))
        hub.update("lidar")
        hub.update("battery", battery_v=battery + random.gauss(0, 0.01))
        if cv2 is not None and t - last_frame >= 1 / 15:
            last_frame = t
            hub.update("camera", src_w=896, src_h=512)
            jpeg, w, h = encode_jpeg(demo_frame(t, lateral, dets), 896, quality)
            hub.frames.put(jpeg, w, h)
        time.sleep(0.05)


def main():
    ap = argparse.ArgumentParser(description="AutoTrack Driver Station koprusu")
    ap.add_argument("--demo", action="store_true", help="arac olmadan sahte veriyle calis")
    ap.add_argument("--port", type=int, default=None)
    args = ap.parse_args()

    cfg = load_config()
    port = args.port or int(cfg["driver_station"].get("port", 5805))
    hub = Hub(cfg)
    hub.control.kopunca_devam = bool(cfg["driver_station"].get("kopunca_devam", False))
    serve(hub, port)
    hub.event("info", "Kopru basladi%s" % (" (DEMO)" if args.demo else ""))
    if args.demo:
        try:
            run_demo(cfg, hub, port)
        except KeyboardInterrupt:
            pass
    else:
        run_ros(cfg, hub)


if __name__ == "__main__":
    threading.current_thread().name = "main"
    main()
