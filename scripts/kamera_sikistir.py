#!/usr/bin/env python3
"""
AutoTrack AI - Kayit icin kamera sikistirici
Neden: Jetson'da sikistirilmis kamera kanali yok; ham goruntu kaydedilince disk doluyor
ve kayit kesik kesik oluyor. Bu dugum kamerayi JPEG'e cevirip yeni bir kanala yayinlar:
    /autotrack/camera/compressed  (saniyede 10 kare, kalite 70)
Kullanim (proje klasorunde):
    python3 scripts/kamera_sikistir.py
"""
import os
import sys
import time

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CompressedImage

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src", "common"))
from autotrack_config import load_config      # noqa: E402
from perception_helpers import image_to_bgr   # noqa: E402

HZ = 10.0       # saniyede kac kare kaydedilsin
QUALITY = 70    # JPEG kalitesi (0-100)
OUT_TOPIC = "/autotrack/camera/compressed"


class KameraSikistir(Node):
    def __init__(self):
        super().__init__("kamera_sikistir")
        camera = load_config()["topics"]["camera"]
        self.pub = self.create_publisher(CompressedImage, OUT_TOPIC, 10)
        self.create_subscription(Image, camera, self._cb, qos_profile_sensor_data)
        self.last = 0.0
        self.get_logger().info("%s -> %s (%.0f Hz, kalite %d)" % (camera, OUT_TOPIC, HZ, QUALITY))

    def _cb(self, msg):
        now = time.time()
        if now - self.last < 1.0 / HZ:
            return
        self.last = now
        try:
            img = image_to_bgr(msg.height, msg.width, msg.encoding, msg.data)
            ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, QUALITY])
        except Exception as e:
            self.get_logger().warn("Sikistirma hatasi: %r" % (e,))
            return
        if not ok:
            return
        out = CompressedImage()
        out.header = msg.header          # kameranin zamani korunur
        out.format = "jpeg"
        out.data = buf.tobytes()
        self.pub.publish(out)


def main():
    rclpy.init()
    node = KameraSikistir()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
