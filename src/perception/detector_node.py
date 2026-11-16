#!/usr/bin/env python3
"""
AutoTrack AI - Taniyici dugumu (WP3, FR-10/11/12)
Model ve tespit kodu: Meryem Betul Abdulrahman   |   Araci dosya: Meryem Nur Kocak (NFR-07)

Bu dosya Betul'un modelini araca baglar:
    kamera goruntusu -> Betul'un fonksiyonu -> /autotrack/detections -> karar dugumu
Betul'un yapacagi tek sey asagidaki kutuyu doldurmak.
"""

# =============================================================================
# BETUL: SADECE BU KUTUYU DOLDUR
#
# 1) Kendi dosyani (ornek: detector.py) bu klasore (src/perception) koy.
#    Model dosyasinin yolunu configs/autotrack.yaml'da detector -> model_path'e yaz.
# 2) "from ..." satirinin basindaki # isaretini kaldir, dosya ve fonksiyon adlarini yaz.
# 3) Iki fonksiyonda da "return None" satirini sil, onun yerine
#    "BURAYA KENDI FONKSIYONUNU CAGIR" satirlarinin basindaki # isaretini kaldir.
#
# modeli_yukle(model_yolu)  -> dugum acilirken BIR KEZ cagrilir; yukledigin modeli dondur.
# tespit_et(model, goruntu) -> her karede cagrilir. Su listeyi dondurmeli:
#     [(sinif_adi, skor, cx, cy, genislik, yukseklik), ...]
#     sinif_adi: configs/classes.txt'deki adlar (ornek "light_red")
#     skor: 0-1     cx, cy, genislik, yukseklik: piksel (gelen goruntu, ZED'den 896x512)
#     Hicbir sey yoksa bos liste [] dondur.
# 3 kare ust uste gorme filtresi (FR-14) senin fonksiyonunun icinde olmali.
# -----------------------------------------------------------------------------

from detector import load_model, detect   # src/perception/detector.py (Betul)


def modeli_yukle(model_yolu):
    return load_model(model_yolu)       # model dosyasi yoksa None doner, dugum yine acilir


def tespit_et(model, goruntu):
    """goruntu: OpenCV'nin kullandigi BGR resim (numpy dizisi), ZED'den 896x512."""
    return detect(model, goruntu)       # 3 kare filtresi (FR-14) detector.py'nin icinde

# =============================================================================
# Bundan asagisi hazir.
# =============================================================================

import os      # noqa: E402
import sys     # noqa: E402
import time    # noqa: E402

import rclpy                                                   # noqa: E402
from rclpy.node import Node                                    # noqa: E402
from rclpy.qos import qos_profile_sensor_data                  # noqa: E402
from sensor_msgs.msg import Image                              # noqa: E402
from vision_msgs.msg import (Detection2DArray, Detection2D,    # noqa: E402
                             ObjectHypothesisWithPose)

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "common"))
from autotrack_config import load_config, project_path        # noqa: E402
from perception_helpers import (image_to_bgr, check_detections,  # noqa: E402
                                read_class_names)


class DetectorNode(Node):
    def __init__(self):
        super().__init__("detector_node")
        cfg = load_config()
        self.cfg = cfg["detector"]
        self.classes = read_class_names(project_path("configs/classes.txt"))
        self.model = modeli_yukle(project_path(self.cfg.get("model_path", "models/best.engine")))

        # Sensor QoS (BEST_EFFORT): buyuk kamera karesi RELIABLE dinlenince Foxy'de akis
        # takiliyor (12 Kasim canli test, lane_node ile ayni duzeltme). Hep en yeni kare islenir.
        self.create_subscription(Image, cfg["topics"]["camera"], self._image_cb,
                                 qos_profile_sensor_data)
        self.pub = self.create_publisher(Detection2DArray, cfg["topics"]["detections"], 10)
        self.last_warning = ""
        self.frames, self.t_fps = 0, time.time()
        self.get_logger().info("Taniyici dugumu basladi: %s -> %s"
                               % (cfg["topics"]["camera"], cfg["topics"]["detections"]))

    def _warn_once(self, text):
        if text != self.last_warning:
            self.get_logger().warn(text)
            self.last_warning = text

    def _image_cb(self, msg: Image):
        try:
            img = image_to_bgr(msg.height, msg.width, msg.encoding, msg.data)
            dets, warnings = check_detections(tespit_et(self.model, img), self.classes)
        except Exception as e:
            self._warn_once("Tespit fonksiyonunda hata: %r" % (e,))
            return
        for w in warnings:
            self._warn_once(w)
        if warnings and "baglanmadi" in warnings[0]:
            return

        out = Detection2DArray()
        out.header = msg.header                 # kameranin cektigi an: gecikme olcumu icin (FR-26)
        for cls, score, cx, cy, w, h in dets:
            d = Detection2D()
            d.header = msg.header
            hyp = ObjectHypothesisWithPose()
            hyp.id = cls                        # Foxy: results[0].id
            hyp.score = score                   # Foxy: results[0].score
            d.results.append(hyp)
            d.bbox.center.x = cx
            d.bbox.center.y = cy
            d.bbox.size_x = w
            d.bbox.size_y = h
            out.detections.append(d)
        self.pub.publish(out)

        # Saniyede kac kare isleniyor (NFR-02: en az 15 FPS)
        self.frames += 1
        if time.time() - self.t_fps >= 5.0:
            fps = self.frames / (time.time() - self.t_fps)
            self.get_logger().info("Taniyici hizi: %.1f FPS" % fps)
            self.frames, self.t_fps = 0, time.time()


def main():
    rclpy.init()
    node = DetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
