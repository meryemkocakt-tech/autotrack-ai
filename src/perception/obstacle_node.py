#!/usr/bin/env python3
"""
AutoTrack AI - Engel dugumu (WP5, FR-22)
Engel kodu: Sevval Boyraz   |   Araci dosya: Meryem Nur Kocak (NFR-07)

Bu dosya Sevval'in engel kodunu araca baglar:
    LiDAR taramasi -> Sevval'in fonksiyonu -> /autotrack/obstacle -> karar dugumu
Sevval'in yapacagi tek sey asagidaki kutuyu doldurmak.
"""

# =============================================================================
# SEVVAL: SADECE BU KUTUYU DOLDUR
#
# 1) Kendi engel dosyani bu klasore (src/perception) koy.
# 2) "from ..." satirinin basindaki # isaretini kaldir, dosya ve fonksiyon adini yaz.
# 3) engeli_hesapla icindeki "return None" satirini sil, onun yerine
#    "BURAYA KENDI FONKSIYONUNU CAGIR" satirinin basindaki # isaretini kaldir.
#
# Fonksiyonun alacaklari (hazir veriliyor):
#     mesafeler  -> LiDAR'in her isindaki mesafe (metre), liste
#     acilar     -> ayni sirayla her isinin acisi (RADYAN), LiDAR'in kendi acisi.
#                   Bu aracta aracin onu LiDAR'in pi (180 derece) acisi (LiDAR ters takili).
# Dondurmesi gerekenler:
#     on_mesafe_m    -> seritteki en yakin engel (metre). Onde bir sey yoksa 10.0 dondur.
#     gecerli        -> olcum guvenilir mi (True/False)
#     yan_serit_bos  -> sollama icin yan serit bos mu (True/False)
#
# Not: LiDAR aracin kendi parcalarini ~0,35 m'de goruyor; bunlari filtrelemek bu fonksiyonun isi.
# -----------------------------------------------------------------------------

from engel_tespiti import engel_bul
import engel_tespiti as _ET


def engeli_hesapla(mesafeler, acilar):
    # acilar zaten radyan; LiDAR'in ters takili olmasini (pi) engel_bul kendisi duzeltir.
    return engel_bul(mesafeler, acilar[0], acilar[1] - acilar[0])

# =============================================================================
# Bundan asagisi hazir.
# =============================================================================

import os      # noqa: E402
import sys     # noqa: E402

import rclpy                                  # noqa: E402
from rclpy.node import Node                   # noqa: E402
from rclpy.qos import qos_profile_sensor_data # noqa: E402
from sensor_msgs.msg import LaserScan         # noqa: E402
from geometry_msgs.msg import Vector3         # noqa: E402
from ackermann_msgs.msg import AckermannDriveStamped  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "common"))
from autotrack_config import load_config                            # noqa: E402
from perception_helpers import scan_to_lists, check_obstacle_result  # noqa: E402


class ObstacleNode(Node):
    def __init__(self):
        super().__init__("obstacle_node")
        cfg = load_config()
        self.cfg = cfg["obstacle"]         # Sevval'in kendi ayarlari
        _ET.ayarla(**(self.cfg or {}))     # yaml'daki obstacle: degerleri (NFR-06)
        self.get_logger().info("Engel ayarlari: yan serit %s, x_min %.2f m, serit %.2f m"
                               % (_ET.YAN_TARAF, _ET.X_MIN_M, _ET.SERIT_EN_M))
        # Sensor QoS (BEST_EFFORT): LiDAR surucusu hangi modda yayin yaparsa yapsin veri gelir.
        # Virajda engel koridorunu bukmek icin aracin direksiyon acisi (Sevval, 23 Kasim)
        self.create_subscription(AckermannDriveStamped, "/ackermann_cmd",
                                 lambda k: _ET.direksiyon_guncelle(k.drive.steering_angle, k.drive.speed), 10)
        self.create_subscription(LaserScan, cfg["topics"]["lidar"], self._scan_cb,
                                 qos_profile_sensor_data)
        self.pub = self.create_publisher(Vector3, cfg["topics"]["obstacle"], 10)
        self.last_warning = ""
        self.get_logger().info("Engel dugumu basladi: %s -> %s"
                               % (cfg["topics"]["lidar"], cfg["topics"]["obstacle"]))

    def _warn_once(self, text):
        if text != self.last_warning:
            self.get_logger().warn(text)
            self.last_warning = text

    def _scan_cb(self, msg: LaserScan):
        try:
            mesafeler, acilar = scan_to_lists(msg.ranges, msg.angle_min, msg.angle_increment)
            res, err = check_obstacle_result(engeli_hesapla(mesafeler, acilar))
        except Exception as e:
            self._warn_once("Engel fonksiyonunda hata: %r" % (e,))
            return
        if res is None:
            self._warn_once(err)
            return                                  # mesaj gitmezse karar dugumu durur
        self.pub.publish(Vector3(x=res[0], y=1.0 if res[1] else 0.0, z=1.0 if res[2] else 0.0))


def main():
    rclpy.init()
    node = ObstacleNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
