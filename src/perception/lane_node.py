#!/usr/bin/env python3
"""
AutoTrack AI - Serit dugumu (WP2, FR-06)
Serit kodu: Sevval Boyraz   |   Araci dosya: Meryem Nur Kocak (NFR-07)

Bu dosya Sevval'in serit kodunu araca baglar:
    kamera goruntusu -> Sevval'in fonksiyonu -> /lane_error -> karar dugumu
Sevval'in yapacagi tek sey asagidaki kutuyu doldurmak. Geri kalanina dokunmana gerek yok.
"""

# =============================================================================
# SEVVAL: SADECE BU KUTUYU DOLDUR
#
# 1) Kendi dosyani (ornek: serit_algilama.py) bu klasore (src/perception) koy.
# 2) Asagida "from ..." ile baslayan satirin basindaki # isaretini kaldir,
#    kendi dosya adini ve fonksiyon adini yaz.
# 3) seridi_hesapla icindeki "return None" satirini sil, onun yerine
#    "BURAYA KENDI FONKSIYONUNU CAGIR" yazan satirin basindaki # isaretini kaldir.
#
# Fonksiyonun bir goruntu alip 3 sey dondurmeli:
#     yanal_sapma_m   -> METRE. Arti = serit ortasi aracin SAGINDA
#     aci_hatasi_rad  -> RADYAN (seridi_bul'daki head_rad)
#     cizgi_sayisi    -> 0, 1 veya 2
# -----------------------------------------------------------------------------

from serit_algilama import seridi_bul
import serit_kusbakisi

# Hangi serit bulucu kullanilacak (configs/autotrack.yaml -> lane.yontem):
#   "kusbakisi" (varsayilan): sol ve sag cizgiyi ayri ayri takip eder; zebra, yan serit,
#                zemin lekesi ve tek cizgi (2. viraj) durumlarinda dogru tarafi korur.
#   "eski"     : serit_algilama.seridi_bul (23 Kasim'daki bulucu), yedek olarak duruyor.
_YONTEM = {"ad": "kusbakisi"}


def serit_ayarla(lane_cfg):
    """yaml'daki lane: bolumunu uygular. Taninmayan anahtarlar hata verir (yazim hatasi yakalanir)."""
    lane_cfg = dict(lane_cfg or {})
    ad = str(lane_cfg.pop("yontem", "kusbakisi"))
    if ad not in ("kusbakisi", "eski"):
        raise ValueError("lane.yontem 'kusbakisi' ya da 'eski' olmali, gelen: %r" % ad)
    _YONTEM["ad"] = ad
    if lane_cfg:
        serit_kusbakisi.ayarla(**lane_cfg)
    serit_kusbakisi.sifirla()
    return ad


def seridi_hesapla(goruntu):
    """goruntu: OpenCV'nin kullandigi BGR resim (numpy dizisi), ZED'den 896x512."""
    if _YONTEM["ad"] == "kusbakisi":
        sapma, aci, cizgi = serit_kusbakisi.olc(goruntu)
    else:
        sapma, aci, cizgi = seridi_bul(goruntu)
    # seridi_bul: (+) arac merkezin SAGINDA. Sozlesme: (+) serit ortasi aracin SAGINDA.
    # Isaret SADECE burada cevrilir (Esma onayi); PID'e dokunulmaz.
    return (-sapma, aci, cizgi)

# =============================================================================
# Bundan asagisi hazir: kamerayi dinler, sonucu kontrol eder, /lane_error'a gonderir.
# =============================================================================

import os      # noqa: E402
import sys     # noqa: E402

import rclpy                                  # noqa: E402
from rclpy.node import Node                   # noqa: E402
from sensor_msgs.msg import Image             # noqa: E402
from rclpy.qos import qos_profile_sensor_data # noqa: E402
from geometry_msgs.msg import Vector3         # noqa: E402
from std_msgs.msg import Bool, String         # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "common"))
from autotrack_config import load_config                       # noqa: E402
from perception_helpers import image_to_bgr, check_lane_result  # noqa: E402


class LaneNode(Node):
    def __init__(self):
        super().__init__("lane_node")
        cfg = load_config()
        self.cfg = cfg["lane"]             # Sevval'in kendi ayarlari (configs/autotrack.yaml)
        yontem = serit_ayarla(self.cfg)
        self.get_logger().info("Serit yontemi: %s" % yontem)
        # Sensor QoS (BEST_EFFORT): ~1,8 MB'lik kamera karesi RELIABLE dinlenince
        # Foxy'de akis takiliyordu (12 Kasim canli test). Kayipli mod hep en yeni kareyi alir.
        self.create_subscription(Image, cfg["topics"]["camera"], self._image_cb,
                                 qos_profile_sensor_data)
        self.pub = self.create_publisher(Vector3, cfg["topics"]["lane_error"], 10)
        # Bozuk yol / yol calismasi (26 Kasim): kendi seridimizde koyu parcalar -> True
        self.bozuk = serit_kusbakisi.BozukYol()
        self.bozuk_pub = self.create_publisher(
            Bool, cfg["topics"].get("road_damage", "/autotrack/road_damage"), 10)
        self.bozuk_son = False
        # Sagda 3. serit var mi: sagdan gecis ve bozuk yol gecisi sadece bu True iken baslar
        self.sag_serit = serit_kusbakisi.Onay()
        self.sag_pub = self.create_publisher(
            Bool, cfg["topics"].get("right_lane", "/autotrack/right_lane"), 10)
        # Karar motorunun modu: serit degistirirken (AVOID_OBSTACLE) aracin altindan gecen cizgi
        # parlama sayilmasin (26 Kasim pist: bozuk yolda sag serite gecerken serit kayboluyordu)
        self.create_subscription(String, cfg["topics"].get("state", "/autotrack/state"),
                                 lambda m: serit_kusbakisi.serit_degisimi(m.data == "AVOID_OBSTACLE"),
                                 10)
        self.last_warning = ""
        self.get_logger().info("Serit dugumu basladi: %s -> %s"
                               % (cfg["topics"]["camera"], cfg["topics"]["lane_error"]))

    def _warn_once(self, text):
        if text != self.last_warning:
            self.get_logger().warn(text)
            self.last_warning = text

    def _image_cb(self, msg: Image):
        try:
            img = image_to_bgr(msg.height, msg.width, msg.encoding, msg.data)
            res, err = check_lane_result(seridi_hesapla(img))
        except Exception as e:                      # Sevval'in kodunda hata olursa dugum cokmesin
            self._warn_once("Serit fonksiyonunda hata: %r" % (e,))
            return
        if res is None:
            self._warn_once(err)
            return                                  # mesaj gitmezse karar dugumu yavaslar/durur
        self.pub.publish(Vector3(x=res[0], y=res[1], z=float(res[2])))
        if _YONTEM["ad"] == "kusbakisi":
            try:
                var = self.bozuk.guncelle(serit_kusbakisi.bozuk_oran())
            except Exception as e:                  # bozuk yol hatasi serit yayinini bozmasin
                self._warn_once("Bozuk yol olcumunde hata: %r" % (e,))
                var = False
            self.bozuk_pub.publish(Bool(data=bool(var)))
            try:
                sag = self.sag_serit.guncelle(serit_kusbakisi.sag_serit_var())
            except Exception as e:
                self._warn_once("Sag serit olcumunde hata: %r" % (e,))
                sag = False
            self.sag_pub.publish(Bool(data=bool(sag)))
            if var != self.bozuk_son:
                self.get_logger().info("Bozuk yol: %s" % ("GORULDU" if var else "bitti"))
                self.bozuk_son = var


def main():
    rclpy.init()
    node = LaneNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
