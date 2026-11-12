"""
AutoTrack AI - Araci dosyalarin ortak yardimcilari (NFR-07)
Sorumlu: Meryem Nur Kocak

lane_node.py, obstacle_node.py ve detector_node.py bunlari kullanir.
ROS gerektirmez; Mac'te test edilir (test_perception_helpers.py).
Gorevleri: ROS mesajini sade Python/numpy'a cevirmek ve kizlarin
fonksiyonlarindan donen sonucu kontrol etmek (birim, aralik, bozuk sayi).
"""

import math
from typing import List, Optional, Tuple

import numpy as np


def image_to_bgr(height: int, width: int, encoding: str, data) -> np.ndarray:
    """ROS goruntusunu OpenCV'nin kullandigi BGR numpy resmine cevirir."""
    enc = encoding.lower()
    channels = {"bgra8": 4, "rgba8": 4, "bgr8": 3, "rgb8": 3, "mono8": 1}.get(enc)
    if channels is None:
        raise ValueError("Desteklenmeyen goruntu turu: %s" % encoding)
    img = np.frombuffer(bytes(data), dtype=np.uint8).reshape(height, width, channels)
    if enc == "bgra8":
        return img[:, :, :3].copy()
    if enc == "rgba8":
        return img[:, :, 2::-1].copy()
    if enc == "rgb8":
        return img[:, :, ::-1].copy()
    if enc == "mono8":
        return np.repeat(img, 3, axis=2)
    return img.copy()


def _finite(x) -> bool:
    return isinstance(x, (int, float, np.floating, np.integer)) and math.isfinite(float(x))


def check_lane_result(res) -> Tuple[Optional[tuple], str]:
    """Sevval'in serit fonksiyonundan donen (sapma_m, aci_rad, cizgi_sayisi)'ni kontrol eder."""
    if res is None:
        return None, "serit fonksiyonu henuz baglanmadi (None dondu)"
    try:
        lateral, heading, lines = res
    except (TypeError, ValueError):
        return None, "serit fonksiyonu 3 deger dondurmeli: (sapma_m, aci_rad, cizgi_sayisi)"
    if not _finite(lines) or int(lines) not in (0, 1, 2):
        return None, "cizgi_sayisi 0, 1 veya 2 olmali (gelen: %r)" % (lines,)
    lines = int(lines)
    if lines == 0:
        return (0.0, 0.0, 0), ""
    if not _finite(lateral) or not _finite(heading):
        return None, "sapma veya aci bozuk sayi (NaN/inf)"
    if abs(float(lateral)) > 2.0:
        return None, "sapma %.2f m cok buyuk; birim metre mi? (piksel olabilir)" % float(lateral)
    return (float(lateral), float(heading), lines), ""


def scan_to_lists(ranges, angle_min: float, angle_increment: float):
    """LiDAR taramasini (mesafeler_m, acilar_radyan) listelerine cevirir.
    Acilar LiDAR'in kendi acisidir, radyan (LaserScan'deki gibi). Dikkat: bu aracta
    LiDAR ters takili, aracin onu LiDAR'in pi (180 derece) acisi (Sevval'in olcumu).
    Donusumu Sevval'in fonksiyonu yapar."""
    mesafeler = [float(r) for r in ranges]
    acilar = [angle_min + i * angle_increment for i in range(len(mesafeler))]
    return mesafeler, acilar


def check_obstacle_result(res) -> Tuple[Optional[tuple], str]:
    """Sevval'in engel fonksiyonundan donen (mesafe_m, gecerli, yan_serit_bos)'u kontrol eder."""
    if res is None:
        return None, "engel fonksiyonu henuz baglanmadi (None dondu)"
    try:
        dist, valid, side_free = res
    except (TypeError, ValueError):
        return None, "engel fonksiyonu 3 deger dondurmeli: (mesafe_m, gecerli, yan_serit_bos)"
    if not _finite(dist):
        return None, "mesafe bozuk sayi; onde bir sey yoksa 10.0 gibi buyuk bir deger dondur"
    if float(dist) < 0:
        return None, "mesafe eksi olamaz"
    return (float(dist), bool(valid), bool(side_free)), ""


def check_detections(res, known_classes: List[str]) -> Tuple[List[tuple], List[str]]:
    """Meryem Betul'un fonksiyonundan donen tespit listesini kontrol eder.
    Her tespit: (sinif_adi, skor, cx, cy, genislik, yukseklik), piksel."""
    if res is None:
        return [], ["tespit fonksiyonu henuz baglanmadi (None dondu)"]
    ok, warnings = [], []
    for item in res:
        try:
            cls, score, cx, cy, w, h = item
        except (TypeError, ValueError):
            warnings.append("tespit 6 deger olmali: (sinif, skor, cx, cy, w, h)")
            continue
        if not all(_finite(v) for v in (score, cx, cy, w, h)):
            warnings.append("bozuk sayi iceren tespit atlandi: %r" % (cls,))
            continue
        if not 0.0 <= float(score) <= 1.0:
            warnings.append("skor 0-1 arasi olmali (gelen %r)" % (score,))
            continue
        if known_classes and str(cls) not in known_classes:
            warnings.append("bilinmeyen sinif adi: %r (configs/classes.txt'ye bak)" % (cls,))
        ok.append((str(cls), float(score), float(cx), float(cy), float(w), float(h)))
    return ok, warnings


def read_class_names(path: str) -> List[str]:
    try:
        with open(path) as f:
            return [line.strip() for line in f if line.strip()]
    except OSError:
        return []
