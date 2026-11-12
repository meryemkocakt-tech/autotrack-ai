"""
Araci dosya yardimcilarinin testleri. Calistirmak icin (bu klasorde):
    python3 test_perception_helpers.py
"""

import math
import unittest

import numpy as np

from perception_helpers import (image_to_bgr, check_lane_result, scan_to_lists,
                                check_obstacle_result, check_detections)


class TestGoruntu(unittest.TestCase):

    def test_01_zed_goruntusu_bgr_olur(self):
        # 1x2 piksel bgra8: mavi ve kirmizi
        data = bytes([255, 0, 0, 255, 0, 0, 255, 255])
        img = image_to_bgr(1, 2, "bgra8", data)
        self.assertEqual(img.shape, (1, 2, 3))
        self.assertEqual(img[0, 0].tolist(), [255, 0, 0])
        self.assertEqual(img[0, 1].tolist(), [0, 0, 255])

    def test_02_rgb_tersine_cevrilir(self):
        img = image_to_bgr(1, 1, "rgb8", bytes([10, 20, 30]))
        self.assertEqual(img[0, 0].tolist(), [30, 20, 10])


class TestSerit(unittest.TestCase):

    def test_03_dogru_sonuc_gecer(self):
        res, err = check_lane_result((0.05, 2.0, 2))
        self.assertEqual(res, (0.05, 2.0, 2))

    def test_04_baglanmamis_fonksiyon_uyari_verir(self):
        res, err = check_lane_result(None)
        self.assertIsNone(res)
        self.assertIn("baglanmadi", err)

    def test_05_piksel_gonderilirse_yakalanir(self):
        res, err = check_lane_result((120.0, 0.0, 2))
        self.assertIsNone(res)
        self.assertIn("metre", err)

    def test_06_cizgi_yoksa_sapma_onemsiz(self):
        res, _ = check_lane_result((float("nan"), float("nan"), 0))
        self.assertEqual(res, (0.0, 0.0, 0))


class TestEngel(unittest.TestCase):

    def test_07_tarama_acilari(self):
        m, a = scan_to_lists([1.0, 2.0, 3.0], -math.pi / 2, math.pi / 2)
        self.assertEqual(m, [1.0, 2.0, 3.0])
        self.assertAlmostEqual(a[0], -math.pi / 2)
        self.assertAlmostEqual(a[1], 0.0)

    def test_08_sonsuz_mesafe_reddedilir(self):
        res, err = check_obstacle_result((float("inf"), True, False))
        self.assertIsNone(res)
        self.assertIn("10.0", err)

    def test_09_dogru_engel_gecer(self):
        res, _ = check_obstacle_result((0.8, 1, 0))
        self.assertEqual(res, (0.8, True, False))


class TestTespit(unittest.TestCase):

    def test_10_bilinen_ve_bilinmeyen_sinif(self):
        ok, warn = check_detections(
            [("light_red", 0.9, 640, 300, 40, 90), ("kirmizi_isik", 0.8, 1, 1, 1, 1)],
            ["light_red"])
        self.assertEqual(len(ok), 2)
        self.assertTrue(any("kirmizi_isik" in w for w in warn))

    def test_11_bozuk_tespit_atlanir(self):
        ok, warn = check_detections([("sign_stop", float("nan"), 1, 1, 1, 1),
                                     ("sign_stop", 1.7, 1, 1, 1, 1),
                                     ("sign_stop", 0.9, 1, 1)], [])
        self.assertEqual(ok, [])
        self.assertEqual(len(warn), 3)


if __name__ == "__main__":
    unittest.main(verbosity=2)
