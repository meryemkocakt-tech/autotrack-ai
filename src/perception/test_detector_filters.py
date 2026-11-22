"""
detector.py suzgeclerinin testleri (model gerekmez). Calistirmak icin (bu klasorde):
    python3 test_detector_filters.py
"""

import unittest

from detector import TemporalFilter, apply_class_scores


def det(cls, score):
    return (cls, score, 100.0, 100.0, 40.0, 40.0)


class TestSinifEsigi(unittest.TestCase):

    def test_01_isik_yuksek_esikte_elenir(self):
        # 19 Kasim'daki yanlis tespitler: light_red 0.80, light_yellow 0.75
        dets = [det("light_red", 0.80), det("light_yellow", 0.75), det("sign_stop", 0.80)]
        out = apply_class_scores(dets, 0.70, {"light_red": 0.85, "light_yellow": 0.85})
        self.assertEqual([d[0] for d in out], ["sign_stop"])

    def test_02_guclu_isik_gecer(self):
        out = apply_class_scores([det("light_red", 0.92)], 0.70, {"light_red": 0.85})
        self.assertEqual(len(out), 1)

    def test_03_ayar_yoksa_hepsi_gecer(self):
        dets = [det("light_red", 0.72), det("pedestrian", 0.71)]
        self.assertEqual(apply_class_scores(dets, 0.70, {}), dets)


class TestSinifKareSayisi(unittest.TestCase):

    def test_04_isik_5_karede_levha_3_karede(self):
        f = TemporalFilter(3, {"light_red": 5})
        dets = [det("light_red", 0.9), det("sign_stop", 0.9)]
        sonuc = [[d[0] for d in f.update(dets)] for _ in range(5)]
        self.assertEqual(sonuc[1], [])                       # 2. kare: hicbiri
        self.assertEqual(sonuc[2], ["sign_stop"])            # 3. kare: sadece levha
        self.assertEqual(sonuc[4], ["light_red", "sign_stop"])  # 5. kare: isik da

    def test_05_kesinti_sayaci_sifirlar(self):
        f = TemporalFilter(3, {"light_red": 5})
        for _ in range(4):
            f.update([det("light_red", 0.9)])
        f.update([])                                         # bir kare gorulmedi
        for _ in range(4):
            self.assertEqual(f.update([det("light_red", 0.9)]), [])
        self.assertEqual(len(f.update([det("light_red", 0.9)])), 1)

    def test_06_eski_kullanim_degismedi(self):
        f = TemporalFilter(3)
        out = [f.update([det("sign_stop", 0.9)]) for _ in range(3)]
        self.assertEqual((len(out[1]), len(out[2])), (0, 1))


if __name__ == "__main__":
    unittest.main()
