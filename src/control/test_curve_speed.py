"""Virajda yavaslama (FR-19) testleri - Esma."""
import math
import unittest

from curve_speed import CurveSpeed


class TestTarget(unittest.TestCase):
    def setUp(self):
        self.c = CurveSpeed(steer_start=0.12, steer_full=0.26, min_speed=0.20)

    def test_duzde_hiz_degismez(self):
        self.assertEqual(self.c.target(0.30, 0.05), 0.30)
        self.assertEqual(self.c.target(0.30, -0.12), 0.30)

    def test_tam_kirikta_min_hiz(self):
        self.assertAlmostEqual(self.c.target(0.30, 0.26), 0.20)
        self.assertAlmostEqual(self.c.target(0.30, -0.34), 0.20)

    def test_arada_dogrusal(self):
        self.assertAlmostEqual(self.c.target(0.30, 0.19), 0.25)   # tam ortada

    def test_hizi_asla_artirmaz(self):
        self.assertEqual(self.c.target(0.15, 0.30), 0.15)         # SPEED_SLOW zaten dusuk
        for s in [0.0, 0.1, 0.2, 0.3]:
            self.assertLessEqual(self.c.target(0.30, s), 0.30)

    def test_sifir_ve_geri(self):
        self.assertEqual(self.c.target(0.0, 0.3), 0.0)
        self.assertAlmostEqual(self.c.target(-0.30, 0.26), -0.20)

    def test_bozuk_direksiyon_duz_sayilir(self):
        self.assertEqual(self.c.target(0.30, float("nan")), 0.30)

    def test_kapaliyken_aynen_gecer(self):
        c = CurveSpeed(enabled=False)
        self.assertEqual(c.target(0.30, 0.30), 0.30)


class TestApply(unittest.TestCase):
    def test_yavaslama_hemen_hizlanma_yavas(self):
        c = CurveSpeed(accel=0.30)
        self.assertEqual(c.apply(0.30, 0.0, 0.0), 0.30)
        self.assertAlmostEqual(c.apply(0.30, 0.30, 0.05), 0.20)   # virajda hemen 0.20
        out = c.apply(0.30, 0.0, 0.10)                            # viraj bitti
        self.assertAlmostEqual(out, 0.20 + 0.30 * 0.05)          # 0.05 sn'de +0.015
        t, v = 0.10, out
        while t < 1.0:
            t += 0.05
            v = c.apply(0.30, 0.0, t)
        self.assertAlmostEqual(v, 0.30)                           # sonunda tam hiz

    def test_tek_kare_sicrama_hizi_oynatmaz(self):
        c = CurveSpeed(accel=0.30)
        c.apply(0.30, 0.0, 0.0)
        c.apply(0.30, 0.34, 0.05)                                 # tek karelik D sicramasi
        v = c.apply(0.30, 0.0, 0.10)
        self.assertLess(v, 0.25)                                  # birden 0.30'a firlamaz

    def test_durunca_sifir(self):
        c = CurveSpeed()
        c.apply(0.30, 0.3, 0.0)
        self.assertEqual(c.apply(0.0, 0.3, 0.05), 0.0)
        self.assertAlmostEqual(c.apply(0.30, 0.0, 0.10), 0.30)    # duruştan kalkis kararin isi

    def test_gecersiz_ayar_reddedilir(self):
        c = CurveSpeed()
        self.assertFalse(c.set_params(steer_full=0.10))           # start'tan kucuk
        self.assertFalse(c.set_params(min_speed=float("nan")))
        self.assertFalse(c.set_params(accel=0.0))
        self.assertFalse(c.set_params(bilinmeyen=1.0))
        self.assertTrue(c.set_params(min_speed=0.15))
        self.assertEqual(c.p["min_speed"], 0.15)


if __name__ == "__main__":
    unittest.main()
