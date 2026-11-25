"""Hiz sinirlayici cekirdegi testleri - Esma."""
import math
import unittest

from curve_speed import CurveSpeed
from speed_limiter_core import limit_command, parse_max_speed


class TestParseMaxSpeed(unittest.TestCase):
    def test_tam_sayi_kabul(self):
        self.assertEqual(parse_max_speed(1), (1.0, None))      # Foxy '-p max_speed:=1'
        self.assertEqual(parse_max_speed("0.6"), (0.6, None))

    def test_bozuk_deger_varsayilana_doner(self):
        for bad in (None, "abc", float("nan"), float("inf"), -0.1):
            v, warn = parse_max_speed(bad, fallback=0.6)
            self.assertEqual(v, 0.6)
            self.assertIsNotNone(warn)


class TestLimit(unittest.TestCase):
    def test_kirpar(self):
        self.assertEqual(limit_command(1.0, 0.1, 0.6)[:2], (0.6, 0.1))
        self.assertEqual(limit_command(-1.0, 0.1, 0.6)[:2], (-0.6, 0.1))
        self.assertEqual(limit_command(0.3, 0.1, 0.6)[:2], (0.3, 0.1))

    def test_bozuk_degerde_durur(self):
        s, st, warn = limit_command(float("nan"), 0.1, 0.6)
        self.assertEqual((s, st), (0.0, 0.1))
        self.assertIsNotNone(warn)
        self.assertEqual(limit_command(0.3, float("inf"), 0.6)[:2], (0.3, 0.0))
        self.assertEqual(limit_command(None, "x", 0.6)[:2], (0.0, 0.0))

    def test_virajda_yavaslar_hizi_artirmaz(self):
        c = CurveSpeed()
        s, _, _ = limit_command(0.3, 0.26, 0.6, curve=c, now=0.0)
        self.assertAlmostEqual(s, 0.20)
        c2 = CurveSpeed()
        s2, _, _ = limit_command(0.3, 0.0, 0.6, curve=c2, now=0.0)
        self.assertAlmostEqual(s2, 0.3)

    def test_sinir_viraj_oncesi(self):
        c = CurveSpeed()
        s, _, _ = limit_command(1.0, 0.0, 0.6, curve=c, now=0.0)
        self.assertAlmostEqual(s, 0.6)


if __name__ == "__main__":
    unittest.main()
