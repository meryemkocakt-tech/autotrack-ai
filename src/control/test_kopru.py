"""Kopru (FR-04) testleri - Esma."""
import math
import unittest

from kopru import Kopru, egim_derece, DUZ, CIKIS, INIS
from speed_limiter_core import limit_command


def q_pitch(derece_burun_yukari):
    """Burun yukari egimli kuaterniyon (ROS: + pitch burun asagi)."""
    a = math.radians(-derece_burun_yukari) / 2
    return (0.0, math.sin(a), 0.0, math.cos(a))


def besle(k, derece, t0, sure, hz=100):
    t = t0
    for _ in range(int(sure * hz)):
        k.imu(derece, t)
        t += 1.0 / hz
    return t


def hazir_kopru(sifir=0.0, **ayar):
    k = Kopru(**ayar)
    t = besle(k, sifir, 0.0, 1.0)
    assert k.hazir
    return k, t


class TestEgim(unittest.TestCase):
    def test_kuaterniyon(self):
        self.assertAlmostEqual(egim_derece(*q_pitch(10)), 10, places=6)
        self.assertAlmostEqual(egim_derece(*q_pitch(-7)), -7, places=6)
        self.assertAlmostEqual(egim_derece(0, 0, 0, 1), 0)


class TestDurum(unittest.TestCase):
    def test_duz_yolda_hiz_degismez(self):
        k, t = hazir_kopru()
        self.assertEqual(k.durum, DUZ)
        self.assertEqual(k.uygula(0.5, t), 0.5)

    def test_cikista_stop_etmez(self):
        k, t = hazir_kopru()
        t = besle(k, 10, t, 0.5)
        self.assertEqual(k.durum, CIKIS)
        self.assertEqual(k.uygula(0.20, t), 0.35)   # yavas komut -> rampada yetmez, artir
        self.assertEqual(k.uygula(0.60, t), 0.45)   # cok hizli -> kontrollu

    def test_iniste_yavaslar(self):
        k, t = hazir_kopru()
        t = besle(k, -10, t, 0.5)
        self.assertEqual(k.durum, INIS)
        self.assertEqual(k.uygula(0.5, t), 0.25)
        self.assertEqual(k.uygula(0.1, t), 0.1)

    def test_dur_komutunu_asla_ezmez(self):
        k, t = hazir_kopru()
        t = besle(k, 10, t, 0.5)
        self.assertEqual(k.uygula(0.0, t), 0.0)     # engel/STOP: dur
        self.assertEqual(k.uygula(-0.2, t), -0.2)

    def test_acilis_egimi_sifirlanir(self):
        k, t = hazir_kopru(sifir=3.0)              # kamera 3 derece egik takili
        t = besle(k, 3.0, t, 0.5)
        self.assertEqual(k.durum, DUZ)
        t = besle(k, 13.0, t, 0.5)
        self.assertEqual(k.durum, CIKIS)

    def test_histerezis_ve_bekleme(self):
        k, t = hazir_kopru()
        t = besle(k, 10, t, 0.5)
        t = besle(k, 3, t, 1.0)                     # 2 ile 4 arasi: kopruden cikmaz
        self.assertEqual(k.durum, CIKIS)
        t = besle(k, 0, t, 0.2)                     # duz ama bekle_s dolmadi
        self.assertEqual(k.durum, CIKIS)
        t = besle(k, 0, t, 0.5)
        self.assertEqual(k.durum, DUZ)

    def test_tam_kopru_cik_tepe_in(self):
        k, t = hazir_kopru()
        durumlar = []
        for derece, sure in ((0, 0.5), (12, 1.5), (0, 1.0), (-12, 1.5), (0, 1.0)):
            t = besle(k, derece, t, sure)
            durumlar.append(k.durum)
        self.assertEqual(durumlar, [DUZ, CIKIS, DUZ, INIS, DUZ])

    def test_tek_sarsinti_kopru_sayilmaz(self):
        k, t = hazir_kopru()
        k.imu(15, t)                                # tek olcumluk sarsinti (suzgec)
        self.assertEqual(k.durum, DUZ)

    def test_imu_susarsa_duz(self):
        k, t = hazir_kopru()
        t = besle(k, 10, t, 0.5)
        self.assertEqual(k.uygula(0.2, t + 2.0), 0.2)

    def test_acilmadan_once_dokunmaz(self):
        k = Kopru()
        besle(k, 10, 0.0, 0.2)                      # sifirlama bitmedi
        self.assertFalse(k.hazir)
        self.assertEqual(k.uygula(0.2, 0.2), 0.2)

    def test_isaret_ters(self):
        k, t = hazir_kopru(isaret=-1.0)
        t = besle(k, -10, t, 0.5)
        self.assertEqual(k.durum, CIKIS)

    def test_kapali(self):
        k, t = hazir_kopru(enabled=False)
        t = besle(k, 10, t, 0.5)
        self.assertEqual(k.uygula(0.2, t), 0.2)

    def test_hatali_ayar(self):
        with self.assertRaises(KeyError):
            Kopru(yanlis=1)
        with self.assertRaises(ValueError):
            Kopru(giris_derece=2, cikis_derece=3)
        with self.assertRaises(ValueError):
            Kopru(cikis_min_hiz=0.5, cikis_max_hiz=0.3)


class TestSinirlayici(unittest.TestCase):
    def test_max_hiz_asilmaz(self):
        k, t = hazir_kopru(cikis_min_hiz=0.5, cikis_max_hiz=0.7)
        t = besle(k, 10, t, 0.5)
        s, _, _ = limit_command(0.2, 0.0, 0.4, kopru=k, now=t)
        self.assertEqual(s, 0.4)

    def test_kopru_yoksa_eski_davranis(self):
        self.assertEqual(limit_command(0.3, 0.1, 0.6)[:2], (0.3, 0.1))


if __name__ == "__main__":
    unittest.main()
