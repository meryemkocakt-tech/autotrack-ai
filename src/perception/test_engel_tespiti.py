"""engel_tespiti.py testleri (LiDAR taramasi elle uretilir, ROS gerekmez).

Aracin onu LiDAR'in pi acisinda (ters takili). Nokta (x ileri, y sol) arac ekseninde verilir,
LiDAR acisina cevrilir.
"""
import importlib
import math
import unittest

import numpy as np

import engel_tespiti as E

N = 720
AMIN = -math.pi
INC = 2 * math.pi / N


def tarama(noktalar, arka_plan=8.0):
    """noktalar: [(x, y), ...] arac ekseninde (m). Her nokta en yakin isina yazilir."""
    r = np.full(N, arka_plan, np.float32)
    for x, y in noktalar:
        a_arac = math.atan2(y, x)
        a_lidar = a_arac + E.ON_ACI_RAD
        i = int(round(((a_lidar - AMIN) % (2 * math.pi)) / INC)) % N
        r[i] = min(r[i], math.hypot(x, y))
    return list(r)


def kutu(x0, y0, en=0.30, boy=0.30):
    """Arac eksenindeki kutunun on yuzu + yan yuzleri (yogun nokta)."""
    pts = []
    for y in np.linspace(y0 - en / 2, y0 + en / 2, 25):
        pts.append((x0, y))
    for x in np.linspace(x0, x0 + boy, 10):
        pts.append((x, y0 - en / 2))
        pts.append((x, y0 + en / 2))
    return pts


class Temel(unittest.TestCase):
    def setUp(self):
        importlib.reload(E)              # ayarlari ve gecmisi sifirla

    def olc(self, pts, n=3):
        for _ in range(n):
            out = E.engel_bul(tarama(pts), AMIN, INC)
        return out

    def test_bos_yol(self):
        d, ok, yan = self.olc([])
        self.assertEqual(d, E.YOK_MESAFE_M)
        self.assertTrue(ok)
        self.assertTrue(yan)

    def test_onde_kutu_mesafesi(self):
        d, ok, _ = self.olc(kutu(1.20, 0.0))
        self.assertAlmostEqual(d, 1.20, delta=0.03)
        self.assertTrue(ok)

    def test_komsu_seritteki_kutu_onde_sayilmaz(self):
        d, _, _ = self.olc(kutu(1.0, -0.64))
        self.assertEqual(d, E.YOK_MESAFE_M)

    def test_yan_serit_sagda(self):
        """Pistte yan serit SAGDA (y<0): sagdaki kutu yan seridi doldurur, soldaki doldurmaz."""
        self.assertEqual(E.YAN_TARAF, "sag")
        _, _, yan_sag_dolu = self.olc(kutu(0.6, -0.64))
        self.assertFalse(yan_sag_dolu)
        importlib.reload(E)
        _, _, yan_sol_dolu = self.olc(kutu(0.6, +0.64))
        self.assertTrue(yan_sol_dolu)

    def test_onumuzdeki_kutu_yan_seridi_doldurmaz(self):
        _, _, yan = self.olc(kutu(1.0, 0.0))
        self.assertTrue(yan)

    def test_yan_taraf_sol_ayari(self):
        E.ayarla(yan_taraf="sol")
        _, _, yan = self.olc(kutu(0.6, +0.64))
        self.assertFalse(yan)

    def test_ayarla_bilinmeyen_ve_gecersiz(self):
        with self.assertRaises(KeyError):
            E.ayarla(yokboyle=1)
        with self.assertRaises(ValueError):
            E.ayarla(yan_taraf="ust")

    def test_ayarla_sayi(self):
        E.ayarla(x_min_m=0.25, MAX_BAKIS_M=2)
        self.assertEqual(E.X_MIN_M, 0.25)
        self.assertIsInstance(E.MAX_BAKIS_M, float)

    def test_dingil_mesafesi_olculen(self):
        self.assertAlmostEqual(E.TEKER_ARASI_M, 0.35)

    def test_tek_tarama_hayaleti_yok_sayilir(self):
        for _ in range(3):
            E.engel_bul(tarama([]), AMIN, INC)
        d, _, _ = E.engel_bul(tarama(kutu(0.4, 0.0)), AMIN, INC)
        self.assertEqual(d, E.YOK_MESAFE_M)

    def test_virajda_dis_duvar_engel_degil(self):
        # saga donerken (direksiyon -0.25) tam ondeki 1,2 m'deki duvar koridor disinda kalir
        E.direksiyon_guncelle(-0.25, 0.3)
        d, _, _ = self.olc([(1.2, y) for y in np.linspace(0.05, 0.4, 20)])
        self.assertGreater(d, 1.5)

    def zikzak(self, sure=3.0, genlik=0.2, periyot=1.2, hz=20):
        """Duz yolda zikzak: direksiyon +-genlik arasinda salinir (26 Kasim pist)."""
        for i in range(int(sure * hz)):
            t = 100.0 + i / hz
            E.direksiyon_guncelle(genlik * math.sin(2 * math.pi * t / periyot), 0.3, t=t)
        return t

    def test_zikzakta_ondeki_kutu_erken_gorulur(self):
        """26 Kasim: zikzak yaparken kutu ~0,5 m'de goruluyordu, arac carpti."""
        for uzak in (0.9, 1.4, 2.0):
            importlib.reload(E)
            self.zikzak()
            E.direksiyon_guncelle(0.2, 0.3, t=103.05)   # en kotu an: direksiyon tam kirik
            d, _, _ = self.olc(kutu(uzak, 0.0))
            self.assertAlmostEqual(d, uzak, delta=0.05, msg=uzak)

    def test_yakin_kutu_direksiyon_kirikken_de_gorulur(self):
        E.direksiyon_guncelle(-0.3, 0.3, t=0.0)          # tek olcum: suzme yok, tam kirik
        d, _, _ = self.olc(kutu(0.7, 0.0))
        self.assertAlmostEqual(d, 0.7, delta=0.05)

    def test_virajda_surekli_direksiyonla_koridor_bukulur(self):
        for i in range(40):                              # 2 sn saga kirik (viraj)
            E.direksiyon_guncelle(-0.25, 0.3, t=200.0 + i / 20)
        self.assertLess(E._DIR['aci'], -0.2)
        d, _, _ = self.olc([(1.2, y) for y in np.linspace(0.05, 0.4, 20)])
        self.assertGreater(d, 1.5)                       # dis duvar engel degil


if __name__ == "__main__":
    unittest.main()


class YakinEngel29Kasim(unittest.TestCase):
    """26-27 Kasim: engel yaklasinca LiDAR'da kayboluyor, mesafe 0,5'ten 1,5-2 m'ye
    zipliyor ve arac tekrar kalkiyordu."""

    def setUp(self):
        importlib.reload(E)

    def olc(self, r, n=1):
        for _ in range(n):
            out = E.engel_bul(r, AMIN, INC)
        return out[0]

    def test_tampona_yakin_engel_atilmaz(self):
        # LiDAR'dan 10 cm onde (tamponun dibinde) kutu: eskiden < 20 cm diye atiliyordu
        self.assertAlmostEqual(self.olc(tarama(kutu(0.10, 0.0)), 3), 0.10, delta=0.02)

    def test_aracin_kendi_govdesi_atilir(self):
        # kayitlarda govde LiDAR'in arkasinda: x -0,05..-0,14, |y| < 0,07
        govde = [(-0.12, 0.0), (-0.13, 0.04), (-0.13, -0.04), (-0.09, 0.06)] * 5
        d, _, yan_bos = E.engel_bul(tarama(govde), AMIN, INC)
        self.assertEqual(d, E.YOK_MESAFE_M)
        self.assertTrue(yan_bos)

    def test_onde_isinlar_bosalinca_uzak_denmez(self):
        self.assertAlmostEqual(self.olc(tarama(kutu(0.30, 0.0)), 3), 0.30, delta=0.02)
        r = np.array(tarama([]), np.float32)
        a = AMIN + np.arange(N) * INC - E.ON_ACI_RAD
        a = (a + math.pi) % (2 * math.pi) - math.pi
        r[np.abs(a) < math.radians(15)] = np.inf          # on +-15 derece bos (~%50)
        for _ in range(10):                                 # 1 sn boyunca hep bos
            self.assertLess(self.olc(list(r)), 0.5)

    def test_tek_iki_tarama_zipama_yok_sayilir(self):
        self.assertAlmostEqual(self.olc(tarama(kutu(0.50, 0.0)), 3), 0.50, delta=0.02)
        uzak = tarama(kutu(1.60, 0.0))
        # ortanca (3 tarama) 1 tarama, zipama onayi ZIPLAMA_ONAY tarama geciktirir
        for _ in range(E.ZIPLAMA_ONAY):                     # ~0,5 sn uzak gorunse de...
            self.assertLess(self.olc(uzak), 0.6)            # ...hala yakin
        self.assertAlmostEqual(self.olc(uzak), 1.60, delta=0.02)   # sonra kabul

    def test_ara_tarama_yakinsa_sayac_sifirlanir(self):
        yakin, uzak = tarama(kutu(0.50, 0.0)), tarama(kutu(1.60, 0.0))
        self.olc(yakin, 3)
        for _ in range(3):
            self.olc(uzak)
        self.olc(yakin, 3)                                  # engel geri geldi
        for _ in range(E.ZIPLAMA_ONAY - 1):
            self.assertLess(self.olc(uzak), 0.6)

    def test_uzaktaki_engel_hemen_kaybolabilir(self):
        # 0,8 m'deki (yakin degil) engelin kaybolmasi eskisi gibi hemen kabul edilir
        self.olc(tarama(kutu(0.80, 0.0)), 3)
        self.assertEqual(self.olc(tarama([]), 3), E.YOK_MESAFE_M)

    def test_acik_yol_bos_isin_esigini_gecmez(self):
        r = E.engel_bul(tarama([]), AMIN, INC)
        self.assertEqual(r[0], E.YOK_MESAFE_M)

    def test_ayarlar_yamldan(self):
        E.ayarla(ziplama_onay=3, bos_oran_esik=0.3, govde_on_x_m=0.04)
        self.assertEqual((E.ZIPLAMA_ONAY, E.BOS_ORAN_ESIK, E.GOVDE_ON_X_M), (3, 0.3, 0.04))
