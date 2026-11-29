"""Kusbakisi serit takibi testleri.

Sentetik goruntuler: zemin cm olceginde cizilir, kalibrasyonla (H_ZEMIN) kamera goruntusune
cevrilir; boylece gercek kameradaki perspektif aynen olusur. Ayrica 23 Kasim pist kareleri
varsa (src/perception/ornek_kareler/) onlar da denenir.
"""
import math
import os
import unittest

import cv2
import numpy as np

import serit_kusbakisi as K

PXC = 4.0                       # sentetik zemin cozunurlugu (px/cm)
GX0, GX1, GY0, GY1 = -130.0, 130.0, 5.0, 260.0
GW, GH = int((GX1 - GX0) * PXC), int((GY1 - GY0) * PXC)
SERIT = 65.0
BANT = 5.5
HERE = os.path.dirname(os.path.abspath(__file__))


def _g(x, y):
    """zemin cm -> sentetik zemin pikseli"""
    return (x - GX0) * PXC, (GY1 - y) * PXC


def zemin(merkez_cm=0.0, aci_rad=0.0, cizgiler=("sol", "sag"), egri_r=None, yan_serit=False,
          zebra=False, leke=None, seed=0):
    """Arac (0,0)'da ileri bakarken serit merkezi aracin merkez_cm SAGINDA (+)."""
    rnd = np.random.default_rng(seed)
    img = np.full((GH, GW, 3), 120, np.uint8)
    img = (img.astype(np.int16) + rnd.integers(-12, 12, (GH, GW, 1))).clip(0, 255).astype(np.uint8)

    def serit_x(y, ofs):
        x = merkez_cm + ofs + math.tan(aci_rad) * y
        if egri_r:                                   # saga donen viraj (+R)
            x += egri_r - math.copysign(math.sqrt(max(0.0, egri_r ** 2 - y ** 2)), egri_r)
        return x

    ys = np.arange(GY0, GY1, 1.0)
    ofsler = []
    if "sol" in cizgiler:
        ofsler.append(-SERIT / 2)
    if "sag" in cizgiler:
        ofsler.append(SERIT / 2)
    if yan_serit:
        ofsler.append(SERIT / 2 + SERIT)
    for ofs in ofsler:
        pts = np.array([_g(serit_x(y, ofs), y) for y in ys], np.int32)
        cv2.polylines(img, [pts], False, (235, 235, 235), int(BANT * PXC))
    if zebra:
        for k in range(6):
            x = merkez_cm - 22 + k * 9
            p1, p2 = _g(x, 80), _g(x, 115)
            cv2.line(img, (int(p1[0]), int(p1[1])), (int(p2[0]), int(p2[1])), (235, 235, 235), int(6 * PXC))
    if leke is not None:
        x, y, r = leke
        cx, cy = _g(x, y)
        for _ in range(40):
            a, d = rnd.uniform(0, 2 * math.pi), rnd.uniform(0, r)
            cv2.circle(img, (int(cx + d * PXC * math.cos(a)), int(cy + d * PXC * math.sin(a))),
                       int(rnd.uniform(1, 3) * PXC), (215, 215, 215), -1)
    return img


def kameraya(z):
    """Sentetik zemin -> 896x512 kamera goruntusu."""
    g = np.array([[1 / PXC, 0, GX0], [0, -1 / PXC, GY1], [0, 0, 1]], np.float64)  # px -> cm
    m = K.H_ZEMIN @ np.eye(3)
    m = np.linalg.inv(m)                     # cm -> kamera px
    cam = m @ g                              # zemin px -> kamera px
    out = cv2.warpPerspective(z, cam, K.KALIB_BOYUT, flags=cv2.INTER_LINEAR,
                              borderMode=cv2.BORDER_CONSTANT, borderValue=(170, 170, 170))
    return out


def beklenen_lat(merkez_cm):
    """Arac merkezin solunda/saginda; sapma (+) arac SAGDA = merkez solda."""
    return float(np.polyval(K.DUZELTME, -merkez_cm)) / 100.0


class TestTemel(unittest.TestCase):
    def setUp(self):
        self.t = K.SeritTakip()

    def olc(self, img):
        return K.olc(img, self.t)

    def test_ortada_duz(self):
        lat, aci, n = self.olc(kameraya(zemin(0.0)))
        self.assertEqual(n, 2)
        self.assertAlmostEqual(lat, beklenen_lat(0.0), delta=0.02)
        self.assertLess(abs(math.degrees(aci)), 3)

    def test_kaymis(self):
        for m in (-12.0, 8.0, 15.0):
            t = K.SeritTakip()
            lat, _, n = K.olc(kameraya(zemin(m)), t)
            self.assertEqual(n, 2, m)
            self.assertAlmostEqual(lat, beklenen_lat(m), delta=0.025, msg=m)

    def test_saga_viraj_aci_arti(self):
        lat, aci, n = self.olc(kameraya(zemin(0.0, egri_r=140.0)))
        self.assertGreaterEqual(n, 1)
        self.assertGreater(aci, 0.1)                      # serit ileride saga donuyor

    def test_sola_viraj_aci_eksi(self):
        _, aci, _ = self.olc(kameraya(zemin(0.0, egri_r=-140.0)))
        self.assertLess(aci, -0.1)


class TestKarisikSahne(unittest.TestCase):
    def test_zebra_yaniltmaz(self):
        t = K.SeritTakip()
        temiz = K.olc(kameraya(zemin(3.0)), t)
        zebra = K.olc(kameraya(zemin(3.0, zebra=True)), t)
        self.assertEqual(zebra[2], 2)
        self.assertAlmostEqual(zebra[0], temiz[0], delta=0.02)

    def test_zebra_ilk_karede_de_yaniltmaz(self):
        lat, _, n = K.olc(kameraya(zemin(0.0, zebra=True)), K.SeritTakip())
        self.assertEqual(n, 2)
        self.assertAlmostEqual(lat, beklenen_lat(0.0), delta=0.025)

    def test_yan_serit_kendi_seridini_karistirmaz(self):
        lat, _, n = K.olc(kameraya(zemin(0.0, yan_serit=True)), K.SeritTakip())
        self.assertEqual(n, 2)
        self.assertAlmostEqual(lat, beklenen_lat(0.0), delta=0.025)

    def test_leke_cizgi_sanilmaz(self):
        lat, _, n = K.olc(kameraya(zemin(0.0, leke=(-20.0, 60.0, 14.0))), K.SeritTakip())
        self.assertEqual(n, 2)
        self.assertAlmostEqual(lat, beklenen_lat(0.0), delta=0.03)


class TestTakip(unittest.TestCase):
    def test_tek_cizgide_taraf_karismaz(self):
        """2. viraj sorunu: ic (sag) cizgi kaybolunca kalan sol cizgi SAG sanilmamali."""
        t = K.SeritTakip()
        K.olc(kameraya(zemin(5.0)), t)
        for m in (5.0, 7.0, 9.0, 11.0):
            lat, _, n = K.olc(kameraya(zemin(m, cizgiler=("sol",))), t)
            self.assertEqual(n, 1)
            self.assertAlmostEqual(lat, beklenen_lat(m), delta=0.03, msg=m)

    def test_sadece_sag_cizgi(self):
        t = K.SeritTakip()
        K.olc(kameraya(zemin(-4.0)), t)
        lat, _, n = K.olc(kameraya(zemin(-4.0, cizgiler=("sag",))), t)
        self.assertEqual(n, 1)
        self.assertAlmostEqual(lat, beklenen_lat(-4.0), delta=0.03)

    def test_takip_yokken_tek_cizgi_konumundan(self):
        # hafiza yok: cizgi aracin solunda -> sol cizgi
        lat, _, n = K.olc(kameraya(zemin(0.0, cizgiler=("sol",))), K.SeritTakip())
        self.assertEqual(n, 1)
        self.assertAlmostEqual(lat, beklenen_lat(0.0), delta=0.03)

    def test_serit_yok(self):
        t = K.SeritTakip()
        bos = kameraya(zemin(0.0, cizgiler=()))
        self.assertEqual(K.olc(bos, t), (0.0, 0.0, 0))

    def test_uzun_kayipta_unutur(self):
        t = K.SeritTakip()
        K.olc(kameraya(zemin(0.0)), t)
        bos = kameraya(zemin(0.0, cizgiler=()))
        for _ in range(K.AYAR["unut_kare"] + 2):
            K.olc(bos, t)
        self.assertIsNone(t.sol)

    def test_tek_karelik_ziplama_reddedilir(self):
        t = K.SeritTakip()
        for _ in range(3):
            a = K.olc(kameraya(zemin(0.0)), t)
        b = K.olc(kameraya(zemin(30.0)), t)        # bir karede 30 cm atlama
        self.assertAlmostEqual(b[0], a[0], delta=0.01)


class TestSeritDegisimi(unittest.TestCase):
    """26 Kasim: bozuk yolda sag serite gecerken cizgi aracin altindan gecince serit kayboluyordu."""

    def gecis(self, degisim, adim=4.0, aci_max=0.4, hedef=-64.0):
        t = K.SeritTakip()
        t.serit_degisimi = degisim
        git = list(np.arange(0, hedef - 0.1, -adim))
        don = list(np.arange(hedef, 0.1, adim))
        ms = git + [hedef] * 8 + don
        acilar = ([-aci_max * math.sin(math.pi * i / len(git)) for i in range(len(git))] + [0] * 8
                  + [aci_max * math.sin(math.pi * i / len(don)) for i in range(len(don))])
        n = []
        for i, (m, a) in enumerate(zip(ms, acilar)):
            n.append(K.olc(kameraya(zemin(m, aci_rad=a, yan_serit=True, seed=i)), t)[2])
        return n

    def test_serit_degisiminde_serit_kaybolmaz(self):
        n = self.gecis(True)
        art_arda, en_uzun = 0, 0
        for x in n:
            art_arda = art_arda + 1 if x == 0 else 0
            en_uzun = max(en_uzun, art_arda)
        self.assertLessEqual(en_uzun, 2)               # 15 fps'te ~0,15 sn; durma 1,5 sn'de
        self.assertLessEqual(n.count(1), 3)

    def test_degisim_modu_tek_cizgiyi_azaltir(self):
        self.assertLess(self.gecis(True).count(1), self.gecis(False).count(1))


class TestGercekKareler(unittest.TestCase):
    """23 Kasim pistinden kareler (varsa)."""
    KLASOR = os.path.join(HERE, "ornek_kareler")

    def oku(self, ad):
        p = os.path.join(self.KLASOR, ad)
        if not os.path.exists(p):
            self.skipTest("kare yok: %s" % ad)
        return cv2.imread(p)

    def test_duz_ortada(self):
        lat, aci, n = K.olc(self.oku("kare1_duz.png"), K.SeritTakip())
        self.assertEqual(n, 2)
        self.assertLess(abs(lat), 0.03)
        self.assertLess(abs(math.degrees(aci)), 5)

    def test_zebra(self):
        lat, _, n = K.olc(self.oku("kare5_zebra.png"), K.SeritTakip())
        self.assertEqual(n, 2)
        self.assertLess(abs(lat), 0.03)

    def test_yan_serit_basi(self):
        t = K.SeritTakip()
        K.olc(self.oku("kare3_yan_serit.png"), t)
        self.assertTrue(55 <= t.genislik <= 75)      # kendi seridi (yan serit degil)

    def test_saga_viraj_aci_arti(self):
        for ad in ("kare2_viraj2_giris.png", "kare4_viraj2_orta.png"):
            lat, aci, n = K.olc(self.oku(ad), K.SeritTakip())
            self.assertEqual(n, 2, ad)
            self.assertGreater(aci, 0.2, ad)

    def test_tavan_lambasi_parlamasi_cizgi_sayilmaz(self):
        """26 Kasim pist: aracin onundeki parlama cizgi sanilip zikzak yaptiriyordu."""
        for ad in ("kare6_parlama_16s.jpg", "kare7_parlama_18s.jpg"):
            t = K.SeritTakip()
            K.olc(self.oku(ad), t)
            for x in (t.sol, t.sag):
                if x is not None:
                    self.assertGreaterEqual(abs(x), K.AYAR["orta_yasak_cm"], ad)

    def test_bozuk_yol_gorulur(self):
        """26 Kasim: siyah parcalar (bozuk yol / yol calismasi) 1 m'de belirgin."""
        t = K.SeritTakip()
        K.olc(self.oku("kare8_bozuk_yol_100cm.png"), t)
        self.assertGreater(K.bozuk_oran(t), 2 * K.AYAR["bozuk_esik"])

    def test_normal_pistte_bozuk_yol_yok(self):
        for ad in ("kare1_duz.png", "kare2_viraj2_giris.png", "kare3_yan_serit.png",
                   "kare4_viraj2_orta.png", "kare5_zebra.png", "kare6_parlama_16s.jpg",
                   "kare7_parlama_18s.jpg"):
            t = K.SeritTakip()
            K.olc(self.oku(ad), t)
            self.assertLess(K.bozuk_oran(t), K.AYAR["bozuk_esik"], ad)

    def test_bozuk_yol_onayi_ust_uste_kare_ister(self):
        b = K.BozukYol()
        sonuc = [b.guncelle(x) for x in (10, 10, 0, 10, 10, 10)]
        self.assertEqual(sonuc, [False, False, False, False, False, True])


if __name__ == "__main__":
    unittest.main()
