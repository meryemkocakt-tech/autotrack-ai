"""Serit kaydirma (lane_offset) testleri - Esma."""
import math
import unittest

from lane_offset import LaneOffset, IDLE, GOING, HOLDING, RETURNING

W = 0.64


class TestRampa(unittest.TestCase):
    def setUp(self):
        self.o = LaneOffset(width=W, duration=1.5)

    def test_bastan_sifir(self):
        self.assertEqual(self.o.offset(0.0), 0.0)
        self.assertEqual(self.o.apply(0.05, 0.0), 0.05)
        self.assertFalse(self.o.active)

    def test_saga_gecis_yavas_baslar_hedefe_varir(self):
        self.assertTrue(self.o.start("sag", 10.0))
        self.assertAlmostEqual(self.o.offset(10.0), 0.0)
        self.assertLess(self.o.offset(10.1), 0.02)            # basta yavas
        self.assertAlmostEqual(self.o.offset(10.75), W / 2, places=6)   # yarida yari
        self.assertAlmostEqual(self.o.offset(11.5), W)
        self.assertEqual(self.o.state, HOLDING)
        self.assertTrue(self.o.in_side_lane)

    def test_rampa_tekduze_artar(self):
        self.o.start("sag", 0.0)
        prev = -1.0
        for i in range(0, 16):
            v = self.o.offset(i * 0.1)
            self.assertGreaterEqual(v, prev)
            prev = v

    def test_sola_gecis_eksi(self):
        self.o.start("sol", 0.0)
        self.assertAlmostEqual(self.o.offset(2.0), -W)

    def test_apply_hatayi_kaydirir(self):
        self.o.start("sag", 0.0)
        self.o.offset(2.0)
        self.assertAlmostEqual(self.o.apply(0.0, 2.0), W)    # PID saga dondurur

    def test_donus_sifira_iner_ve_biter(self):
        self.o.start("sag", 0.0)
        self.o.apply(0.0, 2.0)
        self.assertTrue(self.o.back(5.0))
        self.assertEqual(self.o.state, RETURNING)
        self.assertAlmostEqual(self.o.offset(5.75), W / 2, places=6)
        self.assertEqual(self.o.apply(0.03, 7.0), 0.03)       # bitti -> hata aynen
        self.assertEqual(self.o.state, IDLE)

    def test_yarida_geri_donus_bulundugu_yerden(self):
        self.o.start("sag", 0.0)
        mid = self.o.offset(0.75)
        self.o.back(0.75)
        self.assertAlmostEqual(self.o.offset(0.75), mid)      # sicrama yok
        self.assertLess(self.o.offset(1.5), mid)


class TestYenidenKilitlenme(unittest.TestCase):
    def test_yan_serite_kilitlenince_iki_kat_gitmez(self):
        o = LaneOffset(width=W, duration=1.0)
        o.start("sag", 0.0)
        o.offset(1.0)
        # arac iki seridin tam ortasinda: orijinal serit ortasi 32 cm solda
        e1 = o.apply(-0.32, 1.0)
        self.assertAlmostEqual(e1, -0.32 + W)
        # serit kodu yan seride kilitlendi: ayni konumda olcum +0,32
        e2 = o.apply(+0.32, 1.1)
        self.assertAlmostEqual(e2, e1)                        # PID'in gordugu hata degismedi
        self.assertEqual(o.relocks, 1)

    def test_donuste_geri_kilitlenme(self):
        o = LaneOffset(width=W, duration=1.0)
        o.start("sag", 0.0)
        o.offset(1.0)
        o.apply(-0.32, 1.0)
        o.apply(+0.32, 1.1)                                   # yan seride kilit
        o.apply(0.0, 2.0)
        o.back(3.0)
        o.offset(4.0)
        e1 = o.apply(+0.32, 4.0)
        e2 = o.apply(-0.32, 4.1)                              # orijinale geri kilit
        self.assertAlmostEqual(e1, e2)
        self.assertEqual(o.relocks, 2)
        self.assertEqual(o.apply(0.01, 4.2), 0.01)
        self.assertFalse(o.active)

    def test_kucuk_oynama_kilitlenme_sayilmaz(self):
        o = LaneOffset(width=W, duration=1.0)
        o.start("sag", 0.0)
        o.apply(0.00, 0.5)
        o.apply(0.12, 0.6)                                    # 12 cm zip: serit degil gurultu
        self.assertEqual(o.relocks, 0)


class TestGuvenlik(unittest.TestCase):
    def test_bozuk_yon_reddedilir(self):
        o = LaneOffset()
        self.assertFalse(o.start("yukari", 0.0))
        self.assertFalse(o.active)

    def test_ters_yone_dogrudan_gecilmez(self):
        o = LaneOffset()
        o.start("sag", 0.0)
        self.assertFalse(o.start("sol", 0.5))

    def test_ingilizce_ve_buyuk_harf(self):
        self.assertTrue(LaneOffset().start("RIGHT", 0.0))
        self.assertTrue(LaneOffset().start(" Sol ", 0.0))

    def test_bozuk_yanal_aynen(self):
        o = LaneOffset()
        o.start("sag", 0.0)
        self.assertIsNone(o.apply(None, 0.5))
        self.assertTrue(math.isnan(o.apply(float("nan"), 0.5)))

    def test_iptal(self):
        o = LaneOffset()
        o.start("sag", 0.0)
        o.cancel()
        self.assertFalse(o.active)
        self.assertEqual(o.apply(0.1, 1.0), 0.1)

    def test_kapaliyken_baslamaz(self):
        o = LaneOffset(enabled=False)
        self.assertFalse(o.start("sag", 0.0))

    def test_parametre_dogrulama(self):
        o = LaneOffset()
        self.assertFalse(o.set_params(width=float("nan")))
        self.assertFalse(o.set_params(duration=0))
        self.assertFalse(o.set_params(bilinmeyen=1))
        self.assertFalse(o.set_params(jump_tol=0.5))          # width/2'den buyuk
        self.assertTrue(o.set_params(width=0.65, duration=2.0))
        with self.assertRaises(ValueError):
            LaneOffset(width=-1)


class TestKapaliDongu(unittest.TestCase):
    """Gercek PIDController + bisiklet modeli: arac yan seride gecip geri gelir.
    Kamera yanal hatayi 40 cm onde olcer; PID ciktisi + = sol (aracin kurali)."""

    def surus(self, relock=False, hg=0.3, v=0.3):
        from pid_controller import PIDController
        pid = PIDController(Kp=1.5, Ki=0.05, Kd=0.1)
        o = LaneOffset(width=W, duration=2.0)
        y = yaw = x = 0.0
        L, dt = 0.35, 0.05
        x_in = x_back = x_out = None
        maxy = miny = 0.0
        o.start("sag", 0.0)
        for i in range(int(40 / dt)):
            t = i * dt
            if x_in is not None and x_back is None and x >= x_in + 0.5:
                o.back(t)
                x_back = x
            raw = -y - 0.40 * math.sin(yaw)          # serit ortasi - arac, + = sag
            if relock and y > W / 2:
                raw += W                              # serit kodu yan seridi olcuyor
            e = o.apply(raw, t) + hg * (-yaw)         # HEADING_GAIN x aci hatasi
            steer = -pid.compute(e, 2, t)             # simde + = saga donus
            steer = max(-0.26, min(0.31, steer))      # olculen direksiyon sinirlari
            yaw += v / L * math.tan(steer) * dt
            y += v * math.sin(yaw) * dt
            x += v * math.cos(yaw) * dt
            maxy = max(maxy, y)
            if x_back is not None:
                miny = min(miny, y)
            if x_in is None and abs(y - W) < 0.05 and abs(yaw) < 0.1:
                x_in = x
            if x_back is not None and x_out is None and abs(y) < 0.05 and abs(yaw) < 0.1:
                x_out = x
        return dict(maxy=maxy, miny=miny, y=y, x_in=x_in, x_back=x_back, x_out=x_out, o=o)

    def test_aci_kazanciyla_asmadan_yerlesir(self):
        r = self.surus(hg=0.3)
        self.assertLess(r["maxy"], 1.10 * W)          # yan seridi 6 cm'den fazla asmaz
        self.assertLess(r["x_in"], 2.5)               # 2,5 m icinde yerlesir
        self.assertLess(r["x_out"] - r["x_back"], 2.5)
        self.assertGreater(r["miny"], -0.06)          # donuste karsi seride tasmaz
        self.assertLess(abs(r["y"]), 0.05)
        self.assertFalse(r["o"].active)

    def test_kilitlenmeyle_de_ayni_sonuc(self):
        a = self.surus(hg=0.3)
        b = self.surus(hg=0.3, relock=True)
        self.assertAlmostEqual(a["maxy"], b["maxy"], places=3)
        self.assertAlmostEqual(a["y"], b["y"], places=3)
        self.assertGreaterEqual(b["o"].relocks, 2)

    def test_aci_kazanci_yokken_asim_var(self):
        """Belgelenen bulgu: HEADING_GAIN 0 ile hedef %20'den fazla asilir."""
        r = self.surus(hg=0.0)
        self.assertGreater(r["maxy"], 1.20 * W)
        self.assertGreater(r["x_in"], 3.0)


if __name__ == "__main__":
    unittest.main()
