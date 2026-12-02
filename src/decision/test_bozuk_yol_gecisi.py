"""
Bozuk yol gecisi testleri (ROS gerektirmez). Calistirmak icin (bu klasorde):
    python3 test_bozuk_yol_gecisi.py
"""

import math
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "control"))
sys.path.insert(0, os.path.join(HERE, "..", "common"))

from bozuk_yol_gecisi import (BozukYolGecisi, BEKLIYOR, SAGA_GECIS, YAN_SERITTE,  # noqa: E402
                              DONUS, OTURMA)
from decision_core import DecisionCore                                     # noqa: E402
from state_machine import DecisionFSM, Detection, AVOID_OBSTACLE, DRIVE    # noqa: E402

DT = 0.05            # karar dugumu 20 Hz


def yeni(**p):
    ayar = {"enabled": True}
    ayar.update(p)
    return BozukYolGecisi(ayar, {"width": 0.64})


def surus(g, t0, t1, hiz=0.86, bozuk=None, sag=True, gidebilir=True, dir_fn=None):
    """t0..t1 arasi adim at; direksiyonu dir_fn(g) verir (yoksa hatanin tersi)."""
    out, t = [], t0
    while t < t1 - 1e-9:
        g.on_odom(t, hiz)
        if sag:
            g.on_right_lane(t, True)
        if bozuk is not None:
            g.on_road_damage(t, bozuk(t))
        sebep = g.adim(t, gidebilir, hiz > 0)
        if g.aktif:
            g.komut(dir_fn(g) if dir_fn else max(-0.34, min(0.34, -1.2 * g.hata(0.0, t))))
        out.append((t, sebep, g.durum))
        t = round(t + DT, 6)
    return out


class TestBozukYolGecisi(unittest.TestCase):

    def test_01_kapaliyken_hic_baslamaz(self):
        g = BozukYolGecisi({"enabled": False})
        r = surus(g, 0, 3, bozuk=lambda t: True)
        self.assertTrue(all(s is None for _, s, _ in r))
        self.assertEqual(g.hata(0.1, 3.0), 0.1)

    def test_02_bozuk_yol_gorulunce_saga_gecer(self):
        g = yeni()
        r = surus(g, 0, 0.6, bozuk=lambda t: t >= 0.2)
        self.assertIsNone(r[0][1])
        self.assertIn("yan seride geciliyor", r[-1][1])
        self.assertGreater(g.kayma_m, 0.0)

    def test_03_sag_serit_yoksa_gecmez(self):
        g = yeni()
        r = surus(g, 0, 2, bozuk=lambda t: True, sag=False)
        self.assertTrue(all(s is None for _, s, _ in r))

    def test_04_sag_serit_sarti_kapatilabilir(self):
        g = yeni(sag_serit_sart=False)
        r = surus(g, 0, 0.3, bozuk=lambda t: True, sag=False)
        self.assertIsNotNone(r[-1][1])

    def test_05_asamalar_sirayla_ve_mesafeyle(self):
        g = yeni(gecis_mesafe_m=1.6, donus_mesafe_m=2.2, donus_gecis_mesafe_m=1.6,
                 oturma_max_m=1.2)
        r = surus(g, 0, 8, bozuk=lambda t: t < 0.3)
        durumlar = []
        for _, _, d in r:
            if not durumlar or durumlar[-1] != d:
                durumlar.append(d)
        self.assertEqual(durumlar, [SAGA_GECIS, YAN_SERITTE, DONUS, OTURMA, BEKLIYOR])
        t_bas = next(t for t, _, d in r if d == SAGA_GECIS)
        t_donus = next(t for t, _, d in r if d == DONUS)
        self.assertAlmostEqual(t_donus - t_bas, 2.2 / 0.86, delta=0.1)

    def test_06_serit_oturunca_erken_biter(self):
        g = yeni(oturma_max_m=5.0)
        surus(g, 0, 0.1, bozuk=lambda t: True)
        t = 0.1
        while g.durum != OTURMA and t < 10:
            surus(g, t, t + DT)
            t = round(t + DT, 6)
        self.assertEqual(g.durum, OTURMA)
        for _ in range(3):                       # 3 olcum: 2 cizgi, ortada
            g.on_lane(t, 0.05, 2)
        surus(g, t, t + DT)
        self.assertEqual(g.durum, BEKLIYOR)

    def test_07_serit_oturmazsa_oturma_max_sonra_biter(self):
        g = yeni(oturma_max_m=1.0)
        surus(g, 0, 0.1, bozuk=lambda t: True)
        t = 0.1
        while g.durum != OTURMA and t < 10:
            surus(g, t, t + DT)
            t = round(t + DT, 6)
        s0 = g.s
        g.on_lane(t, 0.40, 1)                     # cebin cizgisine kilitli
        while g.durum == OTURMA and t < 20:
            surus(g, t, t + DT)
            t = round(t + DT, 6)
        self.assertEqual(g.durum, BEKLIYOR)
        self.assertGreater(g.s - s0, 0.95)

    def test_07b_cepteyken_serit_ortada_gorunse_de_bitmez(self):
        """30 Kasim: gecis arac hala cepteyken bitiyordu. Cepte serit kodu cebin iki
        cizgisini 'ortada' gorebilir; konum tahmini cepten cikildigini soylemeden bitmemeli."""
        g = yeni(oturma_max_m=1.0)
        surus(g, 0, 0.1, bozuk=lambda t: True)
        t = 0.1
        while g.durum != OTURMA and t < 10:
            surus(g, t, t + DT)
            t = round(t + DT, 6)
        g.y, g.psi = 0.60, 0.0                      # arac hala cepte, duz
        for _ in range(5):
            g.on_lane(t, 0.02, 2)                   # cebin cizgileri ortada
        surus(g, t, t + 1.5, dir_fn=lambda g: 0.0)  # oturma_max'i da gec
        self.assertEqual(g.durum, OTURMA)
        g.y = 0.05                                  # cepten cikti
        for _ in range(3):
            g.on_lane(t, 0.02, 2)
        surus(g, t + 1.5, t + 1.5 + DT, dir_fn=lambda g: 0.0)
        self.assertEqual(g.durum, BEKLIYOR)

    def test_08_bittikten_sonra_ayni_yamalar_tekrar_tetiklemez(self):
        g = yeni(bekleme_mesafe_m=3.0)
        r = surus(g, 0, 10, bozuk=lambda t: t < 0.3)
        self.assertEqual(r[-1][2], BEKLIYOR)
        t_bitis = next(t for t, _, d in reversed(r) if d == OTURMA) + DT
        r = surus(g, 10, t_bitis + 2.8 / 0.86, bozuk=lambda t: True)
        self.assertTrue(all(s is None for _, s, _ in r))
        r = surus(g, t_bitis + 2.8 / 0.86, t_bitis + 4.0, bozuk=lambda t: True)
        self.assertTrue(any(s is not None for _, s, _ in r))

    def test_09_dururken_yol_ve_konum_degismez(self):
        g = yeni()
        surus(g, 0, 1, bozuk=lambda t: t < 0.3)
        s, y = g.s, g.y
        surus(g, 1, 4, hiz=0.0)                      # 3 sn dur (ornek: levha)
        self.assertAlmostEqual(g.s, s, places=6)
        self.assertAlmostEqual(g.y, y, places=6)
        self.assertNotEqual(g.durum, BEKLIYOR)

    def test_10_uzun_durusta_iptal(self):
        g = yeni()
        surus(g, 0, 1, bozuk=lambda t: t < 0.3)
        surus(g, 1, 7, hiz=0.0)
        self.assertEqual(g.durum, BEKLIYOR)
        self.assertEqual(g.hata(0.05, 7.0), 0.05)

    def test_11_odometri_duruyor_derse_baslamaz(self):
        g = yeni()
        r = surus(g, 0, 1, hiz=0.0, bozuk=lambda t: True)
        self.assertTrue(all(s is None for _, s, _ in r))

    def test_12_gecis_sirasinda_serit_olcumu_kullanilmaz(self):
        g = yeni()
        surus(g, 0, 0.8, bozuk=lambda t: t < 0.3)
        self.assertEqual(g.hata(0.0, 0.8), g.hata(-0.5, 0.8))   # cizgi zipladi: hata ayni

    def test_13_konum_tahmini_bisiklet_modeli(self):
        g = yeni()
        surus(g, 0, 0.1, bozuk=lambda t: True)
        y0, psi0, s0 = g.y, g.psi, g.s
        surus(g, 0.1, 1.1, dir_fn=lambda g: -0.2)    # 1 sn saga 0,2 rad
        R = 0.35 / math.tan(0.2)
        ds = g.s - s0
        self.assertAlmostEqual(g.psi - psi0, ds / R, delta=0.04)
        self.assertGreater(g.y - y0, 0.0)

    def test_14_tabela_tetigi_kapaliyken_yok_acikken_var(self):
        tabela = [Detection("sign_road_work", 0.9, 600, 200, 30, 40)]
        g = yeni()
        g.on_detections(0.0, tabela)
        self.assertTrue(all(s is None for _, s, _ in surus(g, 0, 0.3)))
        g = yeni(tabela_tetik=True)
        g.on_detections(0.0, tabela)
        g.on_detections(0.05, tabela)
        r = surus(g, 0, 0.1)
        self.assertIn("yol calismasi", r[-1][1])
        uzak = yeni(tabela_tetik=True)
        uzak.on_detections(0.0, [Detection("sign_road_work", 0.9, 600, 200, 10, 12)])
        self.assertTrue(all(s is None for _, s, _ in surus(uzak, 0, 0.3)))

    def test_15_gecersiz_ayar_reddedilir(self):
        with self.assertRaises(ValueError):
            BozukYolGecisi({"donus_mesafe": 2.0})
        with self.assertRaises(ValueError):
            BozukYolGecisi({"donus_mesafe_m": -1})


class _SabitPID:
    def __init__(self):
        self.son = None

    def compute(self, error, lines, t, integrate=True):
        self.son = error
        return 0.0 if error is None else max(-0.34, min(0.34, -1.2 * error))

    def reset(self):
        pass


class TestKararMotoruIle(unittest.TestCase):

    def _core(self, enabled=True):
        pid = _SabitPID()
        core = DecisionCore(pid, DecisionFSM(), {"REQUIRE_OBSTACLE": False},
                            bozuk_yol=BozukYolGecisi({"enabled": enabled}, {"width": 0.64}))
        return core, pid

    def _calistir(self, core, t0, t1, bozuk, cizgi=2):
        out, t = [], t0
        while t < t1 - 1e-9:
            core.on_lane(t, 0.0, 0.0, cizgi)
            core.on_obstacle(t, 10.0, True, True)
            core.on_odom(t, 0.86)
            core.on_right_lane(t, True)
            core.on_road_damage(t, bozuk(t))
            out.append(core.step(t))
            t = round(t + DT, 6)
        return out

    def test_16_kapaliyken_karar_motoru_eskisi_gibi(self):
        core, pid = self._core(enabled=False)
        core.on_joy(0.0, False, True)
        cmds = self._calistir(core, 0, 3, lambda t: True)
        self.assertTrue(all(c.state != AVOID_OBSTACLE for c in cmds))
        self.assertEqual(pid.son, 0.0)

    def test_17_aciksa_saga_gecer_ve_doner(self):
        core, pid = self._core(enabled=True)
        core.on_joy(0.0, False, True)
        cmds = self._calistir(core, 0, 1, lambda t: t >= 0.3)
        self.assertEqual(cmds[0].state, DRIVE)
        self.assertEqual(cmds[-1].state, AVOID_OBSTACLE)
        self.assertIn("bozuk yol", cmds[-1].reasons[0])
        self.assertLess(min(c.steering for c in cmds), 0.0)          # eksi = saga
        cmds = self._calistir(core, 1, 12, lambda t: False)
        self.assertEqual(cmds[-1].state, DRIVE)

    def test_18_cep_girisinde_cizgi_kaybi_durdurmaz(self):
        """30 Kasim t=379: cizgiler kayboldu, arac durdu. Gecis sirasinda durmamali."""
        core, _ = self._core(enabled=True)
        core.on_joy(0.0, False, True)
        self._calistir(core, 0, 0.5, lambda t: t >= 0.3)
        cmds = self._calistir(core, 0.5, 3.0, lambda t: False, cizgi=0)
        self.assertTrue(all(c.speed and c.speed > 0 for c in cmds))
        self.assertTrue(all(c.state == AVOID_OBSTACLE for c in cmds))


class TestKapaliDongu(unittest.TestCase):
    """Esma'nin PID'i + bisiklet modeli: arac yamanin yanindan gecip seride donuyor mu."""

    def _sim(self, hiz=0.86, servo=1.0, gecikme=0.1, bitis=None):
        from autotrack_config import load_config
        from pid_controller import PIDController
        cfg = load_config()
        pid = PIDController(**cfg["pid"])
        g = BozukYolGecisi(dict(cfg["bozuk_yol_gecisi"], enabled=True), cfg["lane_offset"])
        x = y = yaw = 0.0
        t, gecmis, iz = 0.0, [], []
        while x < 6.0:
            g.on_odom(t, hiz)
            g.on_right_lane(t, True)
            g.on_road_damage(t, x < 0.3)
            # serit kodu aracin bulundugu seridi olcer: cebe yakinsa cebin ortasina gore
            g.on_lane(t, (0.64 - y) if y > 0.32 else -y, 2)
            onceki = g.durum
            g.adim(t, True, True)
            if bitis is not None and onceki != BEKLIYOR and g.durum == BEKLIYOR:
                bitis.append((x, y))
            e = g.hata(-y, t)                      # gecis disinda: serit olcumu
            st = max(-0.34, min(0.34, pid.compute(e, 2, t) + g.ileri_besleme()))
            g.komut(st)
            gecmis.append(st)
            st_gercek = servo * gecmis[max(0, len(gecmis) - 1 - int(gecikme / DT))]
            yaw += hiz / 0.35 * math.tan(-st_gercek) * DT     # + = saga
            y += hiz * math.sin(yaw) * DT
            x += hiz * math.cos(yaw) * DT
            t += DT
            iz.append((x, y, g.durum))
        return iz

    def _kontrol(self, iz, yama_min=0.40, donus_tol=0.12):
        y_at = lambda X: min(iz, key=lambda p: abs(p[0] - X))[1]
        # 2 Aralik: gecis 2,2 m'ye yayildi (sag direksiyon 0,26 rad'da kirpiliyor); levha 22 px'te
        # ~2 m onde goruluyor. Engel 2,0 m'de: arac 2,0-2,56 m arasinda (arac boyu) sagda olmali.
        yama = [y for x, y, _ in iz if 2.0 <= x <= 2.0 + 0.56]
        self.assertGreater(min(yama), yama_min, "yamanin yaninda yeterince sagda degil")
        self.assertLess(max(y for _, y, _ in iz), 0.64 + 0.15, "cebin dis cizgisine tasiyor")
        self.assertLess(abs(y_at(5.8)), donus_tol, "kendi seridine donmedi")

    def test_19_normal(self):
        self._kontrol(self._sim())

    def test_20_servo_yuzde20_az_ya_da_cok(self):
        self._kontrol(self._sim(servo=0.8), yama_min=0.35)
        self._kontrol(self._sim(servo=1.2))

    def test_19b_gecis_arac_cepten_tamamen_cikinca_biter(self):
        for kw in ({}, {"servo": 0.8}, {"servo": 1.2}, {"hiz": 0.4}):
            bitis = []
            self._sim(bitis=bitis, **kw)
            self.assertEqual(len(bitis), 1, kw)
            x, y = bitis[0]
            self.assertLess(abs(y), 0.15, "gecis arac cepteyken bitti: %r y=%.2f" % (kw, y))
            self.assertGreater(x, 3.5, kw)          # donus rampasi (2,2 + 1,6 m yol) bitmeden degil

    def test_21_yavas(self):
        self._kontrol(self._sim(hiz=0.4), donus_tol=0.2)


if __name__ == "__main__":
    unittest.main(verbosity=2)


class TestAciOlcumu(unittest.TestCase):
    """2 Aralik: donuste arac sola fazla donmusse (olculen aci +) hata saga duzeltmeli."""

    def test_donuste_sola_bakan_arac_saga_duzeltilir(self):
        from bozuk_yol_gecisi import DONUS
        for w, beklenen_buyuk in ((0.0, False), (0.5, True)):
            g = BozukYolGecisi({"enabled": True, "aci_olcum_agirligi": w} if w else {"enabled": True})
            g.durum, g.t_bas, g.t_hareket, g.t_son = DONUS, 0.0, 0.0, 0.0
            g.s = g.p["donus_mesafe_m"] + 0.95 * g.p["donus_gecis_mesafe_m"]  # donus bitiyor, plan ~duz
            y_h, psi_h, _ = g._hedef(g.s)
            g.y, g.psi = y_h, psi_h                       # tahmin plana uyuyor sanıyor
            g.on_odom(0.1, 0.86)
            g.on_lane(0.1, 0.0, 2, 0.6)                   # ama kamera 0,6 rad sola bakiyor diyor
            g.adim(0.1, True, True)
            self.assertEqual(g.hata(0.0, 0.1) > 0.1, beklenen_buyuk, w)
