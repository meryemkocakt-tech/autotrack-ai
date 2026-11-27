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

from bozuk_yol_gecisi import BozukYolGecisi, BEKLIYOR, YAN_SERITTE, DONUS  # noqa: E402
from decision_core import DecisionCore                                     # noqa: E402
from state_machine import DecisionFSM, AVOID_OBSTACLE, DRIVE               # noqa: E402

DT = 0.05            # karar dugumu 20 Hz
OFFSET = {"width": 0.64, "duration": 1.0, "jump_tol": 0.15}


def yeni(**p):
    ayar = {"enabled": True}
    ayar.update(p)
    return BozukYolGecisi(ayar, OFFSET)


def surus(g, t0, t1, hiz=0.9, bozuk=None, sag=True, gidebilir=True):
    """t0..t1 arasi adim at, her adimdaki (t, sebep, durum) listesini don."""
    out, t = [], t0
    while t < t1 - 1e-9:
        g.on_odom(t, hiz)
        if sag:
            g.on_right_lane(t, True)
        if bozuk is not None:
            g.on_road_damage(t, bozuk(t))
        out.append((t, g.adim(t, gidebilir, hiz > 0), g.durum))
        t = round(t + DT, 6)
    return out


class TestBozukYolGecisi(unittest.TestCase):

    def test_01_kapaliyken_hic_baslamaz(self):
        g = BozukYolGecisi({"enabled": False}, OFFSET)
        r = surus(g, 0, 3, bozuk=lambda t: True)
        self.assertTrue(all(s is None for _, s, _ in r))
        self.assertEqual(g.hata(0.1, 3.0), 0.1)

    def test_02_bozuk_yol_gorulunce_saga_gecer(self):
        g = yeni()
        r = surus(g, 0, 0.5, bozuk=lambda t: t >= 0.2)
        self.assertIsNone(r[0][1])
        self.assertIn("yan seride geciliyor", r[-1][1])
        # hedef saga kaydi: yanal 0 iken PID'e + (saga) hata gider
        self.assertGreater(g.hata(0.0, 0.5), 0.0)

    def test_03_sag_serit_yoksa_gecmez(self):
        g = yeni()
        r = surus(g, 0, 2, bozuk=lambda t: True, sag=False)
        self.assertTrue(all(s is None for _, s, _ in r))

    def test_04_sag_serit_sarti_kapatilabilir(self):
        g = yeni(sag_serit_sart=False)
        r = surus(g, 0, 0.3, bozuk=lambda t: True, sag=False)
        self.assertIsNotNone(r[-1][1])

    def test_05_mesafe_dolunca_doner_ve_biter(self):
        g = yeni(donus_mesafe_m=2.2)
        # bozuk yol sadece ilk 0,5 sn goruluyor (saga gecince kameradan cikar)
        r = surus(g, 0, 6, bozuk=lambda t: t < 0.5)
        durumlar = [d for _, _, d in r]
        self.assertIn(YAN_SERITTE, durumlar)
        self.assertIn(DONUS, durumlar)
        self.assertEqual(durumlar[-1], BEKLIYOR)
        # donus 0,9 m/s ile ~2,2 m'de (~2,45 sn) basladi
        t_donus = next(t for t, _, d in r if d == DONUS)
        self.assertAlmostEqual(t_donus, 2.2 / 0.9, delta=0.15)

    def test_06_bittikten_sonra_ayni_yamalar_tekrar_tetiklemez(self):
        g = yeni(bekleme_mesafe_m=3.0)
        r = surus(g, 0, 4, bozuk=lambda t: t < 0.5)
        t_bitis = next(t for t, _, d in r if t > 1 and d == BEKLIYOR)
        # bitisten sonraki 3 m (0,9 m/s ile ~3,3 sn) yamalar gorunse de baslamaz
        r = surus(g, 4, t_bitis + 3.2, bozuk=lambda t: True)
        self.assertTrue(all(s is None for _, s, _ in r))
        r = surus(g, t_bitis + 3.2, t_bitis + 5, bozuk=lambda t: True)   # 3 m gecti
        self.assertTrue(any(s is not None for _, s, _ in r))

    def test_07_dururken_yol_saymaz(self):
        g = yeni(donus_mesafe_m=2.2)
        surus(g, 0, 1, bozuk=lambda t: t < 0.3)
        yol = g.yol
        surus(g, 1, 4, hiz=0.0)                          # 3 sn dur (ornek: levha)
        self.assertAlmostEqual(g.yol, yol, places=6)
        self.assertNotEqual(g.durum, BEKLIYOR)

    def test_08_uzun_durusta_iptal(self):
        g = yeni()
        surus(g, 0, 1, bozuk=lambda t: t < 0.3)
        surus(g, 1, 7, hiz=0.0)                          # 6 sn dur (Disable / elle tasima)
        self.assertEqual(g.durum, BEKLIYOR)
        self.assertEqual(g.hata(0.05, 7.0), 0.05)

    def test_09_odometri_yoksa_yedek_hiz(self):
        g = yeni(donus_mesafe_m=1.8, yedek_hiz_mps=0.9)
        t = 0.0
        g.on_right_lane(t, True)
        g.on_road_damage(t, True)
        g.adim(t, True, True)
        while g.durum != DONUS and t < 5:
            t = round(t + DT, 6)
            g.on_right_lane(t, True)
            g.adim(t, True, True)
        self.assertAlmostEqual(t, 2.0, delta=0.1)       # 1,8 m / 0,9 m/s

    def test_10b_odometri_duruyor_derse_baslamaz(self):
        g = yeni()
        r = surus(g, 0, 1, hiz=0.0, bozuk=lambda t: True)
        self.assertTrue(all(s is None for _, s, _ in r))

    def test_10c_kayma_hizdan_bagimsiz_yola_bagli(self):
        """0,9 m'lik gecis hiz 0,3 de olsa 0,9 da olsa ~0,9 m yolda biter."""
        for hiz in (0.3, 0.9):
            g = yeni(gecis_mesafe_m=0.9)
            surus(g, 0, 0.05, hiz=hiz, bozuk=lambda t: True)
            t = 0.05
            while g.yol < 0.45:
                t = round(t + DT, 6)
                surus(g, t - DT, t, hiz=hiz)
            beklenen = 0.64 * (0.5 - 0.5 * math.cos(math.pi * g.yol / 0.9))
            self.assertAlmostEqual(g.kayma_m, beklenen, delta=0.005)  # sadece yola bagli
            while g.yol < 0.95:
                t = round(t + DT, 6)
                surus(g, t - DT, t, hiz=hiz)
            self.assertAlmostEqual(g.kayma_m, 0.64, delta=0.01)

    def test_10d_dururken_kayma_donar(self):
        g = yeni(gecis_mesafe_m=0.9)
        surus(g, 0, 0.5, bozuk=lambda t: t < 0.2)      # ~0,4 m: kaymanin ortasi
        k = g.kayma_m
        surus(g, 0.5, 2.5, hiz=0.0)                     # 2 sn levhada bekle
        self.assertAlmostEqual(g.kayma_m, k, places=6)
        self.assertGreater(k, 0.1)
        self.assertLess(k, 0.6)

    def test_10_gecersiz_ayar_reddedilir(self):
        with self.assertRaises(ValueError):
            BozukYolGecisi({"donus_mesafe": 2.0}, OFFSET)
        with self.assertRaises(ValueError):
            BozukYolGecisi({"donus_mesafe_m": -1}, OFFSET)


class _SabitPID:
    """Gelen hatayi direksiyon olarak geri verir (isaret kontrolu icin)."""
    def __init__(self):
        self.son = None

    def compute(self, error, lines, t, integrate=True):
        self.son = error
        return -error

    def reset(self):
        pass


class TestKararMotoruIle(unittest.TestCase):

    def _core(self, enabled=True):
        pid = _SabitPID()
        core = DecisionCore(pid, DecisionFSM(), {"REQUIRE_OBSTACLE": False},
                            bozuk_yol=BozukYolGecisi({"enabled": enabled}, OFFSET))
        return core, pid

    def _calistir(self, core, t0, t1, bozuk):
        out, t = [], t0
        while t < t1 - 1e-9:
            core.on_lane(t, 0.0, 0.0, 2)
            core.on_obstacle(t, 10.0, True, True)
            core.on_right_lane(t, True)
            core.on_road_damage(t, bozuk(t))
            out.append(core.step(t))
            t = round(t + DT, 6)
        return out

    def test_11_kapaliyken_karar_motoru_eskisi_gibi(self):
        core, pid = self._core(enabled=False)
        core.on_joy(0.0, False, True)
        cmds = self._calistir(core, 0, 3, lambda t: True)
        self.assertTrue(all(c.state != AVOID_OBSTACLE for c in cmds))
        self.assertEqual(pid.son, 0.0)

    def test_12_aciksa_mod_ve_direksiyon_degisir(self):
        core, pid = self._core(enabled=True)
        core.on_joy(0.0, False, True)
        cmds = self._calistir(core, 0, 1, lambda t: t >= 0.3)
        self.assertEqual(cmds[0].state, DRIVE)
        self.assertEqual(cmds[-1].state, AVOID_OBSTACLE)
        self.assertIn("bozuk yol", cmds[-1].reasons[0])
        self.assertLess(cmds[-1].steering, 0.0)          # eksi = saga
        cmds = self._calistir(core, 1, 8, lambda t: False)
        self.assertEqual(cmds[-1].state, DRIVE)          # geri dondu, normal surus


if __name__ == "__main__":
    unittest.main(verbosity=2)
