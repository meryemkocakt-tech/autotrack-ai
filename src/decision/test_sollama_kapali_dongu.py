"""Esma yazdi (esma/tam-duzeltme 7a1292d), karar dosyalari geri alininca buraya tasindi.
Sollama kapali dongu testi (FR-23): gercek PIDController + DecisionFSM + DecisionCore + LaneOffset.

Pist: duz yol, kendi seridi y=0 merkezli, yan serit SAGDA (y=-0.64). Kutu kendi seridinde.
Arac: bisiklet modeli, dingil 0,35 m, direksiyon +0,31 / -0,26, servo gecikmesi.
Serit olcumu kusbakisi takipci gibi davranir: takip edilen seridin merkezinden 0,48 m'den
uzaklasinca takibi birakir ve aracin icinde bulundugu seride kilitlenir (yeniden kilitlenme).
Olcum 40 cm ileride ve DUZELTME (x1,117) ile yapilir, 15 Hz.
"""
import math
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "control"))
sys.path.insert(0, os.path.join(HERE, "..", "common"))

from pid_controller import PIDController     # noqa: E402
from state_machine import DecisionFSM, AVOID_OBSTACLE, STOP   # noqa: E402
from decision_core import DecisionCore       # noqa: E402
from autotrack_config import load_config     # noqa: E402

W = 0.64                     # serit ortalari arasi
L = 0.35                     # dingil
LIDAR_ON = 0.27              # LiDAR arka dingilden bu kadar onde (TF)
TAMPON = LIDAR_ON + 0.18     # on tampon
ARKA = -0.10                 # arka tampon (arka dingilin arkasi)
YARI_EN = 0.145


class Arac:
    def __init__(self):
        self.x, self.y, self.yaw, self.steer = 0.0, 0.0, 0.0, 0.0

    def adim(self, v, cmd, dt):
        cmd = max(-0.26, min(0.31, cmd))
        self.steer += (cmd - self.steer) * min(1.0, dt / 0.10)
        self.x += v * math.cos(self.yaw) * dt
        self.y += v * math.sin(self.yaw) * dt
        self.yaw += v / L * math.tan(self.steer) * dt


class SeritOlcer:
    """Kusbakisi takipcinin davranisi (max_merkez_cm 48 -> sifirla -> yeni cift)."""

    def __init__(self):
        self.merkez = 0.0                       # takip edilen seridin merkezi (y)

    def olc(self, a):
        bak = TAMPON + 0.40
        yb = a.y + bak * math.sin(a.yaw)        # bakis noktasinin yanal konumu
        if abs(yb - self.merkez) > 0.48:
            self.merkez = round(yb / W) * W     # aracin icinde bulundugu serit
            return None                         # bu kare: serit yok (sifirlandi)
        ham_cm = (yb - self.merkez) * 100.0     # (+) arac merkezin solunda... y + = sol
        # /lane_error x: (+) serit ortasi aracin SAGINDA. Arac solda (y>merkez) -> serit sagda.
        lat = (1.11682 * ham_cm - 0.84522) / 100.0
        aci = -a.yaw                            # (+) serit aracin yonune gore saga gidiyor
        return lat, aci, 2


def kos(kutu_x=4.0, kutu_boy=0.30, yan_bos=True, sure=40.0, fsm_ek=None, cfg=None,
        bozuk_x=None, bozuk_boy=0.8, sag_serit=True):
    """bozuk_x verilirse kutu yerine kendi seridimizde [bozuk_x, bozuk_x+bozuk_boy] bozuk yol var:
    kamera aracin 0,2-1,2 m onunde ve arac kendi seridindeyken onu gorur (26 Kasim kareleri)."""
    cfg = cfg or load_config()
    dp = dict(cfg["decision"])
    # Benzetimde arac verilen hizla gider; yol da verilen hizla sayilsin (pistte REAL_SPEED_MPS 0,86)
    dp.update(ENABLE_AVOID=True, SPEED_AVOID=0.25, SPEED_DRIVE=0.30, REAL_SPEED_MPS=0)
    dp.update(fsm_ek or {})
    core = DecisionCore(pid=PIDController(**cfg["pid"]), fsm=DecisionFSM(dp),
                        params=dict(cfg["decision_core"], REQUIRE_OBSTACLE=True),
                        lane_offset=cfg.get("lane_offset"))
    a, s = Arac(), SeritOlcer()
    t, dt = 0.0, 0.01
    core.on_joy(t, False, True, True)
    cmd_v, cmd_s = 0.0, 0.0
    kayit = {"min_bosluk": 9.0, "max_sag": 0.0, "durum": set(), "carpti": False, "son_y": None}
    sonraki_serit = sonraki_ctrl = 0.0
    while t < sure:
        if t >= sonraki_serit:
            m = s.olc(a)
            if m is None:
                core.on_lane(t, 0.0, 0.0, 0)
            else:
                core.on_lane(t, *m)
            sonraki_serit += 1 / 15.0
        if t >= sonraki_ctrl:
            # LiDAR: kutu kendi seridimizde (y=0) ve aracin onundeki koridorda mi
            lx = a.x + LIDAR_ON * math.cos(a.yaw)
            ly = a.y + LIDAR_ON * math.sin(a.yaw)
            ileri = kutu_x - lx
            koridor = abs(ly - 0.0) < 0.20 + 0.15
            d = ileri if (koridor and ileri > 0.15 and bozuk_x is None) else 10.0
            core.on_obstacle(t, d, True, yan_bos)
            core.on_right_lane(t, sag_serit)
            if bozuk_x is not None:
                on = a.x + TAMPON
                gor = abs(a.y) < 0.25 and bozuk_x - 1.3 < on < bozuk_x + bozuk_boy - 0.2
                core.on_road_damage(t, gor)
            c = core.step(t)
            kayit["durum"].add(c.state)
            cmd_v, cmd_s = (c.speed or 0.0), c.steering
            sonraki_ctrl += 0.05
        a.adim(cmd_v, cmd_s, dt)
        t += dt
        # carpisma: aracin dikdortgeni kutuyla kesisiyor mu (yaw kucuk, eksene hizali yaklasim)
        on, arka = a.x + TAMPON, a.x + ARKA
        ust, alt = a.y + YARI_EN, a.y - YARI_EN
        if bozuk_x is not None:
            if on > bozuk_x and arka < bozuk_x + bozuk_boy and alt < 0.25 and ust > -0.25:
                kayit["carpti"] = True                  # tekerlek bozuk yola girdi
        elif on > kutu_x and arka < kutu_x + kutu_boy:
            bosluk = alt - 0.15               # kutu y in [-0.15, 0.15]
            kayit["min_bosluk"] = min(kayit["min_bosluk"], abs(bosluk) if bosluk > 0 else
                                      (-0.15 - ust if ust < -0.15 else -1))
            if alt < 0.15 and ust > -0.15:
                kayit["carpti"] = True
        kayit["max_sag"] = min(kayit["max_sag"], a.y)
    kayit["son_y"] = a.y
    kayit["x"] = a.x
    kayit["offset_relocks"] = core.offset.relocks
    return kayit


class TestSollama(unittest.TestCase):
    def test_yan_seritten_gecer_ve_doner(self):
        k = kos()
        self.assertIn(AVOID_OBSTACLE, k["durum"])
        self.assertFalse(k["carpti"], k)
        self.assertLess(k["max_sag"], -0.45, k)               # yan serite gecti
        self.assertGreater(k["max_sag"], -0.64 - 0.30, k)     # yan seridi de asmadi
        self.assertLess(abs(k["son_y"]), 0.10, k)              # kendi seridine dondu
        self.assertGreater(k["x"], 6.0)                        # durmadan devam etti
        self.assertGreaterEqual(k["offset_relocks"], 2)        # yan serite ve geri kilitlendi

    def test_yan_serit_doluysa_durur(self):
        k = kos(yan_bos=False, sure=25.0)
        self.assertNotIn(AVOID_OBSTACLE, k["durum"])
        self.assertIn(STOP, k["durum"])
        self.assertFalse(k["carpti"])
        self.assertLess(k["x"] + TAMPON, 4.0)

    def test_sagda_serit_yoksa_gecmez(self):
        k = kos(sag_serit=False, sure=25.0, fsm_ek={"ENABLE_AVOID": True})
        self.assertNotIn(AVOID_OBSTACLE, k["durum"])
        self.assertFalse(k["carpti"])

    def test_kapaliyken_durur(self):
        k = kos(fsm_ek={"ENABLE_AVOID": False}, sure=25.0)
        self.assertNotIn(AVOID_OBSTACLE, k["durum"])
        self.assertFalse(k["carpti"])

    def test_bozuk_yolu_sag_seritten_gecer_ve_doner(self):
        k = kos(bozuk_x=4.0, fsm_ek={"ENABLE_DAMAGE_AVOID": True, "ENABLE_AVOID": False})
        self.assertIn(AVOID_OBSTACLE, k["durum"])
        self.assertFalse(k["carpti"], k)                 # bozuk alana girmedi
        self.assertLess(k["max_sag"], -0.45, k)
        self.assertLess(abs(k["son_y"]), 0.10, k)        # kendi seridine dondu
        self.assertGreater(k["x"], 6.0)


if __name__ == "__main__":
    unittest.main()
