"""
Durum makinesi testleri. Calistirmak icin (bu klasorde):
    python3 test_state_machine.py
Her test pistte olabilecek bir durumu taklit eder ve aracin dogru karar verip
vermedigine bakar. ROS ve arac gerekmez.
"""

import unittest

from state_machine import (
    DecisionFSM, Inputs, Detection,
    DRIVE, SLOW_DOWN, STOP, AVOID_OBSTACLE, MANUAL_OVERRIDE,
)


def started_fsm(**params):
    """'Basla' komutu verilmis, yolda giden bir arac."""
    fsm = DecisionFSM(params or None)
    fsm.update(Inputs(t=0.0, start_pressed=True, line_count=2))
    return fsm


def step(fsm, t, **kw):
    kw.setdefault("line_count", 2)
    return fsm.update(Inputs(t=t, **kw))


def det(cls, h, score=0.9, cx=640):
    return Detection(cls=cls, score=score, cx=cx, h=h, w=h)


class TestBaslangicVeManuel(unittest.TestCase):

    def test_01_acilista_durur_basla_bekler(self):
        fsm = DecisionFSM()
        k = step(fsm, 0.0)
        self.assertEqual(k.state, STOP)
        self.assertEqual(k.speed, 0.0)

    def test_02_basla_komutuyla_normal_surus(self):
        fsm = DecisionFSM()
        k = step(fsm, 0.0, start_pressed=True)
        self.assertEqual(k.state, DRIVE)
        self.assertEqual(k.speed, 0.5)

    def test_03_manuel_her_seyi_ezer(self):
        fsm = started_fsm()
        k = step(fsm, 1.0, manual=True, obstacle_m=0.3,
                 detections=[det("light_red", 150)])
        self.assertEqual(k.state, MANUAL_OVERRIDE)
        self.assertIsNone(k.speed)

    def test_04_lb_birakilinca_durur_ve_basla_bekler(self):
        fsm = started_fsm()
        step(fsm, 1.0, manual=True)
        k = step(fsm, 1.1)
        self.assertEqual(k.state, STOP)
        k = step(fsm, 1.2, start_pressed=True)
        self.assertEqual(k.state, DRIVE)


class TestEngel(unittest.TestCase):

    def test_05_engel_yaklasinca_yavaslar_cok_yakinda_durur(self):
        fsm = started_fsm()
        self.assertEqual(step(fsm, 1.0, obstacle_m=0.8).state, SLOW_DOWN)
        self.assertEqual(step(fsm, 1.1, obstacle_m=0.4).state, STOP)

    def test_06_esikte_dur_kalk_yapmaz(self):
        fsm = started_fsm()
        self.assertEqual(step(fsm, 1.0, obstacle_m=0.4).state, STOP)
        self.assertEqual(step(fsm, 1.1, obstacle_m=0.6).state, STOP)       # 0,5'i gecti ama 0,7 degil
        self.assertEqual(step(fsm, 1.2, obstacle_m=0.75).state, SLOW_DOWN)
        self.assertEqual(step(fsm, 1.3, obstacle_m=1.1).state, SLOW_DOWN)  # 1,0'i gecti ama 1,2 degil
        self.assertEqual(step(fsm, 1.4, obstacle_m=1.3).state, DRIVE)

    def test_07_guvenilmez_olcum_yok_sayilir(self):
        fsm = started_fsm()
        k = step(fsm, 1.0, obstacle_m=0.35, obstacle_valid=False)
        self.assertEqual(k.state, DRIVE)

    def test_08_kacis_kapaliyken_durur_acikken_kacar(self):
        fsm = started_fsm()
        self.assertEqual(step(fsm, 1.0, obstacle_m=0.4, side_lane_free=True).state, STOP)
        fsm = started_fsm(ENABLE_AVOID=True)
        self.assertEqual(step(fsm, 1.0, obstacle_m=0.4, side_lane_free=True).state,
                         AVOID_OBSTACLE)
        self.assertEqual(step(fsm, 1.1, obstacle_m=0.4, side_lane_free=False).state, STOP)


class TestIsik(unittest.TestCase):

    def test_09_kirmizida_durur_yesilde_gider(self):
        fsm = started_fsm()
        self.assertEqual(step(fsm, 1.0, detections=[det("light_red", 120)]).state, STOP)
        self.assertEqual(step(fsm, 2.0, detections=[det("light_red", 120)]).state, STOP)
        self.assertEqual(step(fsm, 3.0, detections=[det("light_green", 120)]).state, DRIVE)

    def test_10_sarida_durur(self):
        fsm = started_fsm()
        self.assertEqual(step(fsm, 1.0, detections=[det("light_yellow", 120)]).state, STOP)

    def test_11_uzaktaki_kirmizi_icin_durmaz(self):
        fsm = started_fsm()
        self.assertEqual(step(fsm, 1.0, detections=[det("light_red", 30)]).state, DRIVE)

    def test_12_emin_olunmayan_tespit_yok_sayilir(self):
        fsm = started_fsm()
        k = step(fsm, 1.0, detections=[det("light_red", 120, score=0.5)])
        self.assertEqual(k.state, DRIVE)

    def test_13_isik_hic_gorunmezse_sonunda_devam_eder(self):
        fsm = started_fsm()
        step(fsm, 1.0, detections=[det("light_red", 120)])
        self.assertEqual(step(fsm, 2.0).state, STOP)   # tek kare kacirma: hala dur
        self.assertEqual(step(fsm, 4.5).state, DRIVE)  # 3 sn'den uzun isik yok


class TestLevhaVeYaya(unittest.TestCase):

    def test_14_dur_levhasi_3sn_bekler_sonra_5sn_gormezden_gelir(self):
        fsm = started_fsm()
        levha = [det("sign_stop", 150)]
        self.assertEqual(step(fsm, 10.0, detections=levha).state, STOP)
        self.assertEqual(step(fsm, 12.0, detections=levha).state, STOP)
        self.assertEqual(step(fsm, 13.1, detections=levha).state, DRIVE)  # 3 sn doldu
        self.assertEqual(step(fsm, 15.0, detections=levha).state, DRIVE)  # gormezden gel
        self.assertEqual(step(fsm, 18.5, detections=levha).state, STOP)   # yeni levha

    def test_15_seritte_yakin_yaya_durdurur_kenardaki_yavaslatir(self):
        fsm = started_fsm()
        self.assertEqual(step(fsm, 1.0, detections=[det("pedestrian", 250, cx=640)]).state, STOP)
        fsm = started_fsm()
        self.assertEqual(step(fsm, 1.0, detections=[det("pedestrian", 250, cx=50)]).state,
                         SLOW_DOWN)
        fsm = started_fsm()
        self.assertEqual(step(fsm, 1.0, detections=[det("pedestrian", 60, cx=640)]).state,
                         SLOW_DOWN)

    def test_16_yaya_gecidi_levhasi_yavaslatir(self):
        fsm = started_fsm()
        self.assertEqual(step(fsm, 1.0, detections=[det("sign_pedestrian_crossing", 120)]).state,
                         SLOW_DOWN)
        self.assertEqual(step(fsm, 2.5).state, SLOW_DOWN)  # levha gecti, 2 sn daha yavas
        self.assertEqual(step(fsm, 3.5).state, DRIVE)

    def test_17_hiz_siniri_levhasi(self):
        fsm = started_fsm()
        k = step(fsm, 1.0, detections=[det("sign_speed_limit", 120)])
        self.assertEqual((k.state, k.speed), (SLOW_DOWN, 0.25))
        self.assertEqual(step(fsm, 10.0).state, SLOW_DOWN)
        self.assertEqual(step(fsm, 11.5).state, DRIVE)

    def test_18_henuz_kurali_olmayan_sinif_sorun_cikarmaz(self):
        fsm = started_fsm()
        k = step(fsm, 1.0, detections=[det("sign_parking", 150)])
        self.assertEqual(k.state, DRIVE)


class TestSerit(unittest.TestCase):

    def test_19_serit_kaybinda_once_yavaslar_sonra_durur(self):
        fsm = started_fsm()
        step(fsm, 1.0, line_count=2)
        self.assertEqual(step(fsm, 1.3, line_count=0).state, DRIVE)
        self.assertEqual(step(fsm, 1.6, line_count=0).state, SLOW_DOWN)
        self.assertEqual(step(fsm, 2.6, line_count=0).state, STOP)
        self.assertEqual(step(fsm, 2.7, line_count=1).state, DRIVE)


if __name__ == "__main__":
    unittest.main(verbosity=2)
