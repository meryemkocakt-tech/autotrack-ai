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
    TURN, PARK, ROAD_WORK,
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
        self.assertEqual(step(fsm, 1.1, obstacle_m=0.4).state, SLOW_DOWN)  # once onaylanmali
        self.assertEqual(step(fsm, 1.35, obstacle_m=0.4).state, STOP)

    def test_06_esikte_dur_kalk_yapmaz(self):
        fsm = started_fsm()
        step(fsm, 0.7, obstacle_m=0.4)
        self.assertEqual(step(fsm, 1.0, obstacle_m=0.4).state, STOP)
        self.assertEqual(step(fsm, 1.1, obstacle_m=0.6).state, STOP)       # 0,5'i gecti ama 0,7 degil
        self.assertEqual(step(fsm, 1.2, obstacle_m=0.75).state, SLOW_DOWN)
        self.assertEqual(step(fsm, 1.3, obstacle_m=1.1).state, SLOW_DOWN)  # 1,0'i gecti ama 1,2 degil
        self.assertEqual(step(fsm, 1.4, obstacle_m=1.3).state, DRIVE)

    def test_07b_tek_hayalet_okuma_durdurmaz(self):
        # 16 Kasim: LiDAR 0,1-0,3 sn'lik hayalet okumalarla araci durduruyordu.
        fsm = started_fsm()
        self.assertEqual(step(fsm, 1.0, obstacle_m=0.36).state, SLOW_DOWN)  # yavaslar, durmaz
        self.assertEqual(step(fsm, 1.1, obstacle_m=10.0).state, DRIVE)      # hayalet gitti
        self.assertEqual(step(fsm, 1.2, obstacle_m=0.36).state, SLOW_DOWN)  # sayac bastan
        self.assertEqual(step(fsm, 1.45, obstacle_m=0.36).state, STOP)      # 0,25 sn ust uste: dur

    def test_07_guvenilmez_olcum_yok_sayilir(self):
        fsm = started_fsm()
        k = step(fsm, 1.0, obstacle_m=0.35, obstacle_valid=False)
        self.assertEqual(k.state, DRIVE)

    def test_08_kacis_kapaliyken_durur_acikken_kacar(self):
        fsm = started_fsm()
        step(fsm, 0.7, obstacle_m=0.4, side_lane_free=True)
        self.assertEqual(step(fsm, 1.0, obstacle_m=0.4, side_lane_free=True).state, STOP)
        fsm = started_fsm(ENABLE_AVOID=True)
        step(fsm, 0.7, obstacle_m=0.4, side_lane_free=True, right_lane=True)
        self.assertEqual(step(fsm, 1.0, obstacle_m=0.4, side_lane_free=True, right_lane=True).state,
                         AVOID_OBSTACLE)
        self.assertEqual(step(fsm, 1.1, obstacle_m=0.4, side_lane_free=False).state, STOP)

    def test_08b_sagda_serit_yoksa_gecmez_durur(self):
        """26 Kasim: pist sonunda duvari engel sanip saga gecti. Kamera sag seridi gormezse durur."""
        fsm = started_fsm(ENABLE_AVOID=True)
        step(fsm, 0.7, obstacle_m=0.4, side_lane_free=True, right_lane=False)
        self.assertEqual(step(fsm, 1.0, obstacle_m=0.4, side_lane_free=True,
                              right_lane=False).state, STOP)


class TestBozukYol(unittest.TestCase):
    """26 Kasim: bozuk yol + yol calismasi tek bolge; kamera gorunce sag serite gecilir."""

    def test_acikken_sag_serite_gecer(self):
        fsm = started_fsm(ENABLE_DAMAGE_AVOID=True)
        k = step(fsm, 1.0, road_damage=True, side_lane_free=True, obstacle_m=10.0, right_lane=True)
        self.assertEqual(k.state, AVOID_OBSTACLE)
        self.assertEqual(k.lane_cmd, "start")
        self.assertIn("bozuk yol", k.reasons[0])

    def test_sag_serit_doluysa_yavaslar_gecmez(self):
        fsm = started_fsm(ENABLE_DAMAGE_AVOID=True)
        k = step(fsm, 1.0, road_damage=True, side_lane_free=False, obstacle_m=10.0)
        self.assertEqual(k.state, SLOW_DOWN)
        self.assertIn("bozuk yol", k.reasons)

    def test_kapaliyken_sadece_yavaslar(self):
        fsm = started_fsm()
        k = step(fsm, 1.0, road_damage=True, side_lane_free=True, obstacle_m=10.0)
        self.assertEqual(k.state, SLOW_DOWN)

    def test_sagda_serit_yoksa_gecmez_yavaslar(self):
        fsm = started_fsm(ENABLE_DAMAGE_AVOID=True)
        k = step(fsm, 1.0, road_damage=True, side_lane_free=True, obstacle_m=10.0, right_lane=False)
        self.assertEqual(k.state, SLOW_DOWN)

    def test_tek_cizgide_gecise_baslamaz(self):
        fsm = started_fsm(ENABLE_DAMAGE_AVOID=True)
        k = step(fsm, 1.0, road_damage=True, side_lane_free=True, obstacle_m=10.0, line_count=1)
        self.assertEqual(k.state, SLOW_DOWN)

    def test_yol_bitince_doner_ve_biter(self):
        fsm = started_fsm(ENABLE_DAMAGE_AVOID=True, DAMAGE_PASS_M=1.0, AVOID_RETURN_M=1.0,
                          SPEED_AVOID=0.25)
        step(fsm, 1.0, road_damage=True, side_lane_free=True, obstacle_m=10.0, right_lane=True)
        komutlar, t = [], 1.0
        while t < 20:
            t += 0.05
            k = step(fsm, t, side_lane_free=True, obstacle_m=10.0)
            if k.lane_cmd:
                komutlar.append(k.lane_cmd)
            if k.state == DRIVE:
                break
        self.assertEqual(komutlar, ["back"])
        self.assertEqual(k.state, DRIVE)
        self.assertAlmostEqual(t, 1.0 + 2.0 / 0.25, delta=0.3)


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
        k = step(fsm, 1.0, detections=[det("sign_bilinmeyen", 150)])
        self.assertEqual(k.state, DRIVE)


class TestDonusParkYolCalismasi(unittest.TestCase):

    def test_20_donus_levhasi_hatirlanir_kavsakta_donulur(self):
        fsm = started_fsm()
        k = step(fsm, 1.0, detections=[det("sign_turn_left", 120)])
        self.assertEqual(k.state, DRIVE)                       # hemen donmez
        self.assertIn("bekleyen donus: sol", k.reasons)
        self.assertEqual(step(fsm, 5.0).state, DRIVE)          # levha gecti, hala hatirliyor
        k = step(fsm, 6.0, at_intersection=True)               # kavsak
        self.assertEqual(k.state, TURN)
        self.assertGreater(k.steering_override, 0)             # sola = arti
        self.assertEqual(step(fsm, 7.5).state, TURN)
        k = step(fsm, 8.1)
        self.assertEqual(k.state, DRIVE)
        self.assertIsNone(k.steering_override)
        self.assertEqual(step(fsm, 20.0, at_intersection=True).state, DRIVE)  # bir kez doner

    def test_21_saga_donus_eksi_direksiyon(self):
        fsm = started_fsm()
        step(fsm, 1.0, detections=[det("sign_turn_right", 120)])
        self.assertLess(step(fsm, 2.0, at_intersection=True).steering_override, 0)

    def test_22_donusten_once_kirmizi_isik_onceliklidir(self):
        fsm = started_fsm()
        step(fsm, 1.0, detections=[det("sign_turn_left", 120)])
        k = step(fsm, 2.0, at_intersection=True, detections=[det("light_red", 120)])
        self.assertEqual(k.state, STOP)

    def test_23_park_levhasindan_sonra_park_eder_ve_durur(self):
        fsm = started_fsm()
        k = step(fsm, 1.0, detections=[det("sign_parking", 120)])
        self.assertEqual((k.state, k.speed), (PARK, 0.2))
        self.assertEqual(step(fsm, 3.5).state, PARK)
        k = step(fsm, 4.1)
        self.assertEqual(k.state, STOP)
        self.assertIn("park tamamlandi", k.reasons)
        self.assertEqual(step(fsm, 30.0).state, STOP)          # parkta kalir
        self.assertEqual(step(fsm, 31.0, start_pressed=True).state, DRIVE)

    def test_24_yol_calismasi_yavaslatir(self):
        fsm = started_fsm()
        k = step(fsm, 1.0, detections=[det("sign_road_work", 120)])
        self.assertEqual((k.state, k.speed), (ROAD_WORK, 0.25))
        self.assertEqual(step(fsm, 5.5).state, ROAD_WORK)
        self.assertEqual(step(fsm, 6.5).state, DRIVE)


class TestSerit(unittest.TestCase):

    def test_19_serit_kaybinda_once_yavaslar_sonra_durur(self):
        fsm = started_fsm()
        step(fsm, 1.0, line_count=2)
        self.assertEqual(step(fsm, 1.3, line_count=0).state, DRIVE)
        self.assertEqual(step(fsm, 1.6, line_count=0).state, SLOW_DOWN)
        self.assertEqual(step(fsm, 2.6, line_count=0).state, STOP)
        self.assertEqual(step(fsm, 2.7, line_count=1).state, DRIVE)



class TestKararAciklamasi(unittest.TestCase):
    """Driver Station'da 'levha goruldu ama neden durmadi' (24 Kasim)."""

    def note(self, fsm, t, d, **kw):
        step(fsm, t, line_count=2, obstacle_m=3.0, obstacle_valid=True, detections=[d], **kw)
        self.assertEqual(len(fsm.det_notes), 1)
        return fsm.det_notes[0]

    def test_aciklama_01_uzak_levha(self):
        n = self.note(started_fsm(), 0.1, det("sign_stop", 49))
        self.assertEqual(n["status"], "far")
        self.assertIn("49/85", n["text"])

    def test_aciklama_02_yakin_levha_tepki(self):
        fsm = started_fsm()
        n = self.note(fsm, 0.1, det("sign_stop", 92))
        self.assertEqual(n["status"], "react")
        self.assertIn("DUR", n["text"])

    def test_aciklama_03_beklemeden_sonra_yok_sayilir(self):
        fsm = started_fsm()
        self.note(fsm, 0.1, det("sign_stop", 92))
        n = self.note(fsm, 4.0, det("sign_stop", 92))       # 3 sn bekleme bitti
        self.assertEqual(n["status"], "ignored")

    def test_aciklama_04_guven_dusuk(self):
        n = self.note(started_fsm(), 0.1, det("sign_stop", 120, score=0.5))
        self.assertEqual(n["status"], "low")

    def test_aciklama_05_bilinmeyen_sinif(self):
        n = self.note(started_fsm(), 0.1, det("sign_unicorn", 120))
        self.assertEqual(n["status"], "unknown")

    def test_aciklama_06_yaya_ortada_degil(self):
        n = self.note(started_fsm(), 0.1, det("pedestrian", 200, cx=50))
        self.assertIn("ortada degil", n["text"])

    def test_aciklama_07_tespit_yoksa_bos(self):
        fsm = started_fsm()
        step(fsm, 0.1, line_count=2, obstacle_m=3.0, obstacle_valid=True, detections=[])
        self.assertEqual(fsm.det_notes, [])


if __name__ == "__main__":
    unittest.main(verbosity=2)
