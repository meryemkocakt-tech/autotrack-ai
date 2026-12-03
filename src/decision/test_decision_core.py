"""
Karar dugumu testleri (ROS gerekmez). Calistirmak icin (bu klasorde):
    python3 test_decision_core.py

Esma'nin PID'i bu dalda yoksa (henuz main'e birlesmediyse) testler basit bir
sahte PID kullanir. Varsa ayrica gercek PID ile bir yon testi yapilir.
"""

import os
import sys
import unittest

from decision_core import DecisionCore
from state_machine import Detection, DecisionFSM, DRIVE, SLOW_DOWN, STOP, MANUAL_OVERRIDE

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "control"))
try:
    from pid_controller import PIDController   # Esma, src/control
except ImportError:
    PIDController = None


class FakePID:
    """Esma'nin PID'i gibi davranan basit sahte: direksiyon = -1 x hata."""
    def __init__(self):
        self.resets = 0

    def compute(self, error, cizgi_sayisi=2, current_time=None, integrate=True):
        self.last_integrate = integrate
        if cizgi_sayisi == 0 or error is None:
            return 0.0
        return max(-0.34, min(0.34, -1.0 * error))

    def reset(self):
        self.resets += 1


def all_sensors(core, t, lateral=0.0, lines=2, obstacle=3.0, dets=None, heading=0.0):
    """Butun sensorlerden o anda taze bilgi gelmis gibi yap."""
    core.on_lane(t, lateral, heading, lines)
    core.on_obstacle(t, obstacle, True, False)
    core.on_detections(t, dets or [])


def started_core(pid=None, **params):
    core = DecisionCore(pid or FakePID(), params=params or None)
    all_sensors(core, 0.0)
    core.on_joy(0.0, lb_pressed=False, start_pressed=True)
    core.step(0.0)
    return core


class TestKararDugumu(unittest.TestCase):

    def test_01_baslada_normal_surus_ve_komut_yazilir(self):
        core = started_core()
        all_sensors(core, 0.05)
        c = core.step(0.05)
        self.assertEqual((c.state, c.speed, c.publish), (DRIVE, 0.5, True))

    def test_02_serit_sagdaysa_saga_doner(self):
        core = started_core()
        all_sensors(core, 0.05, lateral=0.10)       # serit ortasi 10 cm sagda
        c = core.step(0.05)
        self.assertLess(c.steering, 0.0)            # eksi = saga

    def test_03_manuelde_komut_yazilmaz(self):
        core = started_core()
        all_sensors(core, 0.05)
        core.on_joy(0.05, lb_pressed=True, start_pressed=False)
        c = core.step(0.05)
        self.assertEqual(c.state, MANUAL_OVERRIDE)
        self.assertFalse(c.publish)

    def test_04_dururken_direksiyon_duz_ve_pid_sifirlanir(self):
        pid = FakePID()
        core = started_core(pid)
        before = pid.resets
        all_sensors(core, 0.05, lateral=0.10, obstacle=0.3)
        core.step(0.05)
        all_sensors(core, 0.30, lateral=0.10, obstacle=0.3)   # engel onay suresi (0,2 sn) doldu
        c = core.step(0.30)
        self.assertEqual((c.state, c.speed, c.steering), (STOP, 0.0, 0.0))
        self.assertGreater(pid.resets, before)

    def test_05_serit_mesaji_kesilirse_once_yavaslar_sonra_durur(self):
        core = started_core()
        for i in range(1, 60):                      # 3 sn, 20 Hz
            t = i * 0.05
            core.on_obstacle(t, 3.0, True, False)   # sadece engel gelmeye devam ediyor
            core.on_detections(t, [])
            c = core.step(t)
            if abs(t - 1.20) < 1e-6:
                self.assertEqual(c.state, SLOW_DOWN)
        self.assertEqual(c.state, STOP)

    def test_06_engel_mesaji_kesilirse_durur(self):
        core = started_core()
        core.on_lane(1.0, 0.0, 0.0, 2)
        c = core.step(1.0)                          # engel en son 0. sn'de geldi
        self.assertEqual(c.state, STOP)
        self.assertIn("engel bilgisi gelmiyor", c.reasons)

    def test_07_engel_dugumu_olmadan_deneme_ayari(self):
        core = started_core(REQUIRE_OBSTACLE=False)
        core.on_lane(1.0, 0.0, 0.0, 2)
        self.assertEqual(core.step(1.0).state, DRIVE)

    def test_08_bozuk_sayi_yok_sayilir(self):
        core = started_core()
        all_sensors(core, 0.05)
        core.on_lane(0.06, float("nan"), 0.0, 2)    # bozuk serit mesaji
        core.on_obstacle(0.06, float("inf"), True, False)
        c = core.step(0.06)
        self.assertEqual(c.state, DRIVE)
        self.assertEqual(c.steering, 0.0)

    def test_09_eski_tespit_kullanilmaz(self):
        core = started_core()
        red = [Detection("light_red", 0.9, cx=640, h=150)]
        all_sensors(core, 0.05, dets=red)
        self.assertEqual(core.step(0.05).state, STOP)
        core.on_detections(0.06, [Detection("light_green", 0.9, cx=640, h=150)])
        core.on_lane(0.06, 0.0, 0.0, 2)
        core.on_obstacle(0.06, 3.0, True, False)
        self.assertEqual(core.step(0.06).state, DRIVE)

    def test_11_kavsakta_donuste_direksiyonu_durum_makinesi_verir(self):
        core = started_core()
        core.fsm.p["ENABLE_TURNS"] = True
        all_sensors(core, 0.05, lateral=0.10,
                    dets=[Detection("sign_turn_left", 0.9, cx=900, h=120)])
        core.step(0.05)
        all_sensors(core, 0.10, lateral=0.10)
        core.on_intersection(0.10, True)
        c = core.step(0.10)
        self.assertEqual(c.state, "TURN")
        self.assertAlmostEqual(c.steering, 0.30)        # PID degil, sabit sola donus

    # ---- aci hatasi (HEADING_GAIN, Esma) ------------------------------------
    def test_12_aci_kazanci_sifirsa_eskisi_gibi(self):
        core = started_core()                  # HEADING_GAIN varsayilan 0
        all_sensors(core, 0.05, lateral=0.0, heading=0.2)
        self.assertEqual(core.step(0.05).steering, 0.0)

    def test_13_serit_ileride_saga_donuyorsa_saga_doner(self):
        core = started_core(HEADING_GAIN=0.5)
        all_sensors(core, 0.05, lateral=0.0, heading=0.2)   # arac ortada, viraj saga
        c = core.step(0.05)
        self.assertAlmostEqual(c.steering, -0.1)            # eksi = saga
        all_sensors(core, 0.10, lateral=0.0, heading=-0.2)  # viraj sola
        self.assertGreater(core.step(0.10).steering, 0.0)

    def test_14_aci_ve_yanal_toplanir(self):
        core = started_core(HEADING_GAIN=0.5)
        all_sensors(core, 0.05, lateral=0.1, heading=0.2)
        self.assertAlmostEqual(core.step(0.05).steering, -0.2)   # -(0.1 + 0.5*0.2)

    def test_15_bozuk_aci_yok_sayilir(self):
        core = started_core(HEADING_GAIN=0.5)
        for bad in (float("nan"), float("inf"), None):
            all_sensors(core, 0.05, lateral=0.1, heading=bad)
            self.assertAlmostEqual(core.step(0.05).steering, -0.1)

    # ---- virajda aci kazanci (VIRAJ_GAIN, 1 Aralik pist) ---------------------
    def test_15b_viraj_kazanci_yoksa_eskisi_gibi(self):
        core = started_core(HEADING_GAIN=0.15)
        for i in range(10):
            all_sensors(core, 0.05 * (i + 1), lateral=0.0, heading=0.5)
            c = core.step(0.05 * (i + 1))
        self.assertAlmostEqual(c.steering, -0.075)          # -(0.15 * 0.5)

    def test_15c_surekli_buyuk_acida_kazanc_artar(self):
        core = started_core(HEADING_GAIN=0.15, VIRAJ_GAIN=0.45)
        for i in range(20):                                 # 1 sn virajda
            all_sensors(core, 0.05 * (i + 1), lateral=0.0, heading=0.5)
            c = core.step(0.05 * (i + 1))
        self.assertAlmostEqual(c.steering, -0.225, places=3)  # -(0.45 * 0.5)

    def test_15d_tek_karelik_aci_ziplamasi_kazanci_acmaz(self):
        core = started_core(HEADING_GAIN=0.15, VIRAJ_GAIN=0.45)
        for i in range(10):                                 # duz yol
            all_sensors(core, 0.05 * (i + 1), lateral=0.0, heading=0.02)
            core.step(0.05 * (i + 1))
        all_sensors(core, 0.55, lateral=0.0, heading=0.56)  # tek karede ziplama
        self.assertAlmostEqual(core.step(0.55).steering, -0.15 * 0.56, places=3)

    def test_15e_duzde_viraj_kazanci_etkisiz(self):
        a = started_core(HEADING_GAIN=0.15)
        b = started_core(HEADING_GAIN=0.15, VIRAJ_GAIN=0.45)
        for i, h in enumerate([0.05, -0.1, 0.15, -0.2, 0.1] * 4):
            t = 0.05 * (i + 1)
            all_sensors(a, t, lateral=0.02, heading=h)
            all_sensors(b, t, lateral=0.02, heading=h)
            self.assertAlmostEqual(a.step(t).steering, b.step(t).steering)

    @unittest.skipIf(PIDController is None, "Esma'nin PID'i bu dalda yok")
    def test_16_gercek_pid_ile_viraj_yonu(self):
        core = started_core(PIDController(), HEADING_GAIN=0.3)
        all_sensors(core, 0.05, lateral=0.0, heading=0.3)
        self.assertLess(core.step(0.05).steering, 0.0)

    @unittest.skipIf(PIDController is None, "Esma'nin PID'i bu dalda yok")
    def test_10_gercek_pid_ile_yon(self):
        core = started_core(PIDController())
        all_sensors(core, 0.05, lateral=0.05)
        c = core.step(0.05)
        self.assertLess(c.steering, 0.0)
        self.assertGreaterEqual(c.steering, -0.34)


class TestDriverStation(unittest.TestCase):
    """Laptoptaki Driver Station: 0 bagli degil, 1 Disable, 2 Enable, 3 Teleop."""

    def ready_core(self):
        core = DecisionCore(FakePID())
        all_sensors(core, 0.0)
        core.step(0.0)
        return core

    def run_ds(self, core, t, value):
        all_sensors(core, t)
        core.on_ds(t, value)
        return core.step(t)

    def test_ds_01_enable_basla_sayilir(self):
        core = self.ready_core()
        self.assertEqual(self.run_ds(core, 0.05, 1).state, STOP)
        self.assertEqual(self.run_ds(core, 0.10, 2).state, DRIVE)
        self.assertEqual(self.run_ds(core, 0.15, 2).state, DRIVE)

    def test_ds_02_disable_durdurur_joystick_start_calismaz(self):
        core = self.ready_core()
        self.run_ds(core, 0.05, 1)
        self.run_ds(core, 0.10, 2)
        c = self.run_ds(core, 0.15, 1)
        self.assertEqual((c.state, c.speed), (STOP, 0.0))
        self.assertIn("Driver Station: Disable", c.reasons)
        core.on_joy(0.20, lb_pressed=False, start_pressed=True)   # Disable'dayken Start
        self.assertEqual(self.run_ds(core, 0.20, 1).state, STOP)

    def test_ds_03_baglanti_koparsa_durur(self):
        core = self.ready_core()
        self.run_ds(core, 0.05, 1)
        self.run_ds(core, 0.10, 2)
        all_sensors(core, 0.80)                    # 0,7 sn Driver Station mesaji yok
        c = core.step(0.80)
        self.assertEqual(c.state, STOP)
        self.assertIn("Driver Station baglantisi koptu", c.reasons)

    def test_ds_03b_kopunca_devam_acikken_surmeye_devam(self):
        core = DecisionCore(FakePID(), params={"DS_KOPUNCA_DEVAM": True})
        all_sensors(core, 0.0)
        core.step(0.0)
        self.run_ds(core, 0.05, 1)
        self.run_ds(core, 0.10, 2)
        all_sensors(core, 0.80)                    # baglanti koptu (NFR-05)
        c = core.step(0.80)
        self.assertEqual(c.state, DRIVE)
        self.assertNotIn("Driver Station baglantisi koptu", c.reasons)
        self.assertEqual(self.run_ds(core, 0.85, 2).state, DRIVE)   # geri geldi
        self.assertEqual(self.run_ds(core, 0.90, 1).state, STOP)    # Disable yine durdurur

    def test_ds_04_uygulama_kapaninca_durur(self):
        core = self.ready_core()
        self.run_ds(core, 0.05, 1)
        self.run_ds(core, 0.10, 2)
        self.assertEqual(self.run_ds(core, 0.15, 0).state, STOP)

    def test_ds_05_teleop_modunda_otonom_surmez_lb_yine_onde(self):
        core = self.ready_core()
        c = self.run_ds(core, 0.05, 3)
        self.assertEqual((c.state, c.speed), (STOP, 0.0))
        core.on_joy(0.10, lb_pressed=True, start_pressed=False)
        c = self.run_ds(core, 0.10, 3)
        self.assertEqual(c.state, MANUAL_OVERRIDE)
        self.assertFalse(c.publish)

    def test_ds_06_uygulama_yokken_eskisi_gibi_joystick(self):
        core = started_core()
        all_sensors(core, 0.05)
        self.assertEqual(core.step(0.05).state, DRIVE)

    def test_ds_07_bozuk_deger_yok_sayilir(self):
        core = self.ready_core()
        self.run_ds(core, 0.05, 2)
        self.assertEqual(self.run_ds(core, 0.10, 7).state, DRIVE)


class TestIntegralBirikmesi(unittest.TestCase):
    """Arac durmusken PID integrali biriktirmesin (19 Kasim, Esma)."""

    def test_odom_01_arac_durmussa_biriktirmez(self):
        pid = FakePID()
        core = started_core(pid, USE_ODOM=True)
        all_sensors(core, 0.05, lateral=0.08)
        core.on_odom(0.05, 0.0)
        core.step(0.05)
        self.assertFalse(pid.last_integrate)

    def test_odom_02_arac_gidiyorsa_biriktirir(self):
        pid = FakePID()
        core = started_core(pid)
        all_sensors(core, 0.05, lateral=0.08)
        core.on_odom(0.05, 0.28)
        core.step(0.05)
        self.assertTrue(pid.last_integrate)

    def test_odom_03_odom_yoksa_eskisi_gibi(self):
        pid = FakePID()
        core = started_core(pid)
        all_sensors(core, 0.05, lateral=0.08)
        core.step(0.05)
        self.assertTrue(pid.last_integrate)
        core.on_odom(0.10, 0.0)
        all_sensors(core, 0.80, lateral=0.08)         # odom 0,7 sn eski
        core.step(0.80)
        self.assertTrue(pid.last_integrate)

    @unittest.skipIf(PIDController is None, "pid_controller yok")
    def test_odom_04_gercek_pid_ile_direksiyon_kaymaz(self):
        pid = PIDController()
        core = started_core(pid, USE_ODOM=True)
        first = None
        for i in range(1, 400):                      # 20 sn, arac duruyor, sabit -8 cm
            t = i * 0.05
            all_sensors(core, t, lateral=-0.08)
            core.on_odom(t, 0.0)
            c = core.step(t)
            if i == 20:                              # filtre ve turev oturduktan sonra (1. sn)
                first = c.steering
        # Integral birikseydi 19 sn'de direksiyon ~0,08 rad daha kayardi
        self.assertAlmostEqual(c.steering, first, places=3)

    def test_odom_05_odom_bozuk_ama_rb_birakilmis(self):
        # 23 Kasim: odom hep 0,864 dedi. RB birakilinca arac duruyor, integral birikmemeli.
        pid = FakePID()
        core = started_core(pid)
        core.on_joy(0.05, lb_pressed=False, start_pressed=False, rb_pressed=False)
        all_sensors(core, 0.05, lateral=0.08)
        core.on_odom(0.05, 0.864)
        c = core.step(0.05)
        self.assertGreater(c.speed, 0.0)
        self.assertFalse(pid.last_integrate)

    def test_odom_06_rb_basili_ve_hiz_yeterli_biriktirir(self):
        pid = FakePID()
        core = started_core(pid)
        core.on_joy(0.05, lb_pressed=False, start_pressed=False, rb_pressed=True)
        all_sensors(core, 0.05, lateral=0.08)
        core.on_odom(0.05, 0.864)
        core.step(0.05)
        self.assertTrue(pid.last_integrate)

    def test_odom_07_hiz_motor_sinirinin_altinda(self):
        # Odom bozuk (0,864), RB basili, ama karar 0,15 veriyor: motor donmez.
        pid = FakePID()
        core = DecisionCore(pid, fsm=DecisionFSM({"SPEED_DRIVE": 0.15}))
        all_sensors(core, 0.0)
        core.on_joy(0.0, lb_pressed=False, start_pressed=True)
        core.step(0.0)
        core.on_joy(0.05, lb_pressed=False, start_pressed=False, rb_pressed=True)
        all_sensors(core, 0.05, lateral=0.08)
        core.on_odom(0.05, 0.864)
        c = core.step(0.05)
        self.assertAlmostEqual(c.speed, 0.15)
        self.assertFalse(pid.last_integrate)

    def test_odom_08_rb_bilgisi_yoksa_engellemez(self):
        # /joy hic gelmediyse (RB bilinmiyor) eski davranis: odometriye bakar.
        pid = FakePID()
        core = started_core(pid)
        all_sensors(core, 0.05, lateral=0.08)
        core.step(0.05)
        self.assertTrue(pid.last_integrate)

    def test_odom_09_varsayilan_odometriye_bakmaz(self):
        # 24 Kasim (Esma): VESC 0,15'te hep 0 diyor ama arac suruyor. Odometri integrali engellemesin.
        pid = FakePID()
        core = started_core(pid)
        core.on_joy(0.05, lb_pressed=False, start_pressed=False, rb_pressed=True)
        all_sensors(core, 0.05, lateral=0.08)
        core.on_odom(0.05, 0.0)
        core.step(0.05)
        self.assertTrue(pid.last_integrate)


class TestEngelKilidi(unittest.TestCase):
    """26 Kasim: tampona yaklasan engel govde filtresine dusup "yok" oluyordu, arac carpti."""

    def enabled_core(self, **params):
        core = DecisionCore(FakePID(), params=params or None)
        for t, v in ((0.0, 1), (0.05, 2), (0.10, 2)):
            all_sensors(core, t)
            core.on_ds(t, v)
            core.step(t)
        return core

    def step(self, core, t, obstacle, ds=2):
        all_sensors(core, t, obstacle=obstacle)
        core.on_ds(t, ds)
        return core.step(t)

    def test_kilit_01_yakindaki_engel_kaybolunca_durur(self):
        core = self.enabled_core()
        self.step(core, 0.15, 0.28)
        c = self.step(core, 0.20, 10.0)             # engel bir anda "yok"
        self.assertEqual((c.state, c.speed), (STOP, 0.0))
        self.assertTrue(any("kayboldu" in r for r in c.reasons))
        c = self.step(core, 2.00, 10.0)             # sonra da devam etmez
        self.assertEqual(c.state, STOP)

    def test_kilit_02_yeniden_enable_ile_devam(self):
        core = self.enabled_core()
        self.step(core, 0.15, 0.28)
        self.step(core, 0.20, 10.0)
        self.step(core, 0.25, 10.0, ds=1)           # Disable
        c = self.step(core, 0.30, 10.0, ds=2)       # Enable
        self.assertEqual(c.state, SLOW_DOWN)        # once 0,8 sn yavas (engel az once yakindaydi)
        self.assertEqual(self.step(core, 1.20, 10.0).state, DRIVE)

    def test_kilit_03_uzaklasan_engel_kilitlemez(self):
        core = self.enabled_core()
        t = 0.15
        for d in (0.28, 0.40, 0.50, 0.58, 0.68, 0.80, 0.95, 1.30, 10.0, 10.0):
            c = self.step(core, t, d)
            t += 0.1
        self.assertNotEqual(c.state, STOP)
        self.assertEqual(self.step(core, t + 1.0, 10.0).state, DRIVE)

    def test_kilit_04_joystick_start_ile_de_acilir(self):
        core = started_core()                       # Driver Station yok
        all_sensors(core, 0.05, obstacle=0.28)
        core.step(0.05)
        all_sensors(core, 0.10, obstacle=10.0)
        self.assertEqual(core.step(0.10).state, STOP)
        all_sensors(core, 0.15, obstacle=10.0)
        core.on_joy(0.15, lb_pressed=False, start_pressed=True)
        self.assertEqual(core.step(0.15).state, SLOW_DOWN)    # kilit acildi, kisa sure yavas
        all_sensors(core, 1.0, obstacle=10.0)
        self.assertEqual(core.step(1.0).state, DRIVE)

    def test_kilit_05_kapaliyken_eski_davranis(self):
        core = self.enabled_core(ENABLE_CLOSE_LATCH=False)
        self.step(core, 0.15, 0.28)
        self.assertNotEqual(self.step(core, 0.20, 10.0).state, STOP)

    def test_kilit_07_0_6_m_den_sicrama_da_kilitler(self):
        # 26 Kasim 17:06 kaydi: 0,54 / 0,61 m'de STOP, sonra 1,42 m "uzak" -> arac gitmisti
        core = self.enabled_core()
        self.step(core, 0.15, 0.54)
        self.step(core, 0.25, 0.58)
        c = self.step(core, 0.35, 1.42)
        self.assertEqual((c.state, c.speed), (STOP, 0.0))

    def test_kilit_08_lb_ile_durmusken_kilit_kurulmaz(self):
        # Sanal tur (tests/test_integration_lap.py): LB'ye basilip engel kaldirilinca arac zaten
        # "basla" bekliyor; ayrica kilit mesaji cikmasin.
        core = self.enabled_core()
        self.step(core, 0.15, 0.40)
        core.on_joy(0.20, lb_pressed=True, start_pressed=False)
        all_sensors(core, 0.20, obstacle=0.40)
        core.step(0.20)
        core.on_joy(0.30, lb_pressed=False, start_pressed=False)
        all_sensors(core, 0.30, obstacle=5.0)
        c = core.step(0.30)
        self.assertEqual(c.state, STOP)
        self.assertFalse(any("kayboldu" in r for r in c.reasons), c.reasons)

    def test_kilit_06_engel_bilgisi_yokken_tetiklenmez(self):
        core = self.enabled_core()
        core.on_obstacle(0.15, float("nan"), True, False)   # bozuk mesaj
        self.assertEqual(self.step(core, 0.20, 10.0).state, DRIVE)


if __name__ == "__main__":
    unittest.main(verbosity=2)


class TestParkAci(unittest.TestCase):
    """2 Aralik: parkta cebe kaydiktan sonra burun saga bakiyorsa sola duzeltsin."""

    def _park_adimi(self, kazanc):
        core = started_core(HEADING_GAIN=0.15, PARK_HEADING_GAIN=kazanc)

        class Kaydirma:                       # cebe kayma bitmis (0,52 m'de)
            active = True
            def offset(self, t):
                return 0.52
            def apply(self, lateral, t):      # olcum zaten cebin ortasina gore
                return lateral
        core.offset = Kaydirma()
        asil = core.fsm.update

        def park_karari(inp):
            d = asil(inp)
            d.state, d.speed = "PARK", 0.2
            return d
        core.fsm.update = park_karari
        all_sensors(core, 0.05, lateral=0.0, heading=-0.5)   # burun 0,5 rad saga
        return core.step(0.05).steering

    def test_kapaliyken_eskisi_gibi(self):
        self.assertAlmostEqual(self._park_adimi(0.0), 0.075)  # -(0.15 x -0.5)

    def test_acikken_sola_daha_guclu(self):
        self.assertAlmostEqual(self._park_adimi(0.6), 0.30)   # -(0.6 x -0.5)


class TestPlanliPark(unittest.TestCase):
    """3 Aralik: parkta cizgiler kaybolunca direksiyon 0 kaliyor, arac capraz gidiyordu.
    PARK_PLANLI: saga S cizerek kay, burnu duzelt, cepte duz git (cizgi gerekmez)."""

    def _surus(self, planli, adim=0.05, sure=6.0, dingil=0.35, hiz=0.86):
        import math
        core = started_core(PARK_PLANLI=planli, VIRAJ_GAIN=0.0)
        asil = core.fsm.update
        bas = {"t": None}

        def park_karari(inp):
            d = asil(inp)
            d.state, d.speed = "PARK", 0.25
            if bas["t"] is None:
                bas["t"] = inp.t
                d.lane_cmd = "park"
            return d
        core.fsm.update = park_karari
        y = psi = 0.0                       # gercek konum: + y = sag, + psi = saga donuk
        t, dir_, sebepler = 0.0, 0.0, []
        while t < sure:
            t += adim
            psi += hiz * adim / dingil * math.tan(-dir_)
            y += hiz * adim * math.sin(psi)
            all_sensors(core, t, lateral=0.0, lines=0)       # cepte cizgi yok
            core.on_odom(t, hiz)
            c = core.step(t)
            dir_ = c.steering
            sebepler += c.reasons
        return y, psi, sebepler

    def test_kapaliyken_eski_yontem(self):
        y, psi, sebepler = self._surus(False)
        self.assertFalse(any("planli park" in s for s in sebepler))

    def test_acikken_saga_kayar_ve_duz_kalir(self):
        y, psi, sebepler = self._surus(True)
        self.assertTrue(any("planli park" in s for s in sebepler))
        self.assertAlmostEqual(y, 0.52, delta=0.08)      # cebin ortasi
        self.assertLess(abs(psi), 0.08)                  # burun duz

    def test_park_bitince_plan_birakilir(self):
        core = started_core(PARK_PLANLI=True)
        core._park_baslat(0.05)
        self.assertTrue(core._park_plan_aktif())
        all_sensors(core, 0.1)
        core.step(0.1)                                   # durum PARK degil (DRIVE)
        self.assertIsNone(core.park_plan)


class TestVirajKapaliSure(unittest.TestCase):
    def test_varsayilan_15_sn(self):
        self.assertEqual(DecisionCore(FakePID()).p["VIRAJ_KAPALI_BOZUK_S"], 1.5)


class TestPlanliParkKutu(unittest.TestCase):
    """2 Aralik: kutu parkin 1,5-2,0 m'sinde goruluyor; planli S 2,2 m. S bitmeden durmasin."""

    def _fsm_kay(self):
        fsm = DecisionFSM(dict(OBST_CONFIRM_S=0.0, PARK_STOP_M=1.00))
        fsm.started = True
        fsm.park_phase, fsm.park_dist = "kay", 1.5
        return fsm

    def _guncelle(self, fsm, d, kayiyor):
        from state_machine import Inputs
        return fsm._park_update(Inputs(t=10.0, line_count=2, obstacle_m=d, park_kayiyor=kayiyor))

    def test_s_bitmeden_kutu_1m_durdurmaz(self):
        fsm = self._fsm_kay()
        self.assertEqual(self._guncelle(fsm, 0.9, True), "kay")

    def test_s_bitmeden_cok_yakin_kutu_durdurur(self):
        fsm = self._fsm_kay()
        self.assertIsNone(self._guncelle(fsm, 0.4, True))
        self.assertTrue(fsm.parked)

    def test_eski_yontemde_kutu_1m_durdurur(self):
        fsm = self._fsm_kay()
        self._guncelle(fsm, 0.9, False)
        self.assertIsNone(self._guncelle(fsm, 0.9, False))


class TestPlanliParkZed(unittest.TestCase):
    """3 Aralik pist olcumu: sola komutun ~1,4 kati, saga ~1,13 kati donuyor, gercek hiz ~0,72,
    odometri 0,864. ZED konumu verilince planli park yine cebin ortasina duz girmeli."""

    def _surus(self, zed):
        import math
        core = started_core(PARK_PLANLI=True, PARK_GECIS_M=1.8, VIRAJ_GAIN=0.0)
        if "zed_konum" not in core.bozuk_yol.p:
            self.skipTest("ZED olcumu (#64) bu dalda yok")
        asil = core.fsm.update
        bas = {"t": None}

        def park_karari(inp):
            d = asil(inp)
            d.state, d.speed = "PARK", 0.25
            if bas["t"] is None:
                bas["t"] = inp.t
                d.lane_cmd = "park"
            return d
        core.fsm.update = park_karari
        x = y = psi = 0.0                   # gercek: y + = sag, psi + = saga donuk
        t, dir_, v, L = 0.0, 0.0, 0.72, 0.33
        while t < 6.0:
            t += 0.05
            gercek = dir_ * (1.4 if dir_ > 0 else 1.13)          # sol fazla kiriliyor
            gercek = max(-0.30, min(0.43, gercek))
            psi += v * 0.05 / L * math.tan(-gercek)
            x += v * 0.05 * math.cos(psi)
            y += v * 0.05 * math.sin(psi)
            if zed:
                core.on_pose(t, x, -y, -psi)                    # ROS: y sola, yaw sola +
            all_sensors(core, t, lateral=0.0, lines=0)
            core.on_odom(t, 0.864)
            dir_ = core.step(t).steering
        return y, psi

    def test_zed_ile_cebin_ortasina_duz(self):
        y, psi = self._surus(True)
        self.assertAlmostEqual(y, 0.52, delta=0.06)
        self.assertLess(abs(psi), 0.06)
