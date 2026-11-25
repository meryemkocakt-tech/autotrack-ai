"""Zikzaga karsi PID korumalari (24 Kasim pist) - Esma.

24 Kasim: direksiyon bir karede 0, sonrakinde -0,3; tam kiriklar arasinda gidip geliyor.
Sebeplerden biri: tek karelik serit kaybinda PID 0 dondurup sifirlaniyordu.
"""
import math
import unittest

from pid_controller import PIDController

DT = 1.0 / 15.0          # serit dugumu ~15 Hz


def run(pid, errors, lines=None, t0=0.0):
    out, t = [], t0
    for i, e in enumerate(errors):
        out.append(pid.compute(e, 2 if lines is None else lines[i], t))
        t += DT
    return out


class TestHoldLost(unittest.TestCase):
    def test_eski_davranis_kayipta_sifir(self):
        pid = PIDController(Kp=1.5, Ki=0.0, Kd=0.0)
        out = run(pid, [0.1, 0.1, None, 0.1], lines=[2, 2, 0, 2])
        self.assertAlmostEqual(out[1], -0.15)
        self.assertEqual(out[2], 0.0)                 # eski: tek karede 0'a dusuyor

    def test_kisa_kayipta_son_komut_tutulur(self):
        pid = PIDController(Kp=1.5, Ki=0.0, Kd=0.0, hold_lost=0.3)
        out = run(pid, [0.1, 0.1, None, 0.1], lines=[2, 2, 0, 2])
        self.assertAlmostEqual(out[2], out[1])        # 0'a dusmedi
        self.assertAlmostEqual(out[3], -0.15)

    def test_uzun_kayipta_sifirlanir(self):
        pid = PIDController(Kp=1.5, Ki=0.05, Kd=0.0, hold_lost=0.3)
        run(pid, [0.1] * 5)
        t = 5 * DT
        self.assertNotEqual(pid.compute(None, 0, t), 0.0)
        self.assertNotEqual(pid.compute(None, 0, t + 0.2), 0.0)
        self.assertEqual(pid.compute(None, 0, t + 0.35), 0.0)   # 0,3 s doldu
        self.assertEqual(pid.integral, 0.0)                      # sifirlandi

    def test_tutma_integrali_buyutmez(self):
        pid = PIDController(Kp=1.5, Ki=0.05, Kd=0.0, hold_lost=0.3)
        run(pid, [0.1] * 5)
        before = pid.integral
        pid.compute(None, 0, 5 * DT)
        pid.compute(None, 0, 5 * DT + 0.1)
        self.assertEqual(pid.integral, before)

    def test_ilk_karede_kayip_sifir(self):
        pid = PIDController(hold_lost=0.3)
        self.assertEqual(pid.compute(None, 0, 0.0), 0.0)   # tutulacak komut yok


class TestTurev(unittest.TestCase):
    def test_varsayilan_turev_eskisi_gibi(self):
        pid = PIDController(Kp=0.0, Ki=0.0, Kd=0.3, filter_window=1)
        out = run(pid, [0.0, 0.02])
        self.assertAlmostEqual(out[1], -0.3 * 0.02 / DT)

    def test_ziplamada_turev_patlamaz(self):
        eski = PIDController(Kp=1.0, Ki=0.0, Kd=0.3, filter_window=1)
        yeni = PIDController(Kp=1.0, Ki=0.0, Kd=0.3, filter_window=1, d_jump=0.10)
        seq = [0.0, 0.0, 0.15]                        # tek karede 15 cm atlama
        self.assertAlmostEqual(run(eski, seq)[2], -0.34)          # eski: tam kirik
        self.assertAlmostEqual(run(yeni, seq)[2], -0.15)          # yeni: sadece P

    def test_kucuk_degisimde_turev_calisir(self):
        pid = PIDController(Kp=0.0, Ki=0.0, Kd=0.3, filter_window=1, d_jump=0.10)
        out = run(pid, [0.0, 0.02])
        self.assertAlmostEqual(out[1], -0.3 * 0.02 / DT)

    def test_suzgec_ilk_adimi_yumusatir(self):
        sert = PIDController(Kp=0.0, Ki=0.0, Kd=0.3, filter_window=1)
        yumusak = PIDController(Kp=0.0, Ki=0.0, Kd=0.3, filter_window=1, d_tau=0.1)
        seq = [0.0, 0.02, 0.02, 0.02]
        a, b = run(sert, seq), run(yumusak, seq)
        self.assertLess(abs(b[1]), abs(a[1]))
        self.assertGreater(abs(b[2]), 0.0)                       # sonra yavasca soner

    def test_turev_ust_siniri(self):
        pid = PIDController(Kp=0.0, Ki=0.0, Kd=0.3, filter_window=1, d_max=0.05)
        out = run(pid, [0.0, 0.05])
        self.assertAlmostEqual(out[1], -0.05)

    def test_bozuk_ayar_kapali_sayilir(self):
        for bad in (None, "abc", float("nan"), float("inf")):
            pid = PIDController(Kp=0.0, Ki=0.0, Kd=0.3, filter_window=1,
                                d_jump=bad, d_tau=bad, d_max=bad, hold_lost=bad)
            out = run(pid, [0.0, 0.02])
            self.assertAlmostEqual(out[1], -0.3 * 0.02 / DT)
            self.assertEqual(pid.compute(None, 0, 1.0), 0.0)

    def test_reset_suzgeci_temizler(self):
        pid = PIDController(Kp=0.0, Ki=0.0, Kd=0.3, filter_window=1, d_tau=0.1)
        run(pid, [0.0, 0.05, 0.1])
        pid.reset()
        self.assertEqual(pid.d_filtered, 0.0)
        self.assertEqual(pid.last_output, 0.0)


class TestSimulasyon(unittest.TestCase):
    """pid_sim: zıplayan ölçüm + tek karelik kayıplarla düzlük (6,5 m)."""

    def surus(self, pid_kwargs, kp, kd):
        from pid_sim import simulate
        length = 2 * 8.0 + 2 * math.pi * 1.8
        return simulate(kp=kp, ki=0.05, kd=kd, speed=0.3, straight=8.0, radius=1.8,
                        direction="sag", delay=0.25, laps=6.5 / length, start_offset=0.10,
                        spike_prob=0.15, spike_size=0.15, lat_ahead=0.2, servo_tau=0.15,
                        dropout_prob=0.15, pid_kwargs=pid_kwargs)

    def test_korumalarla_direksiyon_daha_az_zipliyor(self):
        yeni_ayar = dict(hold_lost=0.3, d_jump=0.10, d_tau=0.10, d_max=0.15)
        for kp, kd in ((1.5, 0.3), (1.0, 0.1)):
            eski = self.surus(None, kp, kd)
            yeni = self.surus(yeni_ayar, kp, kd)
            self.assertTrue(yeni["tamamlandi"])
            self.assertLess(yeni["direksiyon_ziplama"], eski["direksiyon_ziplama"] / 2)
            self.assertLessEqual(yeni["direksiyon_sinirda_%"], eski["direksiyon_sinirda_%"])
            self.assertLessEqual(yeni["rms_sapma_cm"], eski["rms_sapma_cm"] + 1.0)


if __name__ == "__main__":
    unittest.main()
