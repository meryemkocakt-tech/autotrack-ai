"""Integral birikmesi (anti-windup) testleri - Esma, 19 Kasim pist gunu.

19 Kasim'da arac dururken (RB birakilmis, karar dugumu hala DRIVE) sapma sabit
-8.4 cm kaldi; I terimi 44 sn'de direksiyonu 0.13'ten 0.31'e tasidi.
"""
import unittest

from pid_controller import PIDController


def _run(pid, error, seconds, hz=10.0, integrate=True):
    out, t = 0.0, 0.0
    for _ in range(int(seconds * hz)):
        out = pid.compute(error, 2, current_time=t, integrate=integrate)
        t += 1.0 / hz
    return out


class TestWindup(unittest.TestCase):
    def test_19kasim_eski_davranis_sinira_dayaniyordu(self):
        """Sinirsiz integral (eski kod) 19 Kasim'daki gibi ~0.31'e cikar."""
        pid = PIDController(Kp=1.5, Ki=0.05, Kd=0.1, i_max=None)
        out = _run(pid, -0.084, 44)
        self.assertGreater(out, 0.30)

    def test_19kasim_i_max_ile_sinirli(self):
        """i_max=0.1: cikti en fazla P + 0.1 = 0.126 + 0.1 olur."""
        pid = PIDController(Kp=1.5, Ki=0.05, Kd=0.1, i_max=0.1)
        out = _run(pid, -0.084, 44)
        self.assertLessEqual(out, 1.5 * 0.084 + 0.1 + 1e-9)
        self.assertAlmostEqual(abs(pid.Ki * pid.integral), 0.1, places=6)

    def test_integrate_false_integrali_dondurur(self):
        """Arac hareket etmiyorsa (integrate=False) integral degismez."""
        pid = PIDController(Kp=1.5, Ki=0.05, Kd=0.1)
        _run(pid, 0.05, 2)
        frozen = pid.integral
        out = _run(pid, -0.084, 44, integrate=False)
        self.assertEqual(pid.integral, frozen)
        # P (+0.126) ve donmus I terimi (5 cm x 2 sn birikimi, ters yonde) toplami
        self.assertAlmostEqual(out, 1.5 * 0.084 - 0.05 * frozen, places=6)

    def test_ki_sifir_sorunsuz(self):
        """Ki=0 iken sinirlama bolme hatasi vermemeli."""
        pid = PIDController(Kp=1.5, Ki=0.0, Kd=0.1)
        out = _run(pid, -0.084, 5)
        self.assertAlmostEqual(out, 1.5 * 0.084, places=6)

    def test_kucuk_hatada_davranis_degismez(self):
        """Sinira ulasmayan kisa surelerde eski ve yeni ayni sonucu verir."""
        a = PIDController(Kp=1.5, Ki=0.05, Kd=0.1, i_max=None)
        b = PIDController(Kp=1.5, Ki=0.05, Kd=0.1, i_max=0.1)
        for i, e in enumerate([0.02, 0.05, -0.03, 0.04, 0.01] * 10):
            t = i * 0.1
            self.assertAlmostEqual(a.compute(e, 2, t), b.compute(e, 2, t), places=9)

    def test_reset_sonrasi_temiz(self):
        pid = PIDController(Kp=1.5, Ki=0.05, Kd=0.1)
        _run(pid, -0.084, 44)
        pid.reset()
        self.assertEqual(pid.integral, 0.0)


if __name__ == "__main__":
    unittest.main()
