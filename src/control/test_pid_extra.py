import unittest

from pid_controller import PIDController


class TestPIDExtra(unittest.TestCase):
    def test_no_lane_returns_zero(self):
        """Cizgi sayisi 0 olunca direksiyon 0 olmali (PID sifirlanir)."""
        pid = PIDController()
        pid.compute(0.05, 2, current_time=0.0)
        self.assertEqual(pid.compute(0.05, 0, current_time=0.05), 0.0)

    def test_small_positive_error_turns_right(self):
        """Kucuk arti hata (serit ortasi sagda) -> kucuk negatif aci (saga don)."""
        pid = PIDController()
        out = pid.compute(0.10, 2, current_time=0.0)
        self.assertLess(out, 0.0)
        self.assertGreater(out, -0.34)


if __name__ == "__main__":
    unittest.main()
