import unittest
from pid_controller import PIDController

class TestPIDController(unittest.TestCase):
    def setUp(self):
        self.pid = PIDController(Kp=0.002, Ki=0.0001, Kd=0.0005, max_steering=0.34)

    def test_zero_error(self):
        """Sıfır hatada direksiyon açısı 0 radyan olmalı."""
        output = self.pid.compute(error=0.0, current_time=1.0)
        self.assertAlmostEqual(output, 0.0, places=4)

    def test_positive_error_steering_limit(self):
        """Büyük hatada sınır olan ±0.34 radyan geçilmemeli."""
        output = self.pid.compute(error=500.0, current_time=1.0)
        self.assertEqual(output, -0.34)

    def test_negative_error_steering_limit(self):
        """Büyük negatif hatada pozitif limit doyumu test edilir."""
        output = self.pid.compute(error=-500.0, current_time=1.0)
        self.assertEqual(output, 0.34)

    def test_reset(self):
        """Reset sonrası integral birikimi temizlenmeli."""
        self.pid.compute(error=100.0, current_time=1.0)
        self.pid.reset()
        self.assertEqual(self.pid.integral, 0.0)
        self.assertIsNone(self.pid.last_time)

if __name__ == '__main__':
    unittest.main()
