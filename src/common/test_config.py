"""
Ayar dosyasi testleri. Calistirmak icin (bu klasorde):
    python3 test_config.py
Ayar dosyasinda yazim hatasi varsa (ornek SPEED_DRVE) bu test yakalar.
"""

import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "decision"))
sys.path.insert(0, os.path.join(HERE, "..", "perception"))
sys.path.insert(0, os.path.join(HERE, "..", "control"))

from autotrack_config import load_config     # noqa: E402
from state_machine import PARAMS              # noqa: E402
from decision_core import CORE_PARAMS         # noqa: E402


class TestAyarDosyasi(unittest.TestCase):

    def setUp(self):
        self.cfg = load_config()

    def test_01_dosya_okunuyor(self):
        self.assertIn("topics", self.cfg)
        self.assertEqual(self.cfg["topics"]["drive_raw"], "/drive_raw")

    def test_02_karar_ayarlarinda_yazim_hatasi_yok(self):
        for key in self.cfg["decision"]:
            self.assertIn(key, PARAMS, "Bilinmeyen ayar: decision.%s" % key)
        for key in self.cfg["decision_core"]:
            self.assertIn(key, CORE_PARAMS, "Bilinmeyen ayar: decision_core.%s" % key)

    def test_03_pid_ayarlari_tam(self):
        self.assertEqual(set(self.cfg["pid"]),
                         {"Kp", "Ki", "Kd", "max_steering", "filter_window",
                          "hold_lost", "d_jump", "d_tau", "d_max", "tek_cizgi_tut"})

    def test_04_hiz_siniri_guvenli(self):
        self.assertLessEqual(self.cfg["speed_limiter"]["max_speed"], 0.87)
        self.assertLessEqual(self.cfg["decision"]["SPEED_DRIVE"],
                             self.cfg["speed_limiter"]["max_speed"])

    def test_05_pid_ayarlari_kurucuya_uyuyor(self):
        from pid_controller import PIDController
        PIDController(**self.cfg["pid"])

    def test_06_serit_ayarlari_gecerli(self):
        import serit_kusbakisi as K
        lane = dict(self.cfg["lane"])
        self.assertIn(lane.pop("yontem", "kusbakisi"), ("kusbakisi", "eski"))
        for key in lane:
            self.assertIn(key, K.AYAR, "Bilinmeyen ayar: lane.%s" % key)

    def test_07_engel_ayarlari_gecerli(self):
        import engel_tespiti as E
        for key in self.cfg["obstacle"]:
            self.assertIn(key.upper(), E.AYAR_ADLARI, "Bilinmeyen ayar: obstacle.%s" % key)

    def test_08_sollama_yonu_tutarli(self):
        self.assertEqual(str(self.cfg["decision"].get("AVOID_SIDE", "sag")),
                         str(self.cfg["obstacle"].get("yan_taraf", "sag")),
                         "decision.AVOID_SIDE ile obstacle.yan_taraf ayni olmali")

    def test_09_serit_kaydirma_ayarlari_gecerli(self):
        from lane_offset import LaneOffset
        LaneOffset(**self.cfg["lane_offset"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
