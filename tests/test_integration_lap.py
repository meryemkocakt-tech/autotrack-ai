"""
AutoTrack AI - Arac olmadan entegrasyon testi: sanal bir pist turu (WP7)
Sorumlu: Meryem Nur Kocak

Bu test, ekibin kodlarini ROS ve arac olmadan birbirine baglar:
    sahte sensor bilgisi (Sevval ve Meryem Betul'un kanallari yerine)
      -> karar dugumunun beyni (decision_core + state_machine, Meryem Nur)
      -> direksiyon (Esma'nin PID'i; bu dalda yoksa sahte PID)
      -> telemetri dosyasi ve ozeti (Meryem Nur)
Sonra ozetten turun dogru gectigini kontrol eder.

Calistirma (proje klasorunde):
    python3 tests/test_integration_lap.py
"""

import os
import sys
import tempfile
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
for sub in ("decision", "telemetry", "control"):
    sys.path.insert(0, os.path.join(ROOT, "src", sub))

from decision_core import DecisionCore           # noqa: E402
from state_machine import Detection              # noqa: E402
from telemetry_core import TelemetryLogger       # noqa: E402
from telemetry_summary import summarize          # noqa: E402

try:
    from pid_controller import PIDController     # Esma
    PID_NAME = "Esma'nin PID'i"
except ImportError:
    PIDController = None
    PID_NAME = "sahte PID"


class FakePID:
    def compute(self, error, cizgi_sayisi=2, current_time=None):
        if cizgi_sayisi == 0 or error is None:
            return 0.0
        return max(-0.34, min(0.34, -1.0 * error))

    def reset(self):
        pass


def world(t):
    """Pistte t. saniyede sensorlerin ne gordugu."""
    lines, lateral, obstacle, dets, lb, start = 2, 0.03, 5.0, [], False, False
    if t < 0.1:
        start = True
    if 5 <= t < 7:
        dets = [Detection("sign_pedestrian_crossing", 0.9, cx=900, h=120)]
    if 10 <= t < 13:
        dets = [Detection("light_red", 0.92, cx=700, h=120)]
    if 13 <= t < 15:
        dets = [Detection("light_green", 0.9, cx=700, h=120)]
    if 18 <= t < 20:
        dets = [Detection("sign_stop", 0.95, cx=900, h=150)]
    if 25 <= t < 27:
        obstacle = 0.40
    if 30 <= t < 31:
        lb = True
    if 32 <= t < 32.1:
        start = True
    if 35 <= t < 37:
        lines = 0
    return lines, lateral, obstacle, dets, lb, start


class TestSanalTur(unittest.TestCase):

    def test_tam_tur(self):
        pid = PIDController() if PIDController else FakePID()
        core = DecisionCore(pid)
        path = os.path.join(tempfile.mkdtemp(), "run_sanal_tur.csv")
        log = TelemetryLogger(path)

        steps = int(40.0 / 0.05)
        for i in range(steps):
            t = round(i * 0.05, 3)
            lines, lateral, obstacle, dets, lb, start = world(t)
            core.on_joy(t, lb, start)
            core.on_lane(t, lateral, 0.0, lines)
            core.on_obstacle(t, obstacle, True, False)
            core.on_detections(t, dets)
            cmd = core.step(t)

            # Her adimda guvenlik: duruyorsa hiz ve direksiyon 0, manuelde komut yok
            if cmd.state == "STOP":
                self.assertEqual((cmd.speed, cmd.steering), (0.0, 0.0))
            if cmd.state == "MANUAL_OVERRIDE":
                self.assertFalse(cmd.publish)
            if cmd.publish and cmd.speed:
                self.assertLessEqual(abs(cmd.steering), 0.34)

            log.set(state=cmd.state, reasons="; ".join(cmd.reasons),
                    manual=lb, speed_cmd=cmd.speed, steering_cmd=cmd.steering,
                    lateral_error_m=lateral, line_count=lines, obstacle_m=obstacle,
                    detections=" ".join("%s:%.2f" % (d.cls, d.score) for d in dets))
            log.write(t)
        log.close()

        s = summarize(path)
        reasons = [st["reason"] for st in s["stops"]]
        print("\n  [%s] duruslar:" % PID_NAME)
        for st in s["stops"]:
            print("   %5.1f sn, %4.1f sn: %s" % (st["start_s"], st["duration_s"], st["reason"]))

        # Turda beklenen 5 durus, bu sirayla:
        expected = ["kirmizi/sari isik", "dur levhasi", "engel cok yakin",
                    "basla komutu bekleniyor", "serit kayip"]
        self.assertEqual(len(reasons), len(expected), reasons)
        for got, want in zip(reasons, expected):
            self.assertIn(want, got)

        # Dur levhasinda yaklasik 3 sn beklendi
        self.assertAlmostEqual(s["stops"][1]["duration_s"], 3.0, delta=0.1)
        # Manuelde ~1 sn gecti, yavaslama da oldu (yaya gecidi, engel, serit)
        self.assertAlmostEqual(s["time_in_state"]["MANUAL_OVERRIDE"], 1.0, delta=0.1)
        self.assertGreater(s["time_in_state"]["SLOW_DOWN"], 2.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
