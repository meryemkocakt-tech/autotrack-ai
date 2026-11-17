"""
analyze_run.py testleri (ROS gerekmez). Calistirmak icin (bu klasorde):
    python3 test_analyze_run.py
"""
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from telemetry_core import TelemetryLogger   # noqa: E402
from analyze_run import analyze, markdown    # noqa: E402


def make_run(path, plan):
    """plan: (sure_sn, alanlar) listesi; 10 Hz satir yazar."""
    log = TelemetryLogger(path)
    t = 0.0
    for dur, fields in plan:
        log.set(**fields)
        for _ in range(int(round(dur * 10))):
            log.write(t)
            t += 0.1
    log.close()


BASE = dict(state="DRIVE", reasons="", manual=False, speed_cmd=0.3, steering_cmd=0.0,
            speed_out=0.3, lateral_error_m=0.02, line_count=2, odom_speed_mps=0.3,
            camera_fps=15.0, lane_fps=15.0, detections_fps=15.0, detection_latency_ms=89.0)


class TestAnaliz(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp()

    def run_of(self, plan):
        p = os.path.join(self.d, "run.csv")
        make_run(p, plan)
        return analyze(p)

    def test_duz_surus(self):
        r = self.run_of([(5, BASE)])
        self.assertAlmostEqual(r["serit_bulma_%"], 100.0)
        self.assertAlmostEqual(r["rms_sapma_cm"], 2.0)
        self.assertEqual(r["durus_sayisi"], 0)
        self.assertEqual(r["viraj_anlari"], [])

    def test_kisa_duruslar_sebebe_gore_sayilir(self):
        stop = dict(BASE, state="STOP", speed_cmd=0.0, speed_out=0.0, reasons="engel cok yakin")
        plan = [(2, BASE)]
        for _ in range(3):
            plan += [(0.2, stop), (1, BASE)]
        plan += [(3, dict(stop, reasons="dur levhasi")), (1, BASE)]
        r = self.run_of(plan)
        self.assertEqual(r["durus_sayisi"], 4)
        self.assertEqual(r["kisa_durus_sayisi"], 3)
        self.assertEqual(r["duruslar"]["engel cok yakin"]["sayi"], 3)
        self.assertEqual(r["duruslar"]["dur levhasi"]["sayi"], 1)

    def test_sebepteki_sayi_atilir(self):
        stop = dict(BASE, state="STOP", speed_out=0.0, reasons="serit kayip (1.6 sn)")
        r = self.run_of([(1, BASE), (2, stop), (1, BASE)])
        self.assertIn("serit kayip", r["duruslar"])

    def test_sag_viraj_sinirda_ve_serit_kayboldu(self):
        curve = dict(BASE, steering_cmd=-0.30, lateral_error_m=0.12)
        lost = dict(BASE, steering_cmd=-0.30, line_count=0, lateral_error_m=None)
        r = self.run_of([(2, BASE), (2, curve), (1, lost), (1, BASE)])
        self.assertEqual(len(r["viraj_anlari"]), 1)
        c = r["viraj_anlari"][0]
        self.assertEqual(c["yon"], "sag")
        self.assertTrue(c["serit_kayboldu"])
        self.assertGreaterEqual(c["sinirda_%"], 90)
        self.assertAlmostEqual(r["serit_kayip_toplam_s"], 1.0, places=1)

    def test_manuel_sure_sayilmaz(self):
        man = dict(BASE, manual=True, state="MANUAL_OVERRIDE")
        r = self.run_of([(3, BASE), (5, man)])
        self.assertAlmostEqual(r["otonom_hareket_s"], 3.0, places=1)

    def test_markdown_tablo(self):
        r = self.run_of([(3, BASE)])
        md = markdown([r, r])
        self.assertIn("| Şerit bulma (%) |", md)
        self.assertEqual(md.count("\n"), 2 + 14)


if __name__ == "__main__":
    unittest.main(verbosity=2)
