"""
Telemetri testleri (ROS gerekmez). Calistirmak icin (bu klasorde):
    python3 test_telemetry.py
"""

import csv
import os
import tempfile
import unittest

from telemetry_core import TelemetryLogger, COLUMNS
from telemetry_summary import summarize


def read_rows(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


class TestTelemetri(unittest.TestCase):

    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.path = os.path.join(self.dir, "logs", "run_test.csv")

    def test_01_dosya_ve_basliklar_olusur(self):
        log = TelemetryLogger(self.path)
        log.close()
        with open(self.path) as f:
            self.assertEqual(f.readline().strip().split(","), COLUMNS)

    def test_02_son_deger_her_satira_yazilir(self):
        log = TelemetryLogger(self.path)
        log.set(state="DRIVE", speed_cmd=0.5)
        log.write(100.0)
        log.write(100.1)                       # yeni mesaj gelmedi: ayni degerler
        log.set(state="STOP", speed_cmd=0.0, reasons="kirmizi/sari isik")
        log.write(100.2)
        log.close()
        rows = read_rows(self.path)
        self.assertEqual([r["state"] for r in rows], ["DRIVE", "DRIVE", "STOP"])
        self.assertEqual([r["t_s"] for r in rows], ["0.0", "0.1", "0.2"])
        self.assertEqual(rows[2]["reasons"], "kirmizi/sari isik")

    def test_03_bozuk_ve_bos_degerler_bos_hucre_olur(self):
        log = TelemetryLogger(self.path)
        log.set(lateral_error_m=float("nan"), obstacle_m=float("inf"), manual=True)
        log.write(0.0)
        log.close()
        r = read_rows(self.path)[0]
        self.assertEqual((r["lateral_error_m"], r["obstacle_m"], r["state"]), ("", "", ""))
        self.assertEqual(r["manual"], "1")

    def test_04_yanlis_sutun_adi_hata_verir(self):
        log = TelemetryLogger(self.path)
        with self.assertRaises(KeyError):
            log.set(hiz=0.5)
        log.close()

    def test_05_ozet_modlari_ve_duruslari_bulur(self):
        log = TelemetryLogger(self.path)
        plan = ([("DRIVE", "yol acik")] * 20 +
                [("STOP", "kirmizi/sari isik")] * 30 +
                [("DRIVE", "yol acik")] * 10 +
                [("STOP", "dur levhasi")] * 30 +
                [("SLOW_DOWN", "yaya var")] * 10)
        for i, (state, reason) in enumerate(plan):
            log.set(state=state, reasons=reason)
            log.write(i * 0.1)
        log.close()
        s = summarize(self.path)
        self.assertEqual(s["changes"], 4)
        self.assertEqual(len(s["stops"]), 2)
        self.assertEqual(s["stops"][0]["reason"], "kirmizi/sari isik")
        self.assertAlmostEqual(s["stops"][0]["start_s"], 2.0)
        self.assertAlmostEqual(s["stops"][0]["duration_s"], 3.0)
        self.assertAlmostEqual(s["time_in_state"]["STOP"], 6.0)

    def test_07_fps_olcer(self):
        from telemetry_core import RateMeter
        r = RateMeter()
        for i in range(15):                     # 1 sn icinde 15 mesaj
            r.tick(10.0 + i / 15.0)
        self.assertEqual(r.rate(10.99), 15.0)
        self.assertEqual(r.rate(12.5), 0.0)     # mesaj kesildi

    def test_06_bos_dosya_ozeti_cokmez(self):
        TelemetryLogger(self.path).close()
        self.assertEqual(summarize(self.path)["stops"], [])


if __name__ == "__main__":
    unittest.main(verbosity=2)
