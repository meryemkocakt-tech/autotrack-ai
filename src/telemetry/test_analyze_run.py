"""analyze_run.py testleri: gorev basina basari (NFR-09). Sentetik telemetri CSV'si uretilir."""
import csv
import os
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import analyze_run as A          # noqa: E402
from telemetry_core import COLUMNS as FIELDS  # noqa: E402


def yaz(bolumler, hz=10):
    """bolumler: [(sure_s, state, reasons, ek_alanlar), ...] -> gecici CSV yolu."""
    f = tempfile.NamedTemporaryFile("w", suffix=".csv", delete=False, newline="")
    w = csv.DictWriter(f, fieldnames=FIELDS)
    w.writeheader()
    t = 0.0
    for sure, state, reasons, ek in bolumler:
        for _ in range(int(sure * hz)):
            satir = {k: "" for k in FIELDS}
            satir.update(t_s="%.2f" % t, state=state, reasons=reasons, manual="0",
                         speed_cmd="0.3" if state != "STOP" else "0",
                         speed_out="0.3" if state != "STOP" else "0",
                         steering_cmd="0.0", lateral_error_m="0.01", line_count="2",
                         obstacle_m="10.0", obstacle_valid="1")
            satir.update(ek or {})
            w.writerow(satir)
            t += 1.0 / hz
    f.close()
    return f.name


class TestGorevler(unittest.TestCase):
    def tearDown(self):
        for p in getattr(self, "dosyalar", []):
            os.unlink(p)

    def analiz(self, bolumler):
        p = yaz(bolumler)
        self.dosyalar = getattr(self, "dosyalar", []) + [p]
        return A.analyze(p)["gorevler"]

    def test_stop_levhasi_durup_devam(self):
        g = self.analiz([(2, "DRIVE", "yol acik", None), (3, "STOP", "dur levhasi", None),
                         (2, "DRIVE", "yol acik", None)])
        self.assertEqual(len(g["STOP levhasi"]), 1)
        self.assertTrue(g["STOP levhasi"][0]["basarili"])

    def test_stop_levhasinda_kalirsa_basarisiz(self):
        g = self.analiz([(2, "DRIVE", "yol acik", None),
                         (10, "STOP", "engel cok yakin; dur levhasi", None)])
        self.assertFalse(g["STOP levhasi"][0]["basarili"])

    def test_engelde_tampon_boslugu(self):
        g = self.analiz([(2, "DRIVE", "yol acik", None),
                         (3, "STOP", "engel cok yakin", {"obstacle_m": "0.45"})])
        o = g["Engelde durma"][0]
        self.assertEqual(o["tampon_bosluk_cm"], 32)
        self.assertTrue(o["basarili"])

    def test_engele_cok_yakin_durmak_basarisiz(self):
        g = self.analiz([(2, "DRIVE", "yol acik", None),
                         (3, "STOP", "engel cok yakin", {"obstacle_m": "0.18"})])
        self.assertFalse(g["Engelde durma"][0]["basarili"])

    def test_bozuk_yol_gecisi_basarili(self):
        g = self.analiz([(2, "DRIVE", "yol acik", None),
                         (5, "AVOID_OBSTACLE", "bozuk yol: yan seride geciliyor; 1.0 m", None),
                         (4, "AVOID_OBSTACLE", "bozuk yol: kendi seridine donuluyor; 0.5 m", None),
                         (3, "DRIVE", "yol acik", None)])
        self.assertEqual(len(g["Bozuk yol gecisi"]), 1)
        self.assertTrue(g["Bozuk yol gecisi"][0]["basarili"])

    def test_bozuk_yolda_serit_kaybi_basarisiz(self):
        """26 Kasim pistteki durum: sag serite gecerken serit kayboldu, durdu, donmedi."""
        g = self.analiz([(2, "DRIVE", "yol acik", None),
                         (3, "AVOID_OBSTACLE", "bozuk yol: yan seride geciliyor", None),
                         (5, "STOP", "serit kayip (1.6 sn)", None)])
        o = g["Bozuk yol gecisi"][0]
        self.assertFalse(o["geri_dondu"])
        self.assertFalse(o["basarili"])

    def test_kisa_kesinti_tek_manevra(self):
        g = self.analiz([(2, "DRIVE", "yol acik", None),
                         (3, "AVOID_OBSTACLE", "sollama: yan seride geciliyor", None),
                         (0.5, "STOP", "sollarken engel cok yakin", None),
                         (3, "AVOID_OBSTACLE", "sollama: kendi seridine donuluyor", None),
                         (2, "DRIVE", "yol acik", None)])
        self.assertEqual(len(g["Sagdan gecis"]), 1)
        self.assertTrue(g["Sagdan gecis"][0]["basarili"])

    def test_coklu_surus_ozeti(self):
        p1 = yaz([(2, "DRIVE", "yol acik", None), (3, "STOP", "dur levhasi", None),
                  (2, "DRIVE", "yol acik", None)])
        p2 = yaz([(2, "DRIVE", "yol acik", None), (10, "STOP", "dur levhasi", None)])
        self.dosyalar = [p1, p2]
        oz = A.gorev_ozeti([A.analyze(p1), A.analyze(p2)])
        self.assertEqual(oz["STOP levhasi"], (1, 2))
        self.assertIn("| STOP levhasi |", A.markdown([A.analyze(p1), A.analyze(p2)]))


if __name__ == "__main__":
    unittest.main()
