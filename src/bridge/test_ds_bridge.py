"""
Driver Station koprusu testleri (ROS gerekmez).
Calistirma: python3 -m pytest src/bridge
"""
import json
import os
import sys
import threading
import time
import unittest
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from ds_bridge_core import (Control, Hub, serve,                       # noqa: E402
                            DS_NONE, DS_DISABLED, DS_ENABLED, DS_TELEOP)


class FakeClock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


class TestControl(unittest.TestCase):

    def setUp(self):
        self.clock = FakeClock()
        self.c = Control(0.5, self.clock)

    def test_01_baglanmadan_enable_olmaz(self):
        self.assertEqual(self.c.value(), DS_NONE)
        ok, _ = self.c.command("enable")
        self.assertFalse(ok)

    def test_02_baglaninca_disable_ile_baslar(self):
        self.c.heartbeat()
        self.assertEqual(self.c.value(), DS_DISABLED)

    def test_03_enable_otonom_ve_teleop(self):
        self.c.heartbeat()
        self.assertTrue(self.c.command("enable")[0])
        self.assertEqual(self.c.value(), DS_ENABLED)
        self.c.command("disable")
        self.c.command("mode", "teleop")
        self.c.command("enable")
        self.assertEqual(self.c.value(), DS_TELEOP)

    def test_04_enable_dayken_mod_degismez(self):
        self.c.heartbeat()
        self.c.command("enable")
        ok, _ = self.c.command("mode", "teleop")
        self.assertFalse(ok)
        self.assertEqual(self.c.mode, "auto")

    def test_05_heartbeat_kesilince_disable(self):
        self.c.heartbeat()
        self.c.command("enable")
        self.clock.t += 0.4
        self.c.watchdog()
        self.assertEqual(self.c.value(), DS_ENABLED)
        self.clock.t += 0.2                       # 0,6 sn ses yok
        self.c.watchdog()
        self.assertEqual(self.c.value(), DS_NONE)
        self.c.heartbeat()                        # geri geldi ama tekrar Enable gerekir
        self.assertEqual(self.c.value(), DS_DISABLED)

    def test_05b_kopunca_devam_acikken_enable_kalir(self):
        self.c.kopunca_devam = True               # NFR-05
        self.c.heartbeat()
        self.c.command("enable")
        self.clock.t += 0.6
        self.c.watchdog()
        self.assertEqual(self.c.value(), DS_NONE)  # karar dugumu "bagli degil" gorur
        self.c.heartbeat()                        # geri gelince Enable'a tekrar basmak gerekmez
        self.assertEqual(self.c.value(), DS_ENABLED)
        self.c.command("disable")                 # Disable her zaman calisir
        self.assertEqual(self.c.value(), DS_DISABLED)

    def test_06_robot_kodu_yoksa_enable_reddedilir(self):
        self.c.heartbeat()
        ok, msg = self.c.command("enable", robot_alive=False)
        self.assertFalse(ok)
        self.assertIn("Robot kodu", msg)


class TestHub(unittest.TestCase):

    def test_07_batarya_seviyeleri(self):
        clock = FakeClock()
        hub = Hub({"driver_station": {"battery_cells": 3}}, clock=clock)
        self.assertIsNone(hub.status()["battery"])
        hub.update("battery", battery_v=12.3)
        b = hub.status()["battery"]
        self.assertEqual(b["level"], "ok")
        self.assertGreater(b["percent"], 80)
        hub.update("battery", battery_v=11.0)     # 3,67 V/hucre
        self.assertEqual(hub.status()["battery"]["level"], "warn")
        hub.update("battery", battery_v=10.6)     # 3,53 V/hucre
        self.assertEqual(hub.status()["battery"]["level"], "critical")

    def test_08_durum_degisimi_olay_yazar(self):
        hub = Hub({})
        hub.update("state", state="STOP")
        hub.update("state", state="STOP")
        hub.update("state", state="DRIVE")
        texts = [e["text"] for e in hub.status()["events"] if e["level"] == "state"]
        self.assertEqual(texts, ["STOP", "DRIVE"])

    def test_09_on_kontrol_listesi(self):
        hub = Hub({"decision_core": {"REQUIRE_OBSTACLE": False}})
        names = {c["name"]: c["status"] for c in hub.health()}
        self.assertEqual(names["Karar dugumu"], "fail")
        self.assertEqual(names["REQUIRE_OBSTACLE"], "warn")


class TestHttp(unittest.TestCase):
    """Gercek HTTP sunucusu: uygulamanin yaptigi istekler."""

    @classmethod
    def setUpClass(cls):
        cls.hub = Hub({})
        cls.server = serve(cls.hub, 0)
        cls.base = "http://127.0.0.1:%d" % cls.server.server_address[1]

    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown()

    def post(self, path, obj):
        req = urllib.request.Request(self.base + path, json.dumps(obj).encode(),
                                     {"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=2) as r:
                return r.status, json.loads(r.read())
        except urllib.error.HTTPError as e:
            return e.code, json.loads(e.read())

    def test_10_heartbeat_enable_disable(self):
        self.hub.update("state", state="STOP")    # karar dugumu calisiyor
        self.assertEqual(self.post("/api/heartbeat", {})[0], 200)
        code, body = self.post("/api/command", {"cmd": "enable"})
        self.assertEqual(code, 200)
        self.assertEqual(self.hub.control.value(), DS_ENABLED)
        self.post("/api/command", {"cmd": "disable"})
        self.assertEqual(self.hub.control.value(), DS_DISABLED)

    def test_11_status_ve_cors(self):
        with urllib.request.urlopen(self.base + "/api/status", timeout=2) as r:
            self.assertEqual(r.headers["Access-Control-Allow-Origin"], "*")
            st = json.loads(r.read())
        self.assertIn("channels", st)
        self.assertIn("control", st)

    def test_12_mjpeg_kare_gelir(self):
        def feed():
            for _ in range(5):
                time.sleep(0.05)
                self.hub.frames.put(b"\xff\xd8fakejpeg\xff\xd9", 4, 4)
        threading.Thread(target=feed, daemon=True).start()
        with urllib.request.urlopen(self.base + "/stream.mjpg", timeout=2) as r:
            chunk = r.read(80)
        self.assertIn(b"--frame", chunk)
        self.assertIn(b"image/jpeg", chunk)


class TestDuzeltmeler27Kasim(unittest.TestCase):

    def test_13_olaylar_sadece_yenileri_gelir(self):
        hub = Hub(clock=FakeClock())
        hub.event("info", "a")
        hub.event("info", "b")
        first = hub.status(0)["events"]
        self.assertEqual([e["text"] for e in first], ["a", "b"])
        self.assertEqual(hub.status(first[-1]["id"], with_recording=False)["events"], [])

    def test_14_her_acilisin_kimligi_var(self):
        a = Hub(clock=FakeClock()).status()["boot"]
        time.sleep(0.01)
        b = Hub(clock=FakeClock()).status()["boot"]
        self.assertNotEqual(a, b)

    def test_15_rb_durumu_gider(self):
        hub = Hub(clock=FakeClock())
        self.assertIsNone(hub.status()["joy"]["rb"])        # joystick bilgisi yok
        hub.update("joy", joy_lb=False, joy_start=False, joy_rb=True)
        self.assertTrue(hub.status()["joy"]["rb"])

    def test_16_kayit_ayni_anda_iki_kez_baslamaz(self):
        hub = Hub(clock=FakeClock())
        hub.recorder.lock.acquire()
        try:
            ok, msg = hub.recorder.start("x")
        finally:
            hub.recorder.lock.release()
        self.assertFalse(ok)
        self.assertIn("baslatiliyor", msg)


if __name__ == "__main__":
    unittest.main(verbosity=2)
