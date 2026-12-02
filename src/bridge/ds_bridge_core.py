"""
AutoTrack AI - Driver Station koprusu: ROS'suz kisim (WP7)
Sorumlu: Meryem Nur Kocak

Laptoptaki Driver Station uygulamasi (driver_station/) Jetson'a HTTP ile baglanir.
Bu dosya ROS gerektirmez; ROS'la konusan kisim ds_bridge_node.py'dedir. Boylece
butun mantik ROS olmadan test edilir (test_ds_bridge.py) ve --demo modunda laptopta
arac olmadan calisir.

Kanallar (hepsi http://<jetson-ip>:5805 altinda):
    GET  /api/events     Server-Sent Events: saniyede 10 kez aracin durumu (JSON)
    GET  /api/status     ayni durum, tek sefer
    GET  /api/health     on kontrol listesi (saat, disk, model, kanallar, ayarlar)
    GET  /stream.mjpg    canli kamera (MJPEG, dusuk gecikme)
    GET  /snapshot.jpg   son kamera karesi
    POST /api/heartbeat  uygulama "buradayim" der (saniyede ~10 kez). Kesilirse -> Disable
    POST /api/command    {"cmd": "enable" | "disable" | "mode", "mode": "auto" | "teleop"}
    POST /api/record     {"action": "start" | "stop", "name": "surus3"}
    GET  /               driver_station/renderer varsa arayuzu tarayicidan da acar

Karar dugumune giden tek sayi (/autotrack/ds_control, decision_core.py ile ayni):
    0 = uygulama bagli degil, 1 = Disable, 2 = Enable (otonom), 3 = Enable (teleop)
"""

import json
import os
import shutil
import subprocess
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

DS_NONE, DS_DISABLED, DS_ENABLED, DS_TELEOP = 0, 1, 2, 3

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
UI_DIR = os.path.join(ROOT, "driver_station", "renderer")

# Bir kanal bu kadar sn sessiz kalirsa "gelmiyor" sayilir
ALIVE_S = 1.0


class Rate:
    """Bir kanaldan saniyede kac mesaj geldigini olcer (son 2 sn)."""

    def __init__(self, window=2.0):
        self.window = window
        self.times = deque()
        self.last = None

    def tick(self, now):
        self.times.append(now)
        self.last = now
        while self.times and now - self.times[0] > self.window:
            self.times.popleft()

    def hz(self, now):
        while self.times and now - self.times[0] > self.window:
            self.times.popleft()
        if len(self.times) < 2:
            return 0.0
        return (len(self.times) - 1) / max(1e-6, self.times[-1] - self.times[0])

    def age(self, now):
        return None if self.last is None else now - self.last


class FrameHub:
    """Son JPEG karesini tutar; MJPEG istemcileri yeni kareyi bekler."""

    def __init__(self):
        self.cond = threading.Condition()
        self.jpeg = None
        self.frame_id = 0
        self.size = (0, 0)

    def put(self, jpeg: bytes, width: int, height: int):
        with self.cond:
            self.jpeg = jpeg
            self.size = (width, height)
            self.frame_id += 1
            self.cond.notify_all()

    def wait_new(self, last_id, timeout=1.0):
        with self.cond:
            if self.frame_id == last_id:
                self.cond.wait(timeout)
            return self.frame_id, self.jpeg


class Control:
    """Enable/Disable, mod ve baglanti bekcisi (watchdog).

    Kurallar (FRC Driver Station gibi):
      - Uygulama acilinca arac Disable'dadir.
      - Mod sadece Disable'dayken degistirilebilir.
      - Uygulamadan heartbeat_timeout sn ses gelmezse baglanti koptu sayilir ve
        Enable kendiliginden kapanir; yeniden baglaninca tekrar Enable'a basmak gerekir.
    """

    def __init__(self, heartbeat_timeout=0.5, clock=time.monotonic):
        self.timeout = heartbeat_timeout
        self.clock = clock
        self.lock = threading.Lock()
        self.mode = "auto"
        self.enabled = False
        self.enabled_since = None
        self.last_hb = None
        self.connected = False
        self.kopunca_devam = False   # NFR-05: True ise baglanti kopunca Enable kapanmaz (RB guvenligi aracta)
        self.on_event = lambda level, text: None

    def heartbeat(self):
        with self.lock:
            now = self.clock()
            if not self.connected:
                self.connected = True
                self.on_event("info", "Driver Station baglandi")
            self.last_hb = now

    def watchdog(self):
        with self.lock:
            now = self.clock()
            if self.connected and (self.last_hb is None or now - self.last_hb > self.timeout):
                self.connected = False
                if self.enabled and self.kopunca_devam:
                    self.on_event("warn", "Baglanti koptu: arac RB basili oldugu surece devam ediyor")
                elif self.enabled:
                    self.enabled = False
                    self.enabled_since = None
                    self.on_event("error", "Baglanti koptu: arac Disable edildi")
                else:
                    self.on_event("warn", "Driver Station baglantisi koptu")

    def command(self, cmd, mode=None, robot_alive=True):
        """Komutu uygular. (basarili_mi, aciklama) dondurur."""
        with self.lock:
            if cmd == "disable":
                if self.enabled:
                    self.on_event("warn", "Disable")
                self.enabled = False
                self.enabled_since = None
                return True, "Disable"
            if cmd == "enable":
                if not self.connected:
                    return False, "Baglanti yok"
                if not robot_alive:
                    return False, "Robot kodu calismiyor (karar dugumu yok)"
                if not self.enabled:
                    self.enabled = True
                    self.enabled_since = self.clock()
                    self.on_event("ok", "Enable (%s)" % ("Otonom" if self.mode == "auto" else "Teleop"))
                return True, "Enable"
            if cmd == "mode":
                if mode not in ("auto", "teleop"):
                    return False, "Bilinmeyen mod"
                if self.enabled:
                    return False, "Mod degistirmek icin once Disable"
                if mode != self.mode:
                    self.mode = mode
                    self.on_event("info", "Mod: %s" % ("Otonom" if mode == "auto" else "Teleop"))
                return True, mode
            return False, "Bilinmeyen komut"

    def value(self):
        """Karar dugumune gidecek sayi (0-3)."""
        with self.lock:
            if not self.connected:
                return DS_NONE
            if not self.enabled:
                return DS_DISABLED
            return DS_ENABLED if self.mode == "auto" else DS_TELEOP

    def snapshot(self):
        with self.lock:
            now = self.clock()
            return {
                "mode": self.mode,
                "enabled": self.enabled,
                "enabled_for": None if self.enabled_since is None else now - self.enabled_since,
                "connected": self.connected,
            }


class Recorder:
    """scripts/record.sh ile ros2 bag kaydini baslatir/durdurur.

    Kamera kaydi icin scripts/kamera_sikistir.py gerekiyor. Eskiden elle ayri terminalde
    acilmasi gerekiyordu, unutulunca kayit kamerasiz basliyordu (26 Kasim). Artik kayit
    baslarken calismiyorsa burada acilir, kayit durunca (biz actiysak) kapatilir.
    """

    COMPRESSOR = "kamera_sikistir.py"

    def __init__(self, root=ROOT):
        self.root = root
        self.script = os.path.join(root, "scripts", "record.sh")
        self.compressor = os.path.join(root, "scripts", self.COMPRESSOR)
        self.name = None
        self.since = None
        self.started_compressor = False
        # Baslat'a iki kez basilinca iki kayit acilmasin (record.sh birkac sn suruyor)
        self.lock = threading.Lock()

    @staticmethod
    def _running(pattern):
        try:
            out = subprocess.run(["pgrep", "-f", pattern], capture_output=True, timeout=2)
            return out.returncode == 0
        except Exception:
            return False

    def active(self):
        return self._running("ros2 bag record")

    def _start_compressor(self):
        """Kamera sikistiriciyi acar. Dondurdugu: kamera kaydedilecek mi."""
        if self._running("[k]amera_sikistir.py"):
            return True
        if not os.path.isfile(self.compressor):
            return False
        log = open(os.path.expanduser("~/autotrack_logs/kamera_sikistir.log"), "ab") \
            if os.path.isdir(os.path.expanduser("~/autotrack_logs")) else subprocess.DEVNULL
        subprocess.Popen(["python3", self.compressor], cwd=self.root, stdin=subprocess.DEVNULL,
                         stdout=log, stderr=log, start_new_session=True)
        self.started_compressor = True
        # Kanalin ROS'ta gorunmesi icin kisa bekleme (record.sh kanal listesine bakiyor)
        for _ in range(10):
            time.sleep(0.5)
            if not self._running("[k]amera_sikistir.py"):
                return False
        return True

    def _stop_compressor(self):
        if self.started_compressor:
            subprocess.run(["pkill", "-INT", "-f", "[k]amera_sikistir.py"], capture_output=True)
            self.started_compressor = False

    def start(self, name):
        if not self.lock.acquire(blocking=False):
            return False, "Kayit zaten baslatiliyor, bekleyin"
        try:
            if self.active():
                return False, "Kayit zaten calisiyor"
            if not os.path.isfile(self.script):
                return False, "scripts/record.sh yok"
            safe = "".join(c for c in (name or "surus") if c.isalnum() or c in "-_")[:40] or "surus"
            cam = self._start_compressor()
            # Kamera kanali yoksa record.sh soru sorar; "e" = kamerasiz devam
            p = subprocess.Popen(["bash", self.script, safe], stdin=subprocess.PIPE,
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            try:
                p.communicate(b"e\n", timeout=20)
            except subprocess.TimeoutExpired:
                p.kill()
                self._stop_compressor()
                return False, "record.sh cevap vermedi"
            if p.returncode != 0:
                self._stop_compressor()
                return False, "record.sh hata verdi (disk dolu olabilir)"
            self.name, self.since = safe, time.time()
            return True, "Kayit basladi: %s%s" % (safe, "" if cam else " (KAMERASIZ: kamera_sikistir.py acilamadi)")
        finally:
            self.lock.release()

    def stop(self):
        was = self.active()
        subprocess.run(["pkill", "-INT", "-f", "ros2 bag record"], capture_output=True)
        self._stop_compressor()
        self.name, self.since = None, None
        return True, "Kayit durduruldu" if was else "Kayit zaten kapaliydi"

    def snapshot(self):
        active = self.active()
        return {"active": active, "name": self.name if active else None,
                "for": (time.time() - self.since) if (active and self.since) else None}


class Hub:
    """Araca ait son bilgiler. ROS dugumu (ya da demo) bunu doldurur, HTTP okur."""

    CHANNELS = ("camera", "lidar", "joy", "lane", "obstacle", "detections", "state",
                "drive_raw", "drive", "odom", "battery")

    def __init__(self, cfg=None, control=None, clock=time.monotonic):
        self.cfg = cfg or {}
        ds = self.cfg.get("driver_station", {})
        self.clock = clock
        self.lock = threading.Lock()
        self.rates = {c: Rate() for c in self.CHANNELS}
        self.values = {}
        self.frames = FrameHub()
        self.control = control or Control(float(ds.get("heartbeat_timeout", 0.5)), clock)
        self.control.on_event = self.event
        self.recorder = Recorder()
        self.cells = int(ds.get("battery_cells", 3))
        self.events = deque(maxlen=200)
        self.event_id = 0
        self.last_state = None
        # Kopru her acilista olay numaralarina 1'den baslar. Uygulama eski numaralari "gordum"
        # sanip yeni olaylari atlamasin diye her acilisin kendi kimligi var.
        self.boot = "%x" % int(time.time() * 1000)

    # ---- veri girisi ------------------------------------------------------
    def event(self, level, text):
        with self.lock:
            self.event_id += 1
            self.events.append({"id": self.event_id, "wall": time.time(), "level": level, "text": text})

    def update(self, channel, **values):
        now = self.clock()
        with self.lock:
            if channel in self.rates:
                self.rates[channel].tick(now)
            self.values.update(values)
        if channel == "state":
            st = values.get("state")
            if st and st != self.last_state:
                self.last_state = st
                self.event("state", st)

    def robot_alive(self):
        age = self.rates["state"].age(self.clock())
        return age is not None and age < ALIVE_S

    # ---- disari verilen durum ----------------------------------------------
    def _chan(self, name, now):
        r = self.rates[name]
        age = r.age(now)
        return {"hz": round(r.hz(now), 1), "age": None if age is None else round(age, 2),
                "alive": age is not None and age < ALIVE_S}

    def battery(self, now):
        with self.lock:
            v = self.values.get("battery_v")
        age = self.rates["battery"].age(now)
        if v is None or age is None or age > 5.0:
            return None
        per = v / self.cells
        # LiPo: 3,5 V/hucre = %0 (Esma'nin kurali), 4,2 V/hucre = %100
        pct = max(0.0, min(100.0, (per - 3.5) / (4.2 - 3.5) * 100.0))
        level = "ok" if per >= 3.75 else ("warn" if per >= 3.6 else "critical")
        return {"voltage": round(v, 2), "cells": self.cells, "per_cell": round(per, 3),
                "percent": round(pct), "level": level}

    def status(self, since_event=0, with_recording=None):
        if with_recording is None:
            with_recording = since_event == 0
        now = self.clock()
        with self.lock:
            v = dict(self.values)
            events = [e for e in self.events if e["id"] > since_event][-30:]
        ch = {c: self._chan(c, now) for c in self.CHANNELS}
        return {
            "server_time": time.time(),
            "boot": self.boot,
            "control": self.control.snapshot(),
            "ds_value": self.control.value(),
            "robot": {
                "alive": ch["state"]["alive"],
                "state": v.get("state"),
                "reasons": v.get("reasons", []),
                "speed_cmd": v.get("speed_cmd"),
                "steering_cmd": v.get("steering_cmd"),
                "speed_out": v.get("speed_out"),
                "odom_speed": v.get("odom_speed"),
            },
            "lane": {"lateral": v.get("lateral"), "heading": v.get("heading"),
                     "lines": v.get("lines")},
            "obstacle": {"distance": v.get("obstacle_m"), "valid": v.get("obstacle_valid"),
                         "side_free": v.get("side_free")},
            "detections": v.get("detections", []),
            "det_notes": v.get("det_notes", []),
            "joy": {"lb": v.get("joy_lb", False), "rb": v.get("joy_rb"), "start": v.get("joy_start", False)},
            "camera": {"width": self.frames.size[0], "height": self.frames.size[1],
                       "src_width": v.get("src_w"), "src_height": v.get("src_h")},
            "battery": self.battery(now),
            "channels": ch,
            "recording": self.recorder.snapshot() if with_recording else None,
            "events": events,
        }

    def health(self):
        """Pist gunu on kontrol listesi."""
        now = self.clock()
        out = []

        def add(name, status, detail):
            out.append({"name": name, "status": status, "detail": detail})

        year = time.localtime().tm_year
        add("Saat", "ok" if year >= 2026 else "fail",
            time.strftime("%Y-%m-%d %H:%M") + ("" if year >= 2026 else "  ->  sudo date -s \"...\""))
        try:
            du = shutil.disk_usage(os.path.expanduser("~"))
            pct = du.used / du.total * 100
            add("Disk", "ok" if pct < 85 else ("warn" if pct < 95 else "fail"),
                "%%%d dolu, %.1f GB bos" % (pct, du.free / 1e9))
        except OSError as e:
            add("Disk", "warn", str(e))
        det = self.cfg.get("detector", {})
        model = os.path.join(ROOT, det.get("model_path", "models/best.engine"))
        add("Taniyici modeli", "ok" if os.path.isfile(model) else "warn",
            os.path.relpath(model, ROOT) + ("" if os.path.isfile(model) else " yok (taniyici calismaz)"))

        names = {"state": "Karar dugumu", "camera": "Kamera", "lidar": "LiDAR", "joy": "Joystick",
                 "lane": "Serit dugumu", "obstacle": "Engel dugumu", "detections": "Taniyici",
                 "drive": "Hiz sinirlayici (/drive)", "odom": "Odometri (arac hizi)",
                 "battery": "Batarya (VESC)"}
        for c, label in names.items():
            r = self._chan(c, now)
            if r["alive"]:
                add(label, "ok", "%.1f Hz" % r["hz"])
            else:
                add(label, "fail" if c in ("state", "camera", "joy") else "warn",
                    "mesaj yok" if r["age"] is None else "%.1f sn once kesildi" % r["age"])

        core = self.cfg.get("decision_core", {})
        dec = self.cfg.get("decision", {})
        joy = self.cfg.get("joystick", {})
        req = core.get("REQUIRE_OBSTACLE", True)
        add("REQUIRE_OBSTACLE", "ok" if req else "warn",
            "true" if req else "false: arac engelde kendi kendine DURMAZ, LB'de biri beklesin")
        add("Start tusu", "ok", "buttons[%s] (D modu = 9)" % joy.get("start_button", "?"))
        add("Hizlar", "ok", "SPEED_DRIVE %s, SPEED_SLOW %s m/s" % (dec.get("SPEED_DRIVE"), dec.get("SPEED_SLOW")))
        pid = self.cfg.get("pid", {})
        add("PID", "ok", "Kp %s, Kd %s, heading_gain %s" % (pid.get("Kp"), pid.get("Kd"),
                                                             core.get("HEADING_GAIN", 0.0)))
        b = self.battery(now)
        if b:
            add("Surus akusu (3S)", "ok" if b["level"] == "ok" else
                ("warn" if b["level"] == "warn" else "fail"),
                "%.2f V (%.2f V/hucre)" % (b["voltage"], b["per_cell"]))
        return out


# ---------------------------------------------------------------------------
# HTTP sunucusu
# ---------------------------------------------------------------------------
STATIC_TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8",
                ".css": "text/css; charset=utf-8", ".svg": "image/svg+xml", ".png": "image/png",
                ".ico": "image/x-icon", ".woff2": "font/woff2"}


def make_handler(hub: Hub):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"
        server_version = "AutoTrackBridge/1.0"

        def log_message(self, *args):     # her istegi ekrana yazma
            pass

        def _cors(self):
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Headers", "Content-Type")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")

        def _json(self, obj, code=200):
            body = json.dumps(obj).encode()
            self.send_response(code)
            self._cors()
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _body(self):
            n = int(self.headers.get("Content-Length") or 0)
            if n <= 0 or n > 10000:
                return {}
            try:
                return json.loads(self.rfile.read(n) or b"{}")
            except ValueError:
                return {}

        def do_OPTIONS(self):
            self.send_response(204)
            self._cors()
            self.send_header("Content-Length", "0")
            self.end_headers()

        def do_POST(self):
            path = urlparse(self.path).path
            data = self._body()
            if path == "/api/heartbeat":
                hub.control.heartbeat()
                return self._json({"ok": True, "server_time": time.time(),
                                   "ds_value": hub.control.value()})
            if path == "/api/command":
                hub.control.heartbeat()
                ok, msg = hub.control.command(data.get("cmd"), data.get("mode"),
                                              robot_alive=hub.robot_alive())
                if not ok:
                    hub.event("warn", "Reddedildi: %s" % msg)
                return self._json({"ok": ok, "message": msg, "control": hub.control.snapshot()},
                                  200 if ok else 409)
            if path == "/api/record":
                if data.get("action") == "start":
                    ok, msg = hub.recorder.start(data.get("name"))
                else:
                    ok, msg = hub.recorder.stop()
                hub.event("info" if ok else "warn", msg)
                return self._json({"ok": ok, "message": msg}, 200 if ok else 409)
            self._json({"ok": False, "message": "yok"}, 404)

        def do_GET(self):
            path = urlparse(self.path).path
            if path == "/api/status":
                return self._json(hub.status())
            if path == "/api/health":
                return self._json({"checks": hub.health()})
            if path == "/api/events":
                return self._sse()
            if path == "/stream.mjpg":
                return self._mjpeg()
            if path == "/snapshot.jpg":
                _, jpeg = hub.frames.wait_new(-1, 0)
                if not jpeg:
                    return self._json({"ok": False, "message": "kamera karesi yok"}, 404)
                self.send_response(200)
                self._cors()
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(jpeg)))
                self.end_headers()
                self.wfile.write(jpeg)
                return
            return self._static(path)

        def _stream_headers(self, ctype):
            self.send_response(200)
            self._cors()
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-cache, no-store")
            self.send_header("Connection", "close")
            self.end_headers()
            self.close_connection = True

        def _sse(self):
            self._stream_headers("text/event-stream")
            last_event = 0
            n = 0
            try:
                while True:
                    full = n % 10 == 0              # saniyede bir kayit durumu da gelsin
                    # Olaylar sadece yenileri; kayit durumu saniyede bir (pgrep pahali)
                    st = hub.status(last_event, with_recording=full)
                    if st["events"]:
                        last_event = st["events"][-1]["id"]
                    msg = "data: %s\n\n" % json.dumps(st)
                    self.wfile.write(msg.encode())
                    self.wfile.flush()
                    n += 1
                    time.sleep(0.1)
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass

        def _mjpeg(self):
            self._stream_headers("multipart/x-mixed-replace; boundary=frame")
            last = -1
            try:
                while True:
                    fid, jpeg = hub.frames.wait_new(last, 1.0)
                    if fid == last or not jpeg:
                        continue
                    last = fid
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                     + str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg + b"\r\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass

        def _static(self, path):
            if path in ("", "/"):
                path = "/index.html"
            full = os.path.normpath(os.path.join(UI_DIR, path.lstrip("/")))
            if not full.startswith(UI_DIR) or not os.path.isfile(full):
                return self._json({"ok": False, "message": "yok"}, 404)
            with open(full, "rb") as f:
                body = f.read()
            self.send_response(200)
            self.send_header("Content-Type", STATIC_TYPES.get(os.path.splitext(full)[1],
                                                              "application/octet-stream"))
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    return Handler


def serve(hub: Hub, port: int):
    """HTTP sunucusunu ayri bir is parcaciginda baslatir; sunucuyu dondurur."""
    server = ThreadingHTTPServer(("0.0.0.0", port), make_handler(hub))
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()

    def watchdog():
        while True:
            hub.control.watchdog()
            time.sleep(0.05)

    threading.Thread(target=watchdog, daemon=True).start()
    return server
