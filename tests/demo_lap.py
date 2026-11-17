#!/usr/bin/env python3
"""
AutoTrack AI - Sanal pist turu, ekranda adim adim (sunum icin)
Sorumlu: Meryem Nur Koçak (WP4, WP7)

Arac olmadan 55 saniyelik hayali bir tur atar. Sevval'in ve Meryem Betul'un
kodlarinin aracta gonderecegi bilgileri taklit eder, bunlari GERCEK karar
koduna (src/decision) ve PID'e verir, aracin her karar degisikligini ekrana yazar.
En sonda her gorevi kontrol eder.

Calistirma (proje klasorunde):
    python3 tests/demo_lap.py            # satirlar yavasca akar (sunum icin)
    python3 tests/demo_lap.py --hizli    # beklemeden
"""

import os
import sys
import time

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
for sub in ("decision", "control"):
    sys.path.insert(0, os.path.join(ROOT, "src", sub))

from decision_core import DecisionCore      # noqa: E402
from state_machine import Detection         # noqa: E402

try:
    from pid_controller import PIDController     # Esma, src/control
    PID_NAME = "Esma'nın PID'i"
except ImportError:
    PIDController = None
    PID_NAME = "basit PID (Esma'nın PID'i bu dalda henüz yok)"


class SimplePID:
    def compute(self, error, cizgi_sayisi=2, current_time=None):
        if cizgi_sayisi == 0 or error is None:
            return 0.0
        return max(-0.34, min(0.34, -1.0 * error))

    def reset(self):
        pass


# --- Pistte ne oluyor: (baslangic, bitis, aciklama) -------------------------
def world(t):
    """t. saniyede sensorlerin ne gordugu. Donus: (aciklama, veriler)."""
    d = dict(lines=2, lateral=0.03, obstacle=5.0, dets=[], lb=False,
             start=False, inter=False)
    text = "yol açık"
    if t < 0.1:
        d["start"], text = True, "Başla tuşuna basıldı"
    elif 5 <= t < 7:
        d["dets"], text = [Detection("sign_pedestrian_crossing", 0.9, cx=900, h=120)], "yaya geçidi levhası"
    elif 10 <= t < 13:
        d["dets"], text = [Detection("light_red", 0.92, cx=700, h=120)], "kırmızı ışık"
    elif 13 <= t < 15:
        d["dets"], text = [Detection("light_green", 0.90, cx=700, h=120)], "yeşil ışık"
    elif 18 <= t < 20:
        d["dets"], text = [Detection("sign_stop", 0.95, cx=900, h=150)], "dur levhası"
    elif 25 <= t < 27:
        d["obstacle"], text = 0.40, "önde engel, 0,4 m"
    elif 30 <= t < 31:
        d["lb"], text = True, "biri joystick'te LB'ye bastı"
    elif 31 <= t < 32:
        text = "LB bırakıldı"
    elif 32 <= t < 32.1:
        d["start"], text = True, "Başla tuşuna basıldı"
    elif 35 <= t < 37:
        d["lines"], text = 0, "şerit çizgisi görünmüyor"
    elif 40 <= t < 41:
        d["dets"], text = [Detection("sign_turn_left", 0.9, cx=900, h=120)], "sola dönüş levhası → hatırla"
    elif 44 <= t < 44.5:
        d["inter"], text = True, "kavşağa gelindi"
    elif 49 <= t < 50:
        d["dets"], text = [Detection("sign_parking", 0.9, cx=900, h=120)], "park levhası"
    return text, d


MODE_TR = {
    "DRIVE": "SÜR", "SLOW_DOWN": "YAVAŞLA", "STOP": "DUR", "MANUAL_OVERRIDE": "MANUEL",
    "TURN": "DÖN", "PARK": "PARK ET", "ROAD_WORK": "YOL ÇALIŞMASI", "AVOID_OBSTACLE": "KAÇ",
}

NICE = {"park tamamlandi": "park tamamlandı"}

USE_COLOR = sys.stdout.isatty()
COLOR = {"SÜR": "32", "YAVAŞLA": "33", "DUR": "31", "MANUEL": "36", "DÖN": "35", "PARK ET": "35"}


def paint(text, mode):
    code = COLOR.get(mode)
    if not USE_COLOR or not code:
        return text
    return "\033[%sm%s\033[0m" % (code, text)


def steer_text(rad):
    deg = rad * 57.2958
    if abs(deg) < 0.5:
        return "düz"
    return ("sola %.0f°" if deg > 0 else "sağa %.0f°") % abs(deg)


def main():
    slow = "--hizli" not in sys.argv
    core = DecisionCore(PIDController() if PIDController else SimplePID())

    print()
    print("SANAL PİST TURU  (araç yok, sensör bilgisi taklit ediliyor)")
    print("Karar: gerçek karar kodu (src/decision)   Direksiyon: " + PID_NAME)
    print("Araç şerit ortasının 3 cm solunda gidiyor; PID direksiyonu hafifçe sağa çeviriyor.")
    print()
    print("  zaman  | araç ne görüyor                | karar        | hız       | direksiyon")
    print("---------+--------------------------------+--------------+-----------+-----------")

    timeline = []          # (t, mod, hiz, aciklama)
    last = None
    dt = 0.05
    for i in range(int(55.0 / dt)):
        t = round(i * dt, 3)
        text, d = world(t)
        core.on_joy(t, d["lb"], d["start"])
        core.on_lane(t, d["lateral"], 0.0, d["lines"])
        core.on_obstacle(t, d["obstacle"], True, False)
        core.on_detections(t, d["dets"])
        core.on_intersection(t, d["inter"])
        cmd = core.step(t)

        mode = MODE_TR.get(cmd.state, cmd.state)
        timeline.append((t, cmd.state, cmd.speed, text, cmd.reasons))
        # Sadece karar degisince ya da yeni bir sey gorulunce satir yaz
        new_event = text != "yol açık" and (last is None or text != last[1])
        if last is None or mode != last[0] or new_event:
            speed = "joystick" if cmd.speed is None else ("%.2f m/s" % cmd.speed).replace(".", ",")
            steer = "joystick" if cmd.speed is None else steer_text(cmd.steering)
            if text == "yol açık" and cmd.state != "DRIVE":
                text = NICE.get(cmd.reasons[0], cmd.reasons[0])
            print(" %s | %-30s | %s | %-9s | %s"
                  % (("%5.1f s" % t).replace(".", ","), text[:30],
                     paint("%-12s" % mode, mode), speed, steer))
            if slow:
                time.sleep(0.35)
        last = (mode, text)

    # --- Kontrol ----------------------------------------------------------
    def state_at(sec):
        return next(s for (t, s, _, _, _) in timeline if t >= sec)

    def stop_length(start, end):
        return sum(dt for (t, s, _, _, _) in timeline if start <= t < end and s == "STOP")

    checks = [
        ("Yaya geçidinde yavaşladı", state_at(5.0) == "SLOW_DOWN"),
        ("Kırmızıda durdu, yeşilde devam etti (FR-16)",
         state_at(10.0) == "STOP" and state_at(13.05) == "DRIVE"),
        ("Dur levhasında 3 saniye bekledi (FR-17)", abs(stop_length(17.9, 22) - 3.0) < 0.11),
        ("Engelde önce yavaşladı, 0,2 sn sonra durdu", state_at(25.0) == "SLOW_DOWN"
         and state_at(25.3) == "STOP" and state_at(27.05) == "DRIVE"),
        ("LB'ye basılınca manuele geçti, bırakınca durdu",
         state_at(30.0) == "MANUAL_OVERRIDE" and state_at(31.0) == "STOP"),
        ("Şerit kaybolunca önce yavaşladı, sonra durdu",
         state_at(35.6) == "SLOW_DOWN" and state_at(36.6) == "STOP"),
        ("Dönüş levhasını hatırlayıp kavşakta döndü (FR-18)",
         state_at(42.0) == "DRIVE" and state_at(44.0) == "TURN"),
        ("Park levhasından sonra park edip durdu (FR-21)",
         state_at(49.5) == "PARK" and state_at(53.0) == "STOP"),
        ("Dururken hız her zaman 0",
         all(sp == 0.0 for (_, s, sp, _, _) in timeline if s == "STOP")),
    ]

    print()
    print("KONTROL")
    ok = 0
    for name, passed in checks:
        mark = paint("✓", "SÜR") if passed else paint("✗", "DUR")
        print("  %s %s" % (mark, name))
        ok += passed
    print()
    print("Sonuç: %d/%d görev doğru." % (ok, len(checks)))
    return 0 if ok == len(checks) else 1


if __name__ == "__main__":
    sys.exit(main())
