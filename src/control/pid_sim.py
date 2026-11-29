#!/usr/bin/env python3
"""
AutoTrack AI - PID / viraj simulasyonu (WP1, arac olmadan deneme)
Sorumlu: Meryem Esma Eroz

Ne ise yarar:
  Pist gunune rastgele degil, denenmis baslangic degerleriyle gitmek icin.
  Basit bir arac modeli (bisiklet modeli) bizim pistin olculeriyle bir tur
  atar; ayni PIDController ve ayni hata formulu (decision_core) kullanilir.
  Soru: "Bu Kp / heading_gain / hizla arac viraji alir mi, yoksa aracin
  donus siniri mi yetmiyor?"

Modelde olanlar (16 Kasim olcumleri ve hardware.md):
  - Dingil mesafesi 0.25 m
  - Gercek direksiyon siniri: sola +0.31 rad, saga -0.26 rad (servo kirpmasi)
  - Servo gecikmesi (birinci derece, ~0.1 sn)
  - Serit olcumu 15 Hz, kamera->sonuc gecikmesi ~0.1 sn, kucuk gurultu
  - Karar dugumu 20 Hz
  - Serit genisligi 67.5 cm (bant ortasindan bant ortasina)
Bilinmeyen: kamera yanal sapmayi aracin tam neresinde olcuyor (--onden).
  0 = arac merkezinde (en kotumser). Sonuclar buna bagli; ikisini de deneyin.
Modelde OLMAYANLAR: tekerlek kaymasi, kameranin viraji gormemesi (gorus acisi),
  isik/yansima. Yani simulasyonda gecen ayar pistte de gecer diye garanti yok;
  ama simulasyonda gecemeyen ayar pistte de gecemez.

Kullanim (ROS gerekmez, laptopta calisir; src/control klasorunde):
  python3 pid_sim.py                          # varsayilan ayarla tek tur, iki yonde
  python3 pid_sim.py --kp 2.0 --hg 0.2 --v 0.3 --r 1.0
  python3 pid_sim.py --tara                   # Kp x heading_gain tablosu
  python3 pid_sim.py --tara --onden 0.3       # kamera sapmayi 30 cm onde olcuyorsa
  python3 pid_sim.py --kp 1.5 --csv sim.csv   # telemetri bicimli CSV yaz
                                              # (analyze_run.py ile okunur)
"""

import argparse
import csv
import math
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "decision"))

from pid_controller import PIDController   # noqa: E402
from curve_speed import CurveSpeed         # noqa: E402  (FR-19 virajda yavaslama)

WHEELBASE = 0.35          # m, olculen (23 Kasim; eski tahmin 0.25)
STEER_LEFT_MAX = 0.31      # rad, olculen
STEER_RIGHT_MAX = 0.26     # rad, olculen (saga daha zayif)
LANE_WIDTH = 0.675         # m, bant ortasindan bant ortasina
OUT_OF_LANE = LANE_WIDTH / 2   # arac merkezi bant ortasini gecti = seritten cikti
LANE_LOST_LAT = 0.30       # m: bundan buyuk sapmada kamera seridi kaybeder (yaklasik)
LANE_LOST_HEAD = 0.60      # rad: bundan buyuk acida serit goruntuden cikar (yaklasik)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def pid_error(lateral, heading, heading_gain):
    """decision_core.DecisionCore._pid_error ile ayni formul."""
    if heading_gain == 0.0 or heading is None:
        return lateral
    return lateral + heading_gain * heading


class Track:
    """Stadyum seklinde pist: iki duz + iki yarim cember. Serit ortasi cizgisi."""

    def __init__(self, radius=1.0, straight=2.0, step=0.005):
        self.radius = radius
        self.straight = straight
        pts = []
        # Saat yonunun tersine (sola donen) tur. Ters yon icin arac geri yonde surulur.
        n_s = int(straight / step)
        n_c = int(math.pi * radius / step)
        for i in range(n_s):                      # alt duz, +x yonunde
            pts.append((i * step, -radius, 0.0))
        for i in range(n_c):                      # sag yarim cember
            a = -math.pi / 2 + math.pi * i / n_c
            pts.append((straight + radius * math.cos(a), radius * math.sin(a), a + math.pi / 2))
        for i in range(n_s):                      # ust duz, -x yonunde
            pts.append((straight - i * step, radius, math.pi))
        for i in range(n_c):                      # sol yarim cember
            a = math.pi / 2 + math.pi * i / n_c
            pts.append((radius * math.cos(a), radius * math.sin(a), a + math.pi / 2))
        self.pts = pts
        self.n_straight = n_s
        self.length = len(pts) * step
        self.step = step

    def nearest(self, x, y, hint):
        """hint civarinda en yakin noktanin indeksi (yerel arama)."""
        n = len(self.pts)
        best, best_d = hint, float("inf")
        for k in range(-60, 200):
            i = (hint + k) % n
            px, py, _ = self.pts[i]
            d = (px - x) ** 2 + (py - y) ** 2
            if d < best_d:
                best, best_d = i, d
        return best


def simulate(kp=1.5, ki=0.05, kd=0.3, heading_gain=0.0, speed=0.3, radius=1.0,
             direction="sol", lookahead=0.35, delay=0.10, lane_hz=15.0, ctrl_hz=20.0,
             noise_lat=0.01, noise_head=0.03, servo_tau=0.10, laps=1.0, seed=1,
             lat_ahead=0.0, csv_path=None, curve=None, pid_kwargs=None,
             spike_prob=0.0, spike_size=0.15, start_offset=0.0, straight=2.0,
             dropout_prob=0.0):
    """
    Bir (veya birkac) tur surer. direction: "sol" = virajlar sola, "sag" = saga.
    Sonuc sozlugu: tamamlandi mi, en buyuk sapma, RMS, direksiyon sinirda gecen oran...
    curve: CurveSpeed verilirse hiz speed_limiter_node'daki gibi virajda duser (FR-19).
    pid_kwargs: PIDController'a ek ayarlar (d_tau, d_jump, d_max ...).
    spike_prob / spike_size: serit olcumunde ani ziplama (24 Kasim pist: tek karede
        10-20 cm atlama). Her olcum spike_prob olasilikla +-spike_size kadar sapar.
    start_offset: arac seridin bu kadar solundan baslar (m), salinim testi icin.
    dropout_prob: bir olcumun 'cizgi yok' (line_count 0) gelme olasiligi (24 Kasim:
        tek karelik kayiplar direksiyonu 0'a dusuruyordu).
    """
    rnd = random.Random(seed)
    track = Track(radius=radius, straight=straight)
    pts = track.pts
    n = len(pts)
    sign = 1 if direction == "sol" else -1   # saga donen tur: pisti ters yonde sur

    # Baslangic: alt duzun bir ucunda, serit ortasinda, seride paralel (once 2 m duz)
    i0 = 10 if sign > 0 else track.n_straight - 10
    x, y, th = pts[i0]
    yaw = th if sign > 0 else wrap(th + math.pi)
    if start_offset:
        x -= start_offset * math.sin(yaw)          # aracin soluna kaydir
        y += start_offset * math.cos(yaw)
    steer = 0.0
    pid = PIDController(Kp=kp, Ki=ki, Kd=kd, max_steering=0.34, filter_window=3,
                        **(pid_kwargs or {}))

    dt = 0.002
    t = 0.0
    v_cmd = speed                      # karar dugumunun istedigi hiz
    v = speed                          # aracin o anki hizi (virajda yavaslama sonrasi)
    v_min = min(speed, curve.p["min_speed"]) if curve is not None else speed
    total_time = laps * track.length / max(v_min, 1e-3)
    v_sum, v_n = 0.0, 0
    idx = i0
    travelled = 0
    last_idx = idx

    meas_queue = []          # (hazir_olma_zamani, lateral, heading, line_count)
    latest = None            # karar dugumunun gordugu son serit olcumu
    next_lane = 0.0
    next_ctrl = 0.0
    cmd = 0.0

    lats, sats, rows = [], 0, []
    jumps, prev_cmd = 0, None
    ctrl_steps = 0
    max_lat = 0.0
    lost_time = 0.0
    out = False

    while t < 1.5 * total_time and travelled * track.step < laps * track.length:
        # --- gercek serit hatasi (arac merkezine gore) ---
        idx = track.nearest(x, y, idx)
        step_i = (idx - last_idx) % n
        if step_i > n // 2:
            step_i -= n
        travelled += step_i * sign
        last_idx = idx
        px, py, pth = pts[idx]
        lane_dir = pth if sign > 0 else wrap(pth + math.pi)
        rx, ry = math.sin(yaw), -math.cos(yaw)          # aracin sag tarafi
        lateral = (px - x) * rx + (py - y) * ry          # + = serit ortasi SAGDA (arac merkezinde)
        if lat_ahead > 0:
            # Kamera sapmayi aracin biraz onunde olcer: o noktanin seride uzakligi
            cx, cy = x + lat_ahead * math.cos(yaw), y + lat_ahead * math.sin(yaw)
            j = track.nearest(cx, cy, idx)
            qx, qy, _ = pts[j]
            lateral_cam = (qx - cx) * rx + (qy - cy) * ry
        else:
            lateral_cam = lateral
        ahead = (idx + sign * int(lookahead / track.step)) % n
        a_th = pts[ahead][2] if sign > 0 else wrap(pts[ahead][2] + math.pi)
        heading = wrap(yaw - a_th)                        # + = serit ileride SAGA donuyor
        max_lat = max(max_lat, abs(lateral))
        if abs(lateral) > OUT_OF_LANE:
            out = True
            break

        # --- kamera: 15 Hz olcum, gecikmeli gelir ---
        if t >= next_lane:
            next_lane += 1.0 / lane_hz
            lost = abs(lateral_cam) > LANE_LOST_LAT or abs(heading) > LANE_LOST_HEAD
            spike = 0.0
            if spike_prob > 0 and rnd.random() < spike_prob:
                spike = spike_size if rnd.random() < 0.5 else -spike_size
            meas_queue.append((t + delay,
                               lateral_cam + rnd.gauss(0, noise_lat) + spike,
                               heading + rnd.gauss(0, noise_head),
                               0 if lost or (dropout_prob > 0 and rnd.random() < dropout_prob) else 2))
        while meas_queue and meas_queue[0][0] <= t:
            latest = meas_queue.pop(0)[1:]

        # --- karar dugumu: 20 Hz ---
        if t >= next_ctrl:
            next_ctrl += 1.0 / ctrl_hz
            if latest is not None:
                lat_m, head_m, lines = latest
                if lines == 0:
                    lost_time += 1.0 / ctrl_hz
                cmd = pid.compute(pid_error(lat_m, head_m, heading_gain), lines, t)
                if prev_cmd is not None and abs(cmd - prev_cmd) > 0.2:
                    jumps += 1
                prev_cmd = cmd
                if curve is not None:
                    v = curve.apply(v_cmd, cmd, t)
                v_sum += v
                v_n += 1
                ctrl_steps += 1
                lats.append(lat_m if lines else None)
                real = max(-STEER_RIGHT_MAX, min(STEER_LEFT_MAX, cmd))
                if real != cmd or abs(cmd) >= 0.34 - 1e-9:
                    sats += 1
                if csv_path is not None:
                    rows.append({
                        "t_s": round(t, 3), "state": "DRIVE", "reasons": "",
                        "manual": 0, "speed_cmd": v_cmd, "steering_cmd": round(cmd, 4),
                        "speed_out": round(v, 4),
                        "lateral_error_m": round(lat_m, 4) if lines else "",
                        "line_count": lines, "obstacle_m": 3.0, "obstacle_valid": 1,
                        "detections": "", "odom_speed_mps": round(v, 4),
                        "camera_fps": 15.0, "lane_fps": lane_hz, "detections_fps": 15.0,
                        "detection_latency_ms": 90.0,
                    })

        # --- servo ve arac hareketi ---
        target = max(-STEER_RIGHT_MAX, min(STEER_LEFT_MAX, cmd))
        steer += (target - steer) * min(1.0, dt / servo_tau)
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw = wrap(yaw + v / WHEELBASE * math.tan(steer) * dt)
        t += dt

    if csv_path is not None:
        sys.path.insert(0, os.path.join(HERE, "..", "telemetry"))
        from telemetry_core import COLUMNS
        with open(csv_path, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=COLUMNS)
            w.writeheader()
            w.writerows(rows)

    good = [abs(v) for v in lats if v is not None]
    return {
        "tamamlandi": (not out) and travelled * track.step >= laps * track.length,
        "seritten_cikti": out,
        "gidilen_m": round(travelled * track.step, 2),
        "max_sapma_cm": round(max_lat * 100, 1),
        "rms_sapma_cm": round(100 * math.sqrt(sum(v * v for v in good) / len(good)), 1) if good else None,
        "direksiyon_sinirda_%": round(100.0 * sats / max(1, ctrl_steps), 1),
        "direksiyon_ziplama": jumps,      # bir adimda 0,2 rad'dan fazla degisim sayisi
        "serit_kayip_sn": round(lost_time, 2),
        "ort_hiz": round(v_sum / v_n, 3) if v_n else None,
        "sure_sn": round(t, 1),
    }


def gerekli_direksiyon(radius):
    """Bu yaricapli viraji duz surmek icin gereken direksiyon (rad)."""
    return math.atan(WHEELBASE / radius)


def _satir(r):
    durum = "GECTI" if r["tamamlandi"] else ("CIKTI" if r["seritten_cikti"] else "BITMEDI")
    return "%-7s max %5.1f cm  rms %5s cm  sinirda %%%5.1f  serit kayip %4.1f sn  ort hiz %.2f m/s" % (
        durum, r["max_sapma_cm"], r["rms_sapma_cm"], r["direksiyon_sinirda_%"], r["serit_kayip_sn"],
        r["ort_hiz"] or 0.0)


def main():
    ap = argparse.ArgumentParser(description="AutoTrack PID / viraj simulasyonu")
    ap.add_argument("--kp", type=float, default=1.5)
    ap.add_argument("--ki", type=float, default=0.05)
    ap.add_argument("--kd", type=float, default=0.3)
    ap.add_argument("--hg", type=float, default=0.0, help="heading_gain (m/rad)")
    ap.add_argument("--v", type=float, default=0.3, help="hiz (m/s)")
    ap.add_argument("--r", type=float, default=1.0, help="viraj yaricapi, serit ortasi (m)")
    ap.add_argument("--yon", choices=["sol", "sag", "ikisi"], default="ikisi")
    ap.add_argument("--onden", type=float, default=0.0,
                    help="kameranin yanal sapmayi aracin kac m onunde olctugu (bilinmiyor; 0-0.4 deneyin)")
    ap.add_argument("--tara", action="store_true", help="Kp x heading_gain tablosu")
    ap.add_argument("--csv", help="telemetri bicimli CSV dosyasi yaz")
    ap.add_argument("--viraj-yavas", action="store_true",
                    help="virajda yavaslamayi ac (FR-19, speed_limiter_node ile ayni ayarlar)")
    ap.add_argument("--min-hiz", type=float, default=None, help="virajda en dusuk hiz (m/s)")
    a = ap.parse_args()

    def curve():
        if not a.viraj_yavas:
            return None
        c = CurveSpeed()
        if a.min_hiz is not None:
            c.set_params(min_speed=a.min_hiz)
        return c

    need = gerekli_direksiyon(a.r)
    print("Viraj yaricapi %.2f m -> gereken direksiyon %.3f rad (sol sinir %.2f, sag sinir %.2f)"
          % (a.r, need, STEER_LEFT_MAX, STEER_RIGHT_MAX))
    if need > STEER_RIGHT_MAX:
        print("  UYARI: saga viraj aracin donus sinirindan dar. Ayar ne olursa olsun "
              "saga viraji alamaz; viraji genisletin (en az %.2f m)."
              % (WHEELBASE / math.tan(STEER_RIGHT_MAX)))
    yonler = ["sol", "sag"] if a.yon == "ikisi" else [a.yon]

    if a.tara:
        kps = [0.8, 1.2, 1.5, 2.0, 2.5, 3.0]
        hgs = [0.0, 0.1, 0.2, 0.3, 0.5]
        for yon in yonler:
            print("\n%s virajlar, hiz %.2f m/s, R %.2f m  (hucre: max sapma cm, X = seritten cikti)"
                  % (yon.upper(), a.v, a.r))
            print("   Kp \\ hg " + "".join("%8.1f" % h for h in hgs))
            for kp in kps:
                cells = []
                for hg in hgs:
                    r = simulate(kp=kp, ki=a.ki, kd=a.kd, heading_gain=hg, speed=a.v,
                                 radius=a.r, direction=yon, lat_ahead=a.onden, curve=curve())
                    cells.append("%8s" % ("X" if not r["tamamlandi"] else "%.1f" % r["max_sapma_cm"]))
                print("   %5.1f    " % kp + "".join(cells))
        return

    for yon in yonler:
        r = simulate(kp=a.kp, ki=a.ki, kd=a.kd, heading_gain=a.hg, speed=a.v, radius=a.r,
                     direction=yon, lat_ahead=a.onden, curve=curve(), csv_path=(a.csv if len(yonler) == 1 or yon == "sag" else None)
                     if a.csv else None)
        print("%s virajlar: %s" % (yon.upper(), _satir(r)))
    if a.csv:
        print("CSV yazildi: %s" % a.csv)


if __name__ == "__main__":
    main()
