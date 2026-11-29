#!/usr/bin/env python3
"""
AutoTrack AI - Surus analizi (WP8 test ve dogrulama; FR-29, NFR-09)
Sorumlu: Meryem Esma Eroz

Meryem Nur'un telemetri CSV'sini (run_*.csv) okuyup bir surusun karnesini cikarir:
  1. Genel: sure, otonom surulen sure, ortalama hiz
  2. Serit takibi: serit bulma orani, yanal sapma (ortalama, RMS, %95, en buyuk),
     seritte kalma orani (|sapma| < 10 cm)
  3. Direksiyon: ne kadar sure sinirda kaldi (saga/sola ayri). Sinirda cok kaliyorsa
     arac fiziksel olarak donemiyor demektir -> ayar degil viraj/hiz sorunu.
  4. Viraj anlari: direksiyonun uzun sure buyuk kaldigi bolumler ve o sirada serit kayboldu mu
  5. Serit kayip bolumleri: ne zaman, kac saniye, oncesinde direksiyon ne durumdaydi
  6. Duruslar: sebebe gore sayi ve toplam sure; 0,5 sn'den kisa "titreme" duruslari
  7. Hiz/FPS: kamera, serit, taniyici FPS ve tespit gecikmesi (NFR-02)
  8. Gorevler (NFR-09, 26 Kasim): STOP levhasi, engel, sagdan gecis / bozuk yol, kirmizi isik,
     yaya; her olay icin basarili mi. Birden fazla surus verilirse gorev basina basari orani.

Kullanim (ROS gerekmez, laptopta calisir):
  python3 analyze_run.py ~/autotrack_logs/run_2026-11-16_183549.csv
  python3 analyze_run.py run1.csv run2.csv run3.csv      # tekrarli suruslar yan yana (NFR-09)
  python3 analyze_run.py run.csv --md rapor.md           # final rapora yapistirilacak tablo
"""

import argparse
import csv
import math
import re
import statistics
from collections import OrderedDict

# Gercek direksiyon sinirlari (hardware.md, olculen). Komut bunlarin otesindeyse
# servo zaten daha fazla donemiyor.
STEER_LEFT_REAL = 0.31
STEER_RIGHT_REAL = 0.26
IN_LANE_M = 0.10          # bu kadar sapmanin altinda "seritte" sayilir
CURVE_STEER = 0.15        # |direksiyon| bundan buyuk ve...
CURVE_MIN_S = 0.8         # ...en az bu kadar surerse "viraj anı" sayilir
SHORT_STOP_S = 0.5        # bundan kisa duruslar "titreme" (genelde yanlis alarm)
LIDAR_TAMPON_M = 0.13     # LiDAR merkezi on tampondan bu kadar geride (26 Kasim olcumu)
ENGEL_MIN_BOSLUK_M = 0.10 # durdugunda tampon-engel arasi bundan azsa basarisiz (carpma riski)
DEVAM_S = 6.0             # durduktan sonra bu kadar icinde yeniden hareket etmeli
BIRLESTIR_S = 2.0         # ayni manevra icinde bu kadardan kisa kesintiler tek olay sayilir

# Gorev adi -> (karar sebebinde aranan yazi, durum)
GOREVLER = OrderedDict([
    ("STOP levhasi", ("dur levhasi", "STOP")),
    ("Engelde durma", ("engel cok yakin", "STOP")),
    ("Kirmizi isik", ("kirmizi", "STOP")),
    ("Yaya (dur)", ("seritte yaya", "STOP")),
])


def _f(v):
    try:
        x = float(v)
    except (TypeError, ValueError):
        return None
    return x if math.isfinite(x) else None


def _pct(part, whole):
    return 100.0 * part / whole if whole else 0.0


def _quantile(vals, q):
    if not vals:
        return None
    s = sorted(vals)
    k = (len(s) - 1) * q
    lo, hi = int(math.floor(k)), int(math.ceil(k))
    return s[lo] + (s[hi] - s[lo]) * (k - lo)


def _reason_key(text):
    """'serit kayip (1.2 sn)' -> 'serit kayip'; birden fazla sebep '; ' ile ayrilir."""
    parts = [re.sub(r"\s*\(.*?\)", "", p).strip() for p in (text or "").split(";")]
    parts = [p for p in parts if p]
    return " + ".join(parts) if parts else "(sebep yok)"


def _segments(flags, times):
    """flags True olan ardisik bolumleri (bas_idx, son_idx) olarak dondurur."""
    segs, start = [], None
    for i, f in enumerate(flags):
        if f and start is None:
            start = i
        elif not f and start is not None:
            segs.append((start, i - 1))
            start = None
    if start is not None:
        segs.append((start, len(flags) - 1))
    return segs


def _devam_etti(state, t, i_son, sure=DEVAM_S):
    """i_son'dan sonra sure icinde arac tekrar hareket moduna gecti mi."""
    j = i_son + 1
    while j < len(state) and t[j] - t[i_son] <= sure:
        if state[j] in ("DRIVE", "SLOW_DOWN", "AVOID_OBSTACLE", "ROAD_WORK", "TURN", "PARK"):
            return True
        j += 1
    return False


def gorevler(rows, t, state, manual):
    """Karar sebeplerinden gorev olaylarini cikarir. Donus: {gorev: [olay, ...]}."""
    reasons = [(r.get("reasons") or "") for r in rows]
    obst = [_f(r.get("obstacle_m")) for r in rows]
    out = OrderedDict((k, []) for k in list(GOREVLER) + ["Sagdan gecis", "Bozuk yol gecisi",
                                                         "Bozuk yolda yavaslama", "Yaya gecidi yavaslama"])
    for ad, (yazi, durum) in GOREVLER.items():
        flags = [state[i] == durum and not manual[i] and yazi in reasons[i] for i in range(len(rows))]
        for a, b in _segments(flags, t):
            olay = {"bas_s": round(t[a], 1), "sure_s": round(t[b] - t[a], 1),
                    "devam_etti": _devam_etti(state, t, b)}
            basari = olay["devam_etti"]
            if ad == "Engelde durma":
                d = [obst[i] for i in range(a, b + 1) if obst[i] is not None and obst[i] > 0]
                bosluk = (min(d) - LIDAR_TAMPON_M) if d else None
                olay["tampon_bosluk_cm"] = round(100 * bosluk, 0) if bosluk is not None else None
                basari = bosluk is not None and bosluk >= ENGEL_MIN_BOSLUK_M
            olay["basarili"] = bool(basari)
            out[ad].append(olay)
    # Sagdan gecis / bozuk yol: AVOID_OBSTACLE bolumleri (kisa duruslarla bolunse de tek olay)
    flags = [state[i] == "AVOID_OBSTACLE" and not manual[i] for i in range(len(rows))]
    segs = _segments(flags, t)
    birlesik = []
    for a, b in segs:
        if birlesik and t[a] - t[birlesik[-1][1]] <= BIRLESTIR_S:
            birlesik[-1] = (birlesik[-1][0], b)
        else:
            birlesik.append((a, b))
    for a, b in birlesik:
        metin = " ".join(reasons[a:b + 1])
        ad = "Bozuk yol gecisi" if "bozuk yol" in metin else "Sagdan gecis"
        dondu = "donuluyor" in metin
        kayip = any("serit kayip" in reasons[i] for i in range(a, b + 1))
        sonra = _devam_etti(state, t, b, sure=1.0) and not any(
            state[j] == "STOP" for j in range(b + 1, min(len(rows), b + 5)))
        out[ad].append({"bas_s": round(t[a], 1), "sure_s": round(t[b] - t[a], 1),
                        "geri_dondu": dondu, "serit_kayboldu": kayip,
                        "basarili": dondu and not kayip and sonra})
    for ad, yazi in (("Bozuk yolda yavaslama", "bozuk yol"), ("Yaya gecidi yavaslama", "yaya gecidi")):
        flags = [state[i] == "SLOW_DOWN" and not manual[i] and yazi in reasons[i] for i in range(len(rows))]
        for a, b in _segments(flags, t):
            out[ad].append({"bas_s": round(t[a], 1), "sure_s": round(t[b] - t[a], 1),
                            "basarili": not any(state[j] == "STOP" and "serit kayip" in reasons[j]
                                                for j in range(a, min(len(rows), b + 5)))})
    return out


def analyze(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    if len(rows) < 2:
        return {"dosya": path, "bos": True}

    t = [_f(r["t_s"]) or 0.0 for r in rows]
    dt = [t[i + 1] - t[i] for i in range(len(t) - 1)] + [0.0]
    state = [r.get("state") or "?" for r in rows]
    manual = [str(r.get("manual", "")).strip() in ("1", "True", "true") for r in rows]
    speed_out = [_f(r.get("speed_out")) for r in rows]
    steer = [_f(r.get("steering_cmd")) for r in rows]
    lat = [_f(r.get("lateral_error_m")) for r in rows]
    lines = [int(_f(r.get("line_count")) or 0) for r in rows]
    odom = [_f(r.get("odom_speed_mps")) for r in rows]

    # Otonom ve hareket halinde: manuel degil, limiter sonrasi hiz > 0
    moving = [(not manual[i]) and (speed_out[i] or 0.0) > 0.01 and state[i] != "STOP"
              for i in range(len(rows))]
    T = t[-1] - t[0]
    T_move = sum(dt[i] for i in range(len(rows)) if moving[i])

    # --- serit takibi (hareket halindeyken) ---
    found_t = sum(dt[i] for i in range(len(rows)) if moving[i] and lines[i] > 0)
    lat_mv = [abs(lat[i]) for i in range(len(rows)) if moving[i] and lines[i] > 0 and lat[i] is not None]
    in_lane_t = sum(dt[i] for i in range(len(rows))
                    if moving[i] and lines[i] > 0 and lat[i] is not None and abs(lat[i]) < IN_LANE_M)

    # --- direksiyon sinirda ---
    sat_r = sum(dt[i] for i in range(len(rows))
                if moving[i] and steer[i] is not None and steer[i] <= -STEER_RIGHT_REAL)
    sat_l = sum(dt[i] for i in range(len(rows))
                if moving[i] and steer[i] is not None and steer[i] >= STEER_LEFT_REAL)

    # --- viraj anlari ---
    curve_flags = [moving[i] and steer[i] is not None and abs(steer[i]) >= CURVE_STEER
                   for i in range(len(rows))]
    curves = []
    for a, b in _segments(curve_flags, t):
        dur = t[b] - t[a] + dt[b]
        if dur < CURVE_MIN_S:
            continue
        seg_steer = [steer[i] for i in range(a, b + 1) if steer[i] is not None]
        side = "sol" if statistics.mean(seg_steer) > 0 else "sag"
        lim = STEER_LEFT_REAL if side == "sol" else STEER_RIGHT_REAL
        sat = sum(dt[i] for i in range(a, b + 1) if abs(steer[i] or 0) >= lim)
        # viraj icinde veya hemen sonrasinda (1 sn) serit kayboldu mu
        end_look = b
        while end_look + 1 < len(rows) and t[end_look + 1] - t[b] <= 1.0:
            end_look += 1
        lost = any(lines[i] == 0 for i in range(a, end_look + 1))
        lats = [abs(lat[i]) for i in range(a, b + 1) if lat[i] is not None and lines[i] > 0]
        curves.append({
            "bas_s": round(t[a], 1), "sure_s": round(dur, 1), "yon": side,
            "max_direksiyon": round(max(abs(s) for s in seg_steer), 3),
            "sinirda_%": round(_pct(sat, dur), 0),
            "max_sapma_cm": round(100 * max(lats), 1) if lats else None,
            "serit_kayboldu": lost,
        })

    # --- serit kayip bolumleri (otonom surus sirasinda) ---
    auto = [not manual[i] and state[i] not in ("MANUAL_OVERRIDE", "?") for i in range(len(rows))]
    lost_flags = [auto[i] and lines[i] == 0 for i in range(len(rows))]
    losses = []
    for a, b in _segments(lost_flags, t):
        dur = t[b] - t[a] + dt[b]
        before = [steer[i] for i in range(max(0, a - 10), a) if steer[i] is not None]
        losses.append({
            "bas_s": round(t[a], 1), "sure_s": round(dur, 2),
            "onceki_direksiyon": round(statistics.mean(before), 3) if before else None,
        })

    # --- duruslar ---
    stop_flags = [state[i] == "STOP" and not manual[i] for i in range(len(rows))]
    stops = OrderedDict()
    short = 0
    n_stops = 0
    for a, b in _segments(stop_flags, t):
        dur = t[b] - t[a] + dt[b]
        key = _reason_key(rows[a].get("reasons"))
        if key.startswith("basla komutu bekleniyor"):
            continue
        n_stops += 1
        if dur < SHORT_STOP_S:
            short += 1
        s = stops.setdefault(key, {"sayi": 0, "toplam_s": 0.0, "kisa": 0})
        s["sayi"] += 1
        s["toplam_s"] += dur
        s["kisa"] += dur < SHORT_STOP_S

    # --- FPS ve gecikme (hareket halindeyken medyan) ---
    def med(col):
        v = [_f(rows[i].get(col)) for i in range(len(rows)) if moving[i]]
        v = [x for x in v if x is not None and x > 0]
        return round(statistics.median(v), 1) if v else None

    odom_mv = [odom[i] for i in range(len(rows)) if moving[i] and odom[i] is not None]
    gorev = gorevler(rows, t, state, manual)

    return {
        "dosya": path, "bos": False,
        "sure_s": round(T, 1),
        "otonom_hareket_s": round(T_move, 1),
        "ort_hiz_mps": round(statistics.mean(odom_mv), 2) if odom_mv else None,
        "serit_bulma_%": round(_pct(found_t, T_move), 1),
        "seritte_kalma_%": round(_pct(in_lane_t, T_move), 1),
        "ort_sapma_cm": round(100 * statistics.mean(lat_mv), 1) if lat_mv else None,
        "rms_sapma_cm": round(100 * math.sqrt(sum(x * x for x in lat_mv) / len(lat_mv)), 1) if lat_mv else None,
        "p95_sapma_cm": round(100 * _quantile(lat_mv, 0.95), 1) if lat_mv else None,
        "max_sapma_cm": round(100 * max(lat_mv), 1) if lat_mv else None,
        "direksiyon_sinirda_sag_s": round(sat_r, 1),
        "direksiyon_sinirda_sol_s": round(sat_l, 1),
        "viraj_anlari": curves,
        "serit_kayiplari": losses,
        "serit_kayip_toplam_s": round(sum(x["sure_s"] for x in losses), 1),
        "durus_sayisi": n_stops,
        "kisa_durus_sayisi": short,
        "duruslar": stops,
        "kamera_fps": med("camera_fps"),
        "serit_fps": med("lane_fps"),
        "tespit_fps": med("detections_fps"),
        "tespit_gecikme_ms": med("detection_latency_ms"),
        "gorevler": gorev,
    }


def yorum(r):
    """Sonuclardan kisa, elle yazilmis gibi okunabilir cikarimlar."""
    out = []
    if r["viraj_anlari"]:
        def bad(c):
            return c["serit_kayboldu"] or (c["max_sapma_cm"] or 0) > 20
        sat = [c for c in r["viraj_anlari"] if c["sinirda_%"] >= 50]
        sat_bad = [c for c in sat if bad(c)]
        if sat_bad:
            out.append("%d viraj aninda direksiyon cogunlukla gercek sinirdaydi ve arac seritten "
                       "kacti: arac fiziksel olarak daha fazla donemiyor. Ayar yetmez; viraji "
                       "genisletin ya da virajda yavaslayin." % len(sat_bad))
        elif sat:
            out.append("%d viraj aninda direksiyon cogunlukla sinirdaydi ama arac seritte kaldi: "
                       "marj az. Viraji biraz genisletmek ya da virajda yavaslamak guvenlik payi "
                       "kazandirir." % len(sat))
        lost = [c for c in r["viraj_anlari"] if bad(c) and c["sinirda_%"] < 50]
        if lost:
            out.append("%d viraj aninda serit kayboldu/sapma buyudu ama direksiyon sinirda degildi: "
                       "PID gec/yumusak kaliyor. Kp'yi artirin ve heading_gain'i acin." % len(lost))
    if r["serit_kayiplari"] and not r["viraj_anlari"]:
        small = [x for x in r["serit_kayiplari"]
                 if x["onceki_direksiyon"] is not None and abs(x["onceki_direksiyon"]) < CURVE_STEER]
        if small and sum(x["sure_s"] for x in small) > 1.0:
            out.append("Serit, direksiyon henuz kucukken kayboldu: arac viraja girerken yeterince "
                       "erken donmuyor olabilir (heading_gain) ya da algilama kaciriyor. Kayit "
                       "videosuyla karsilastirin.")
    if r["kisa_durus_sayisi"] and r["kisa_durus_sayisi"] >= 0.5 * max(1, r["durus_sayisi"]):
        out.append("Duruslarin %d/%d'i %.1f sn'den kisa: buyuk ihtimalle yanlis alarm (titreme). "
                   "En sik sebebe bakin." % (r["kisa_durus_sayisi"], r["durus_sayisi"], SHORT_STOP_S))
    if r["tespit_fps"] is not None and r["tespit_fps"] < 15:
        out.append("Taniyici FPS %.1f < 15 (NFR-02 saglanmiyor)." % r["tespit_fps"])
    if r["serit_bulma_%"] < 90:
        out.append("Hareket halindeyken seridin bulunma orani %%%.0f: ya algilama kaciriyor "
                   "ya da arac seritten cikip seridi kaybediyor. Kayip anlarini kayit "
                   "videosuyla karsilastirin." % r["serit_bulma_%"])
    return out


def print_report(r):
    if r["bos"]:
        print("%s: bos dosya" % r["dosya"])
        return
    print("=" * 70)
    print("Surus: %s" % r["dosya"])
    print("=" * 70)
    print("Toplam %.1f sn, otonom hareket %.1f sn, ortalama hiz %s m/s"
          % (r["sure_s"], r["otonom_hareket_s"], r["ort_hiz_mps"]))
    print("\nSerit takibi (hareket halindeyken)")
    print("  Serit bulma  %%%5.1f   Seritte kalma (<%d cm) %%%5.1f"
          % (r["serit_bulma_%"], IN_LANE_M * 100, r["seritte_kalma_%"]))
    print("  Yanal sapma: ort %s cm, RMS %s cm, %%95 %s cm, en buyuk %s cm"
          % (r["ort_sapma_cm"], r["rms_sapma_cm"], r["p95_sapma_cm"], r["max_sapma_cm"]))
    print("  Direksiyon gercek sinirda: saga %.1f sn, sola %.1f sn"
          % (r["direksiyon_sinirda_sag_s"], r["direksiyon_sinirda_sol_s"]))
    print("\nViraj anlari (%d)" % len(r["viraj_anlari"]))
    for c in r["viraj_anlari"]:
        print("  %7.1f sn  %4.1f sn  %-3s  max dir %.3f  sinirda %%%3.0f  max sapma %s cm  %s"
              % (c["bas_s"], c["sure_s"], c["yon"], c["max_direksiyon"], c["sinirda_%"],
                 c["max_sapma_cm"], "SERIT KAYBOLDU" if c["serit_kayboldu"] else ""))
    print("\nSerit kayip bolumleri (%d, toplam %.1f sn)" % (len(r["serit_kayiplari"]), r["serit_kayip_toplam_s"]))
    for x in sorted(r["serit_kayiplari"], key=lambda x: -x["sure_s"])[:10]:
        print("  %7.1f sn'de %5.2f sn  (oncesinde direksiyon %s)" % (x["bas_s"], x["sure_s"], x["onceki_direksiyon"]))
    print("\nDuruslar: %d (bunlarin %d'i %.1f sn'den kisa)" % (r["durus_sayisi"], r["kisa_durus_sayisi"], SHORT_STOP_S))
    for k, v in sorted(r["duruslar"].items(), key=lambda kv: -kv[1]["sayi"]):
        print("  %-40s %4d kez, toplam %6.1f sn, kisa %d" % (k[:40], v["sayi"], v["toplam_s"], v["kisa"]))
    print("\nFPS (medyan): kamera %s, serit %s, taniyici %s; tespit gecikmesi %s ms"
          % (r["kamera_fps"], r["serit_fps"], r["tespit_fps"], r["tespit_gecikme_ms"]))
    print("\nGorevler (NFR-09)")
    for ad, olaylar in r["gorevler"].items():
        if not olaylar:
            continue
        ok = sum(o["basarili"] for o in olaylar)
        print("  %-24s %d/%d basarili" % (ad, ok, len(olaylar)))
        for o in olaylar:
            ek = ", ".join("%s=%s" % (k, v) for k, v in o.items() if k not in ("bas_s", "basarili"))
            print("      %7.1f sn  %s  (%s)" % (o["bas_s"], "OK " if o["basarili"] else "HATA", ek))
    y = yorum(r)
    if y:
        print("\nYorum")
        for s in y:
            print("  - " + s)
    print()


TABLE_ROWS = [
    ("Otonom hareket (sn)", "otonom_hareket_s"),
    ("Ortalama hız (m/s)", "ort_hiz_mps"),
    ("Şerit bulma (%)", "serit_bulma_%"),
    ("Şeritte kalma, <10 cm (%)", "seritte_kalma_%"),
    ("Yanal sapma RMS (cm)", "rms_sapma_cm"),
    ("Yanal sapma %95 (cm)", "p95_sapma_cm"),
    ("En büyük sapma (cm)", "max_sapma_cm"),
    ("Şerit kayıp toplam (sn)", "serit_kayip_toplam_s"),
    ("Duruş sayısı", "durus_sayisi"),
    ("Kısa (<0,5 sn) duruş", "kisa_durus_sayisi"),
    ("Direksiyon sınırda, sağ (sn)", "direksiyon_sinirda_sag_s"),
    ("Direksiyon sınırda, sol (sn)", "direksiyon_sinirda_sol_s"),
    ("Tanıyıcı FPS (medyan)", "tespit_fps"),
    ("Tespit gecikmesi (ms)", "tespit_gecikme_ms"),
]


def gorev_ozeti(results):
    """Butun suruslerde gorev basina basarili/toplam. {gorev: (basarili, toplam)}"""
    oz = OrderedDict()
    for r in results:
        for ad, olaylar in r.get("gorevler", {}).items():
            b, n = oz.get(ad, (0, 0))
            oz[ad] = (b + sum(o["basarili"] for o in olaylar), n + len(olaylar))
    return OrderedDict((k, v) for k, v in oz.items() if v[1])


def markdown(results):
    names = [r["dosya"].replace("\\", "/").split("/")[-1].replace(".csv", "") for r in results]
    lines = ["| Ölçüt | " + " | ".join(names) + " |",
             "|---|" + "---|" * len(names)]
    for label, key in TABLE_ROWS:
        lines.append("| %s | %s |" % (label, " | ".join(str(r.get(key, "")) for r in results)))
    oz = gorev_ozeti(results)
    if oz:
        lines += ["", "| Görev | " + " | ".join(names) + " | Toplam | Başarı (%) |",
                  "|---|" + "---|" * (len(names) + 2)]
        for ad, (b, n) in oz.items():
            hucre = []
            for r in results:
                ol = r.get("gorevler", {}).get(ad, [])
                hucre.append("%d/%d" % (sum(o["basarili"] for o in ol), len(ol)) if ol else "-")
            lines.append("| %s | %s | %d/%d | %.0f |" % (ad, " | ".join(hucre), b, n, _pct(b, n)))
    return "\n".join(lines) + "\n"


def main():
    ap = argparse.ArgumentParser(description="AutoTrack surus analizi (telemetri CSV)")
    ap.add_argument("csv", nargs="+", help="telemetri dosyalari (run_*.csv)")
    ap.add_argument("--md", help="ozet tabloyu Markdown olarak bu dosyaya yaz")
    a = ap.parse_args()
    results = [analyze(p) for p in a.csv]
    for r in results:
        print_report(r)
    ok = [r for r in results if not r["bos"]]
    if len(ok) > 1:
        print(markdown(ok))
        print("Gorev basina basari (butun suruslar):")
        for ad, (b, n) in gorev_ozeti(ok).items():
            print("  %-24s %d/%d  (%%%.0f)" % (ad, b, n, _pct(b, n)))
    if a.md and ok:
        with open(a.md, "w", encoding="utf-8") as f:
            f.write(markdown(ok))
        print("Markdown tablo yazildi: %s" % a.md)


if __name__ == "__main__":
    main()
