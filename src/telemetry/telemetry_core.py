"""
AutoTrack AI - Telemetri kaydedici (FR-26)
Sorumlu: Meryem Nur Kocak

ROS gerektirmez. Kanallardan gelen son degerleri saklar ve her cagrildiginda
CSV dosyasina bir satir yazar. ROS kismi telemetry_node.py'dedir.

Bu dosya ne icin: Arac pistte bir sey yaptiginda (durdu, yavasladi, seritten
cikti) "neden?" sorusunun cevabi buradan cikar. Her satirda o anki mod, kararin
sebebi, verilen komut ve sensorlerin o an ne gordugu yan yana durur.
"""

import csv
import math
import os
from typing import Optional

COLUMNS = [
    "t_s",              # kayit basindan beri saniye
    "state",            # /autotrack/state
    "reasons",          # /autotrack/reasons
    "manual",           # /joy LB (1/0)
    "speed_cmd",        # /drive_raw hiz (karar dugumu)
    "steering_cmd",     # /drive_raw direksiyon (PID)
    "speed_out",        # /drive hiz (Esma'nin sinirlayicisindan sonra)
    "lateral_error_m",  # /lane_error (Sevval)
    "heading_error_rad",  # /lane_error y: serit acisi, radyan (heading_gain ayari icin)
    "line_count",       # /lane_error (Sevval)
    "obstacle_m",       # /autotrack/obstacle (Sevval)
    "obstacle_valid",   # /autotrack/obstacle (Sevval)
    "detections",       # /autotrack/detections (Meryem Betul), ornek "light_red:0.91"
    "odom_speed_mps",   # /odom (aracin olculen hizi)
    "camera_fps",       # kamera saniyede kac kare yayinliyor
    "lane_fps",         # serit dugumu saniyede kac sonuc veriyor
    "detections_fps",   # taniyici saniyede kac sonuc veriyor (NFR-02: >= 15)
    "detection_latency_ms",  # kameranin cektigi an ile tespitin gelmesi arasi (ms)
]


class RateMeter:
    """Bir kanaldan saniyede kac mesaj geldigini olcer (son 'window' saniyeye bakar)."""

    def __init__(self, window: float = 1.0):
        self.window = window
        self.stamps = []

    def tick(self, t: float) -> None:
        self.stamps.append(t)
        self._trim(t)

    def rate(self, t: float) -> float:
        self._trim(t)
        return len(self.stamps) / self.window

    def _trim(self, t: float) -> None:
        while self.stamps and self.stamps[0] <= t - self.window:
            self.stamps.pop(0)


def _clean(v):
    """Bos, NaN ve sonsuz degerleri bos hucre yapar; sayilari kisaltir."""
    if v is None:
        return ""
    if isinstance(v, bool):
        return int(v)
    if isinstance(v, float):
        if not math.isfinite(v):
            return ""
        return round(v, 4)
    return v


class TelemetryLogger:
    def __init__(self, path: str, flush_every: int = 10):
        folder = os.path.dirname(path)
        if folder:
            os.makedirs(folder, exist_ok=True)
        self.path = path
        self._f = open(path, "w", newline="")
        self._w = csv.DictWriter(self._f, fieldnames=COLUMNS)
        self._w.writeheader()
        self._values = {c: None for c in COLUMNS}
        self._rows = 0
        self._flush_every = flush_every
        self._t0: Optional[float] = None

    def set(self, **fields) -> None:
        """Son degeri guncelle, ornek: logger.set(state="DRIVE", speed_cmd=0.5)"""
        for k, v in fields.items():
            if k not in self._values:
                raise KeyError("Bilinmeyen telemetri sutunu: %s" % k)
            self._values[k] = v

    def write(self, t: float) -> dict:
        """O anki degerlerle bir satir yaz."""
        if self._t0 is None:
            self._t0 = t
        row = {c: _clean(self._values[c]) for c in COLUMNS}
        row["t_s"] = round(t - self._t0, 3)
        self._w.writerow(row)
        self._rows += 1
        if self._rows % self._flush_every == 0:
            self._f.flush()      # elektrik kesilirse bile cogu satir diskte kalsin
        return row

    def close(self) -> None:
        if not self._f.closed:
            self._f.flush()
            self._f.close()
