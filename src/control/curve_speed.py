"""
AutoTrack AI - Virajda yavaslama (FR-19)
Sorumlu: Meryem Esma Eroz (WP1)

ROS gerektirmez; speed_limiter_node.py ve pid_sim.py ayni sinifi kullanir.

Fikir: Direksiyon ne kadar kirikse arac o kadar dar bir virajdadir. Direksiyon
`steer_start`'i gecince hiz dogrusal olarak duser, `steer_full`'da `min_speed`'e
iner. Yavaslama aninda uygulanir; hizlanma ise `accel` (m/s^2) ile yavas yavas
olur, boylece tek karelik bir direksiyon sicramasi hizi zipla zipla oynatmaz.

Sadece yavaslatir: gelen hizdan buyuk bir deger asla cikmaz. Hiz 0 ise 0 kalir.
Geri vites (eksi hiz) de ayni oranda yavaslar.
"""

import math

DEFAULTS = {
    "enabled": True,
    "steer_start": 0.12,   # rad: bunun altinda hiz degismez (duz yol, kucuk duzeltmeler)
    "steer_full": 0.26,    # rad: sag direksiyonun fiziksel siniri; burada hiz min_speed
    "min_speed": 0.20,     # m/s: en dar virajdaki hiz
    "accel": 0.30,         # m/s^2: viraj cikisinda hizlanma
}


def _ok(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


class CurveSpeed:
    def __init__(self, **params):
        self.p = dict(DEFAULTS)
        self.set_params(**params)
        self.reset()

    def set_params(self, **params):
        """Gecersiz (NaN, eksi, ters sirali) degerleri reddeder; True/False dondurur."""
        new = dict(self.p)
        for k, v in params.items():
            if k not in DEFAULTS:
                return False
            if k == "enabled":
                new[k] = bool(v)
                continue
            if not _ok(v) or v < 0:
                return False
            new[k] = float(v)
        if new["steer_full"] <= new["steer_start"] or new["accel"] <= 0:
            return False
        self.p = new
        return True

    def reset(self):
        self.last_speed = None
        self.last_t = None

    def target(self, speed, steering):
        """Bu direksiyon icin izin verilen en yuksek hiz (zaman ve hizlanma yok)."""
        if not self.p["enabled"] or not _ok(speed) or speed == 0.0:
            return speed
        s = abs(steering) if _ok(steering) else 0.0
        mag = abs(speed)
        lo, hi = self.p["steer_start"], self.p["steer_full"]
        floor = min(self.p["min_speed"], mag)
        if s <= lo:
            limit = mag
        elif s >= hi:
            limit = floor
        else:
            k = (s - lo) / (hi - lo)
            limit = mag - k * (mag - floor)
        return math.copysign(limit, speed)

    def apply(self, speed, steering, t):
        """Hizlanma sinirli hiz. t: saniye (artan)."""
        want = self.target(speed, steering)
        if not self.p["enabled"] or not _ok(want) or want == 0.0 or not _ok(t):
            self.last_speed, self.last_t = want if _ok(want) else None, t if _ok(t) else None
            return want
        if self.last_speed is None or self.last_t is None or \
                (self.last_speed > 0) != (want > 0) or self.last_speed == 0.0:
            out = want
        else:
            dt = max(0.0, t - self.last_t)
            prev = abs(self.last_speed)
            if abs(want) <= prev:
                out = want                                   # yavaslama: hemen
            else:
                out = math.copysign(min(abs(want), prev + self.p["accel"] * dt), want)
        self.last_speed, self.last_t = out, t
        return out
