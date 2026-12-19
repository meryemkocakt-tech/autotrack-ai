"""
AutoTrack AI - Hiz sinirlayicinin ROS'suz cekirdegi (NFR-04, FR-19)
Sorumlu: Meryem Esma Eroz (WP1)

speed_limiter_node.py her /drive_raw mesajini buradan gecirir. ROS gerektirmedigi
icin test edilebilir (test_speed_limiter_core.py).
"""

import math


def parse_max_speed(value, fallback=0.6):
    """ROS parametresi ya da yaml'dan gelen hiz sinirini guvenle sayiya cevirir.

    Foxy'de `-p max_speed:=1` tam sayi olarak gelir; eski kod `.double_value` okudugu
    icin bunu 0.0 goruyordu (arac hic gitmezdi). Bozuk, eksi ya da sonsuz deger
    gelirse `fallback` kullanilir ve ikinci donus degeri bir uyari metni olur.
    """
    try:
        v = float(value)
    except (TypeError, ValueError):
        return float(fallback), "max_speed sayi degil (%r), %.2f kullaniliyor" % (value, fallback)
    if not math.isfinite(v) or v < 0:
        return float(fallback), "max_speed gecersiz (%r), %.2f kullaniliyor" % (value, fallback)
    return v, None


def limit_command(speed, steering, max_speed, curve=None, now=None, kopru=None):
    """(hiz, direksiyon) -> sinirlanmis (hiz, direksiyon).

    - NaN/sonsuz hiz ya da direksiyon 0 olur (guvenli taraf).
    - Hiz +-max_speed araligina kirpilir.
    - curve (CurveSpeed) verilirse virajda yavaslatir; hizi asla artirmaz.
    - kopru (kopru.Kopru) verilirse rampada hizi ayarlar (FR-04); max_speed'i asmaz,
      hiz <= 0 (DUR) komutuna dokunmaz.
    """
    warn = None
    try:
        speed = float(speed)
    except (TypeError, ValueError):
        speed = float("nan")
    try:
        steering = float(steering)
    except (TypeError, ValueError):
        steering = float("nan")
    if not math.isfinite(speed):
        speed, warn = 0.0, "Gecersiz hiz (NaN/inf) geldi, 0 yapildi"
    if not math.isfinite(steering):
        steering = 0.0
    speed = max(-max_speed, min(max_speed, speed))
    if curve is not None and now is not None:
        speed = float(curve.apply(speed, steering, now))
    if kopru is not None and now is not None:
        speed = float(kopru.uygula(speed, now, max_speed))
    return speed, steering, warn
