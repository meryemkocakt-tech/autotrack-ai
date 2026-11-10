"""
AutoTrack AI - Karar motoru durum makinesi (WP4)
Sorumlu: Meryem Nur Kocak

Bu dosya aracin hangi modda olacagina ve ne hizla gidecegine karar verir.
Direksiyonu cevirmez (o is Esma'nin PID'inde). ROS gerektirmez; sade Python'dur.
Arac gelince karar dugumu (ROS kabugu) kanallardan gelen bilgiyi buraya verecek.

Kullanim:
    fsm = DecisionFSM()
    karar = fsm.update(Inputs(t=..., manual=..., line_count=..., ...))
    karar.state   -> "DRIVE", "SLOW_DOWN", "STOP", "AVOID_OBSTACLE", "MANUAL_OVERRIDE"
    karar.speed   -> m/s (manuelde None: hizi joystick belirler)
    karar.reasons -> neden bu karar verildi (telemetri icin)

Bilgilerin kaynagi (bkz. docs/interfaces.md):
    manual, start_pressed  -> /joy (aracin hazir joystick kanali)
    line_count             -> /lane_error (Sevval)
    obstacle_m, ..._valid  -> /autotrack/obstacle (Sevval)
    side_lane_free         -> /autotrack/obstacle (Sevval)
    detections             -> /autotrack/detections (Meryem Betul)
"""

from dataclasses import dataclass, field
from typing import List, Optional


# ---------------------------------------------------------------------------
# AYARLAR
# Arac gelince denenip degistirilecek sayilar hepsi burada.
# ---------------------------------------------------------------------------
PARAMS = {
    # Hizlar (m/s). Aracin olculen en yuksek hizi ~0,87 m/s.
    "SPEED_DRIVE": 0.50,
    "SPEED_SLOW": 0.25,
    "SPEED_AVOID": 0.25,

    # Engel mesafeleri (m). Girme ve cikma esikleri farkli (dur-kalk yapmasin diye).
    "OBST_STOP_ENTER": 0.50,
    "OBST_STOP_EXIT": 0.70,
    "OBST_SLOW_ENTER": 1.00,
    "OBST_SLOW_EXIT": 1.20,

    # Engelden kacis. Yan seride gecis manevrasini henuz kimse yazmadi;
    # o yuzden kapali. Kapaliyken arac engelin onunde durur.
    "ENABLE_AVOID": False,

    # Tespitler (Meryem Betul). Goruntu 1280x720 piksel.
    "MIN_SCORE": 0.70,           # bundan az eminse yok say
    "IMAGE_W": 1280,
    # "Yakin" karari: kutunun yuksekligi (piksel) en az bu kadarsa.
    # TAHMINI degerler - arac gelince olculecek.
    "CLOSE_H_STOP_SIGN": 120,
    "CLOSE_H_LIGHT": 80,
    "CLOSE_H_PEDESTRIAN": 200,
    "CLOSE_H_CROSSING_SIGN": 100,
    "CLOSE_H_SPEED_SIGN": 100,
    # Yaya "seridin ortasinda" sayilir: kutu merkezi goruntunun orta yarisindaysa.
    "CENTER_ZONE_RATIO": 0.25,   # merkezden saga/sola goruntu genisliginin %25'i

    # Sureler (saniye)
    "STOP_SIGN_WAIT": 3.0,       # dur levhasinda bekleme
    "STOP_SIGN_IGNORE": 5.0,     # bekledikten sonra ayni levhayi gormezden gelme
    "LIGHT_TIMEOUT": 3.0,        # kirmizidan sonra hic isik gorulmezse devam
    "CROSSING_SLOW_HOLD": 2.0,   # yaya gecidi levhasi kaybolduktan sonra yavas kalma
    "SPEED_LIMIT_HOLD": 10.0,    # hiz siniri levhasindan sonra yavas gitme suresi
    "LANE_LOST_SLOW": 0.5,       # cizgi bu kadar gorunmezse yavasla
    "LANE_LOST_STOP": 1.5,       # cizgi bu kadar gorunmezse dur
}

# Meryem Betul'un sinif adlari (configs/classes.txt). Ada gore kontrol ediyoruz.
SIGN_STOP = "sign_stop"
SIGN_CROSSING = "sign_pedestrian_crossing"
SIGN_SPEED = "sign_speed_limit"
LIGHT_RED = "light_red"
LIGHT_YELLOW = "light_yellow"
LIGHT_GREEN = "light_green"
PEDESTRIAN = "pedestrian"
# Sonra eklenecek siniflar (adlar kesinlesmedi):
# sign_turn_left, sign_turn_right, sign_parking (FR-21, Meryem Nur), sign_road_work

# Modlar
DRIVE = "DRIVE"
SLOW_DOWN = "SLOW_DOWN"
STOP = "STOP"
AVOID_OBSTACLE = "AVOID_OBSTACLE"
MANUAL_OVERRIDE = "MANUAL_OVERRIDE"


# ---------------------------------------------------------------------------
# GIRDI VE CIKTI
# ---------------------------------------------------------------------------
@dataclass
class Detection:
    """Betul'un taniyicisindan gelen tek bir tespit."""
    cls: str            # results[0].id, ornek "sign_stop"
    score: float        # results[0].score, 0-1
    cx: float = 640.0   # bbox.center.x (piksel)
    cy: float = 360.0   # bbox.center.y (piksel)
    w: float = 0.0      # bbox.size_x (piksel)
    h: float = 0.0      # bbox.size_y (piksel)


@dataclass
class Inputs:
    """Bir andaki butun bilgiler."""
    t: float                               # zaman (saniye)
    manual: bool = False                   # LB basili mi
    start_pressed: bool = False            # "basla" komutu geldi mi
    line_count: Optional[int] = None       # 0, 1, 2; None = bu anda bilgi yok
    obstacle_m: Optional[float] = None     # en yakin engel (m); None = bilgi yok
    obstacle_valid: bool = True            # olcum guvenilir mi
    side_lane_free: bool = False           # yan serit bos mu
    detections: List[Detection] = field(default_factory=list)


@dataclass
class Decision:
    state: str
    speed: Optional[float]
    reasons: List[str]


# ---------------------------------------------------------------------------
# DURUM MAKINESI
# ---------------------------------------------------------------------------
class DecisionFSM:
    def __init__(self, params: Optional[dict] = None):
        self.p = dict(PARAMS)
        if params:
            self.p.update(params)

        self.state = STOP
        self.started = False             # arac acilinca "basla" bekler

        # Hafizada tutulanlar (karar gecmise bagli oldugu icin)
        self.obstacle_level = "clear"    # "clear", "slow", "stop"
        self.lane_last_seen = None       # cizginin en son goruldugu an
        self.stop_sign_until = -1.0      # dur levhasinda bu ana kadar bekle
        self.stop_sign_ignore_until = -1.0
        self.light_stop = False          # kirmizi/sari yuzunden duruyor mu
        self.light_last_seen = -1.0
        self.crossing_until = -1.0
        self.speed_limit_until = -1.0

    # ---- yardimci kontroller ------------------------------------------------
    def _confident(self, dets: List[Detection]) -> List[Detection]:
        return [d for d in dets if d.score >= self.p["MIN_SCORE"]]

    def _close(self, d: Detection, key: str) -> bool:
        return d.h >= self.p[key]

    def _in_center(self, d: Detection) -> bool:
        mid = self.p["IMAGE_W"] / 2.0
        return abs(d.cx - mid) <= self.p["IMAGE_W"] * self.p["CENTER_ZONE_RATIO"]

    def _update_obstacle(self, inp: Inputs) -> None:
        # Bilgi yoksa ya da guvenilmezse eski seviyeyi koru.
        if inp.obstacle_m is None or not inp.obstacle_valid:
            return
        d = inp.obstacle_m
        p = self.p
        lvl = self.obstacle_level
        if lvl == "stop":
            if d > p["OBST_STOP_EXIT"]:
                lvl = "clear" if d > p["OBST_SLOW_EXIT"] else "slow"
        elif lvl == "slow":
            if d < p["OBST_STOP_ENTER"]:
                lvl = "stop"
            elif d > p["OBST_SLOW_EXIT"]:
                lvl = "clear"
        else:
            if d < p["OBST_STOP_ENTER"]:
                lvl = "stop"
            elif d < p["OBST_SLOW_ENTER"]:
                lvl = "slow"
        self.obstacle_level = lvl

    def _update_lane(self, inp: Inputs) -> float:
        """Seridin kac saniyedir kayip oldugunu dondurur."""
        if self.lane_last_seen is None:
            self.lane_last_seen = inp.t
        if inp.line_count is not None and inp.line_count > 0:
            self.lane_last_seen = inp.t
        if inp.line_count == 0:
            return inp.t - self.lane_last_seen
        # Cizgi var ya da bu anda serit bilgisi yok: kayip sayma.
        return 0.0

    def _update_detections(self, inp: Inputs) -> List[str]:
        """Levha/isik hafizasini gunceller, yaya kararini dondurur."""
        t = inp.t
        p = self.p
        pedestrian = []
        for d in self._confident(inp.detections):
            if d.cls == SIGN_STOP and self._close(d, "CLOSE_H_STOP_SIGN"):
                if t >= self.stop_sign_ignore_until:
                    self.stop_sign_until = t + p["STOP_SIGN_WAIT"]
                    self.stop_sign_ignore_until = (
                        t + p["STOP_SIGN_WAIT"] + p["STOP_SIGN_IGNORE"])
            elif d.cls in (LIGHT_RED, LIGHT_YELLOW) and self._close(d, "CLOSE_H_LIGHT"):
                self.light_stop = True
                self.light_last_seen = t
            elif d.cls == LIGHT_GREEN:
                self.light_stop = False
            elif d.cls == SIGN_CROSSING and self._close(d, "CLOSE_H_CROSSING_SIGN"):
                self.crossing_until = t + p["CROSSING_SLOW_HOLD"]
            elif d.cls == SIGN_SPEED and self._close(d, "CLOSE_H_SPEED_SIGN"):
                self.speed_limit_until = t + p["SPEED_LIMIT_HOLD"]
            elif d.cls == PEDESTRIAN:
                if self._in_center(d) and self._close(d, "CLOSE_H_PEDESTRIAN"):
                    pedestrian.append("stop")
                else:
                    pedestrian.append("slow")
            # Diger siniflar (donus, park, yol calismasi): henuz kural yok.
            # Park manevrasi (FR-21) buraya eklenecek.

        if self.light_stop and t - self.light_last_seen > p["LIGHT_TIMEOUT"]:
            self.light_stop = False
        return pedestrian

    # ---- ana karar ----------------------------------------------------------
    def update(self, inp: Inputs) -> Decision:
        p = self.p
        t = inp.t

        # Hafizayi her durumda guncelle (manuelde bile levhalari takip et).
        self._update_obstacle(inp)
        lane_lost_for = self._update_lane(inp)
        pedestrian = self._update_detections(inp)

        # 1) Manuel her seyi ezer.
        if inp.manual:
            self.started = False   # LB birakilinca tekrar "basla" beklenir
            return self._set(MANUAL_OVERRIDE, None, ["joystick LB basili"])

        # 2) Basla komutu.
        if inp.start_pressed:
            self.started = True
        if not self.started:
            return self._set(STOP, 0.0, ["basla komutu bekleniyor"])

        # 3) Durma sebepleri
        stop_reasons = []
        avoid = False
        if self.obstacle_level == "stop":
            if p["ENABLE_AVOID"] and inp.side_lane_free:
                avoid = True
            else:
                stop_reasons.append("engel cok yakin")
        if self.light_stop:
            stop_reasons.append("kirmizi/sari isik")
        if t < self.stop_sign_until:
            stop_reasons.append("dur levhasi")
        if "stop" in pedestrian:
            stop_reasons.append("seritte yaya")
        if lane_lost_for >= p["LANE_LOST_STOP"]:
            stop_reasons.append("serit kayip (%.1f sn)" % lane_lost_for)
        if stop_reasons:
            return self._set(STOP, 0.0, stop_reasons)

        # 4) Engelden kacis
        if avoid:
            return self._set(AVOID_OBSTACLE, p["SPEED_AVOID"], ["engel, yan serit bos"])

        # 5) Yavaslama sebepleri
        slow_reasons = []
        if self.obstacle_level == "slow":
            slow_reasons.append("engel yaklasiyor")
        if "slow" in pedestrian:
            slow_reasons.append("yaya var")
        if t < self.crossing_until:
            slow_reasons.append("yaya gecidi levhasi")
        if t < self.speed_limit_until:
            slow_reasons.append("hiz siniri levhasi")
        if lane_lost_for >= p["LANE_LOST_SLOW"]:
            slow_reasons.append("serit kayip (%.1f sn)" % lane_lost_for)
        if slow_reasons:
            return self._set(SLOW_DOWN, p["SPEED_SLOW"], slow_reasons)

        # 6) Engel yok: normal surus
        return self._set(DRIVE, p["SPEED_DRIVE"], ["yol acik"])

    def _set(self, state: str, speed: Optional[float], reasons: List[str]) -> Decision:
        self.state = state
        return Decision(state, speed, reasons)
