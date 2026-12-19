"""
AutoTrack AI - Karar motoru durum makinesi (WP4)
Sorumlu: Meryem Nur Kocak

Bu dosya aracin hangi modda olacagina ve ne hizla gidecegine karar verir.
Direksiyonu cevirmez (o is Esma'nin PID'inde). ROS gerektirmez; sade Python'dur.
Arac gelince karar dugumu (ROS kabugu) kanallardan gelen bilgiyi buraya verecek.

Kullanim:
    fsm = DecisionFSM()
    karar = fsm.update(Inputs(t=..., manual=..., line_count=..., ...))
    karar.state   -> "DRIVE", "SLOW_DOWN", "STOP", "AVOID_OBSTACLE", "MANUAL_OVERRIDE",
                     "TURN", "PARK", "ROAD_WORK"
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
# AYARLAR (varsayilan degerler)
# Aracta kullanilan asil degerler configs/autotrack.yaml'daki "decision"
# bolumundedir (NFR-06). Sayi degistirmek icin o dosyayi degistirin.
# ---------------------------------------------------------------------------
PARAMS = {
    # Hizlar (m/s). Aracin olculen en yuksek hizi ~0,87 m/s.
    "SPEED_DRIVE": 0.50,
    "SPEED_SLOW": 0.25,
    "SPEED_AVOID": 0.25,

    # Engel mesafeleri (m). Girme ve cikma esikleri farkli (dur-kalk yapmasin diye).
    # 30 Kasim pist (Sevval): 0,2 ve 0,3 komutunda arac 0,86 m/s gidiyor, "yavasla" etkisiz.
    # 0,5 m'de dur + 0,2 sn onay = 26 cm daha gidip tampon kutuya degdi. Mesafeler buyutuldu.
    "OBST_STOP_ENTER": 0.80,
    "OBST_STOP_EXIT": 1.00,
    "OBST_SLOW_ENTER": 1.30,
    "OBST_SLOW_EXIT": 1.50,
    "OBST_CONFIRM_S": 0.2,      # engel bu kadar sn ust uste yakin kalmadan DURMA (beklerken yavaslar)
    # 27 Kasim pist: LiDAR alcak kutuyu uzaktan az noktayla goruyor, mesafe bir gorunup bir
    # "bos" oluyor. Her "bos"ta yavaslama bitiyor, durma sayaci sifirlaniyordu; arac kutuya
    # tam hizla gelip son anda (0,46 m) durdu. Iki onlem:
    "OBST_SLOW_HOLD_S": 0.8,    # yavasla bolgesinde engel goruldukten sonra bu kadar sn yavas kal
    "OBST_GAP_S": 0.25,         # durma sayaci bundan kisa bosluklarda (10 Hz'de tek kayip tarama) sifirlanmaz

    # Engelden kacis / sollama (FR-23) ve bozuk yol / yol calismasinda serit degistirme (FR-24).
    # Tasarim ve degerler Esma'nin 25-26 Kasim calismasindan (esma/tam-duzeltme 7a1292d,
    # test_sollama_kapali_dongu.py); Esma karar dosyalarini main'e geri alinca buraya tasindi.
    # Kapaliyken arac engelin onunde durur, bozuk yolda yavaslar. Acikken:
    #   1) Onde AVOID_START_M'den yakin engel OBST_CONFIRM_S boyunca gorulur, yan serit bos, iki
    #      serit cizgisi ve kamera sagda 3. seridi goruyorsa (duz yol) sollama baslar.
    #   2) Karar dugumu hedefi AVOID_SIDE'a bir serit kaydirir (src/control/lane_offset.py, Esma).
    #   3) AVOID_PASS_M yol gidilince geri donulur, AVOID_RETURN_M sonra biter.
    #      Yol, verilen hiz x zaman ile sayilir (odometri dusuk hizda guvenilmez, 24 Kasim).
    #   Ilk AVOID_ABORT_M icinde yan serit dolarsa vazgecilir. Sollarken onde engel
    #   AVOID_STOP_M'den yakina gelirse durulur.
    "ENABLE_AVOID": False,
    "AVOID_SIDE": "sag",
    # Serit degistirme ve parkta gidilen yol bu hizla sayilir. 30 Kasim (Sevval, LiDAR ile):
    # arac 0,2 ve 0,3 komutunda da 0,86 m/s gidiyor; verilen hizla saymak yolu 3-4 kat az
    # gosteriyordu (park cebini kacirirdi). 0 yapilirsa verilen hiz kullanilir.
    "REAL_SPEED_MPS": 0.86,         # pistte yan serit SAGDA (23 Kasim)
    "AVOID_START_M": 1.6,
    "AVOID_PASS_M": 2.6,
    "AVOID_RETURN_M": 2.0,
    "AVOID_ABORT_M": 0.3,
    "AVOID_STOP_M": 0.60,
    "AVOID_NEED_LINES": 2,
    "AVOID_NEED_RIGHT_LANE": True,   # kamera sag seridi gormuyorsa gecme (26 Kasim: duvari engel sandi)
    # Bozuk yol (lane_node /autotrack/road_damage) ve yol calismasi levhasi: acikken sag
    # seride gecip DAMAGE_PASS_M sonra doner; kapaliyken (ya da sag serit doluysa) yavaslar.
    "ENABLE_DAMAGE_AVOID": False,
    "DAMAGE_PASS_M": 2.4,
    "DAMAGE_NEED_SIDE_FREE": True,
    "DAMAGE_SLOW_HOLD": 1.5,     # bozuk yol bir kez gorulunce bu kadar sn yavas kal (gidip gelmesin)

    # Tespitler (Meryem Betul). Goruntu 896x512 piksel (ZED).
    "MIN_SCORE": 0.70,           # bundan az eminse yok say
    "IMAGE_W": 896,
    # "Yakin" karari: kutunun yuksekligi (piksel) en az bu kadarsa.
    # TAHMINI degerler - arac gelince olculecek.
    "CLOSE_H_STOP_SIGN": 85,
    "CLOSE_H_LIGHT": 57,
    "CLOSE_H_PEDESTRIAN": 142,
    "CLOSE_H_CROSSING_SIGN": 71,
    "CLOSE_H_SPEED_SIGN": 71,
    # Yaya "seridin ortasinda" sayilir: kutu merkezi goruntunun orta yarisindaysa.
    "CENTER_ZONE_RATIO": 0.25,   # merkezden saga/sola goruntu genisliginin %25'i

    # Sureler (saniye)
    "STOP_SIGN_WAIT": 3.0,       # dur levhasinda bekleme
    "STOP_SIGN_IGNORE": 5.0,     # bekledikten sonra ayni levhayi en az bu kadar gormezden gel
    # 26 Kasim pist: arac levhanin onunde durunca levha goruntuden cikmiyordu; 8 sn sonra tekrar
    # durdu, dongu 2,5 dk surdu. Ayni levha ancak goruntuden bu kadar sn kaybolduktan sonra tekrar sayilir.
    "STOP_SIGN_REARM_S": 1.5,
    "LIGHT_TIMEOUT": 3.0,        # kirmizidan sonra hic isik gorulmezse devam
    "CROSSING_SLOW_HOLD": 2.0,   # yaya gecidi levhasi kaybolduktan sonra yavas kalma
    "SPEED_LIMIT_HOLD": 10.0,    # hiz siniri levhasindan sonra yavas gitme suresi
    "LANE_LOST_SLOW": 0.5,       # cizgi bu kadar gorunmezse yavasla
    "LANE_LOST_STOP": 1.5,       # cizgi bu kadar gorunmezse dur

    # FR-18: donus levhasi hatirlanir, ilk kavsakta o yone donulur.
    # Kavsak bilgisi (at_intersection) Sevval'den gelecek. Donus sabit direksiyonla
    # belli bir sure yapilir; sayilar aracta ayarlanacak.
    # Pistte kavsak yok (FR-18 iptal, 26 Kasim). Donus levhalari yok sayilir; kapaliyken
    # "bekleyen donus" turun sonuna kadar kalmaz (30 Kasim, Betul).
    "ENABLE_TURNS": False,
    "CLOSE_H_TURN_SIGN": 100,
    "SPEED_TURN": 0.25,
    "TURN_STEERING": 0.30,       # radyan; sola +, saga -
    "TURN_DURATION": 2.0,        # sn

    # FR-21 park (pist, 27 Kasim): park cebi seridin sonunda, sagda, ic olcu 40x70 cm; cebin
    # sonunda kutu var. Levha yakin gorulur, levha goruntuden cikinca (gecildi) PARK_AFTER_SIGN_M
    # gidilir, hedef PARK_SHIFT_M saga kaydirilir (lane_offset) ve yavasca ilerlenir. Ondeki kutu
    # PARK_STOP_M'den yakina gelince durulur: park tamam. Kutu hic gorulmezse PARK_MAX_M sonra durur.
    # Betul'un modelinde park levhasi sinifi henuz yok; sinif adi SIGN_PARKING (asagida).
    "CLOSE_H_PARK_SIGN": 45,
    "SPEED_PARK": 0.20,
    "PARK_AFTER_SIGN_M": 0.30,
    "PARK_SHIFT_M": 0.52,        # serit ortasindan cep ortasina (pistte olculecek)
    "PARK_STOP_M": 0.55,         # LiDAR'dan kutuya; 0,86 m/s'de onay + fren ~26 cm (30 Kasim)
    "PARK_MAX_M": 2.5,
    "PARK_SERT_DUR_M": 0.45,     # planli parkta S bitmeden de bundan yakin kutuda dur

    # FR-24: yol calismasi levhasi (koni yok, levha var; 26 Kasim ekip karari). ENABLE_DAMAGE_AVOID
    # aciksa bozuk yol gibi sag seride gecilir, kapaliysa ROAD_WORK_HOLD sn yavas gidilir.
    "CLOSE_H_ROAD_WORK_SIGN": 45,
    "ROAD_WORK_HOLD": 5.0,
}

# Meryem Betul'un sinif adlari (configs/classes.txt). Ada gore kontrol ediyoruz.
SIGN_STOP = "sign_stop"
SIGN_CROSSING = "sign_pedestrian_crossing"
SIGN_SPEED = "sign_speed_limit"     # eski modeller (stage3 ve oncesi)
# Stage4 modeli (Betul, PR #65) hiz levhasini ikiye ayirdi: 20 = yavasla, 30 = normal hiza don
SIGN_SPEED_20 = "sign_speed_20"
SIGN_SPEED_30 = "sign_speed_30"
SPEED_SIGNS = (SIGN_SPEED, SIGN_SPEED_20, SIGN_SPEED_30)
LIGHT_RED = "light_red"
LIGHT_YELLOW = "light_yellow"
LIGHT_GREEN = "light_green"
PEDESTRIAN = "pedestrian"
# Sonra eklenecek siniflar (adlar Betul'le kesinlesmedi; degisirse sadece burasi degisir):
SIGN_TURN_LEFT = "sign_turn_left"
SIGN_TURN_RIGHT = "sign_turn_right"
SIGN_PARKING = "sign_parking"
SIGN_ROAD_WORK = "sign_road_work"

# Modlar
DRIVE = "DRIVE"
SLOW_DOWN = "SLOW_DOWN"
STOP = "STOP"
AVOID_OBSTACLE = "AVOID_OBSTACLE"
MANUAL_OVERRIDE = "MANUAL_OVERRIDE"
TURN = "TURN"                    # FR-18: kavsakta donus
PARK = "PARK"                    # FR-21: park yerine giris
ROAD_WORK = "ROAD_WORK"          # FR-24 (Sevval): yol calismasi bolgesi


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
    at_intersection: bool = False          # kavsaga gelindi mi (Sevval, FR-18)
    road_damage: bool = False              # kamera kendi seridimizde bozuk yol goruyor mu (Esma, lane_node)
    right_lane: bool = False               # kamera sagda 3. seridi goruyor mu (Esma, lane_node)
    remote_stop: Optional[str] = None      # Driver Station durdurdu mu; doluysa sebep yazisi
    detections: List[Detection] = field(default_factory=list)
    # Planli parkta arac hala saga S ciziyor mu (decision_core). True iken kutu/PARK_MAX_M parki
    # bitirmez (yarim S'de durup capraz kalmasin); sadece PARK_SERT_DUR_M'den yakin kutu durdurur.
    park_kayiyor: bool = False


@dataclass
class Decision:
    state: str
    speed: Optional[float]
    reasons: List[str]
    steering_override: Optional[float] = None   # donuste sabit direksiyon; None = PID surer
    # Hedef seridi kaydirma komutu (bir kez): "start" (yan serite gec), "park" (cebe kay),
    # "back" (kendi seridine don), "cancel" (birak). decision_core lane_offset'e iletir.
    lane_cmd: Optional[str] = None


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
        self.obst_close_since = None     # engel ne zamandan beri durma mesafesinde
        self.obst_close_last = None      # durma mesafesinde en son ne zaman goruldu
        self.obst_gap = False            # son yakin okumadan sonra uzak okuma geldi mi
        self.obst_slow_last = None       # yavasla mesafesinde en son ne zaman goruldu
        self.lane_last_seen = None       # cizginin en son goruldugu an
        self.stop_sign_until = -1.0      # dur levhasinda bu ana kadar bekle
        self.stop_sign_ignore_until = -1.0
        self.light_stop = False          # kirmizi/sari yuzunden duruyor mu
        self.light_last_seen = -1.0
        self.crossing_until = -1.0
        self.speed_limit_until = -1.0
        self.pending_turn = None         # FR-18: "left" / "right" / None
        self.turn_dir = None
        self.turn_until = -1.0
        self.parked = False              # FR-21
        self.park_phase = None           # None | "levha" (levha goruldu) | "gec" (levhayi gecti) | "kay" (cebe giriyor)
        self.park_dist = 0.0
        self.park_sign_last = -1.0
        self.park_close_since = None
        self.road_work_until = -1.0
        self.road_work_trigger = -1.0    # yol calismasi levhasi bu ana kadar "yeni goruldu"
        self.damage_until = -1.0         # bozuk yol yavaslamasi bu ana kadar
        self.stop_sign_armed = True      # dur levhasi tekrar sayilabilir mi
        self.stop_sign_last_seen = -1.0
        # Sollama / serit degistirme (FR-23/24, Esma'nin tasarimi)
        self.avoid_phase = None          # None | "gecis" | "donus"
        self.avoid_mode = None           # "engel" | "bozuk" | "yol_calismasi"
        self.avoid_dist = 0.0
        self.avoid_close_since = None
        self._last_t = None
        self._last_speed = 0.0
        self._lane_cmd = None
        # Her tespit icin "neden tepki verdim / vermedim" (Driver Station'da gosterilir, 24 Kasim)
        self.det_notes: List[dict] = []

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
        # Durmak icin engel OBST_CONFIRM_S boyunca ust uste yakin kalmali. 16 Kasim: LiDAR'in
        # 0,1-0,3 sn'lik hayalet okumalari araci ~150 kez durdurdu. Beklerken arac yavaslar.
        if d < p["OBST_STOP_ENTER"]:
            # Arada uzak okuma geldiyse ve bosluk OBST_GAP_S'den uzunsa sayac bastan baslar.
            # Kisa bosluk (tek kayip tarama) sayaci sifirlamaz.
            if (self.obst_close_since is None
                    or (self.obst_gap and inp.t - self.obst_close_last > p["OBST_GAP_S"])):
                self.obst_close_since = inp.t
            self.obst_close_last = inp.t
            self.obst_gap = False
            # d <= 0: engel bilgisi hic gelmiyor (decision_core 0.0 koyar) -> beklemeden dur
            stop_now = d <= 0.0 or inp.t - self.obst_close_since >= p["OBST_CONFIRM_S"]
        else:
            self.obst_gap = True
            if self.obst_close_last is None or inp.t - self.obst_close_last > p["OBST_GAP_S"]:
                self.obst_close_since = None
            stop_now = False
        if d < p["OBST_SLOW_ENTER"]:
            self.obst_slow_last = inp.t
        # Engel kisa sure once yavasla bolgesinde goruldu mu (arada "bos" gelse de)
        recent = (self.obst_slow_last is not None
                  and inp.t - self.obst_slow_last < p["OBST_SLOW_HOLD_S"])
        if lvl == "stop":
            if d > p["OBST_STOP_EXIT"]:
                lvl = "clear" if (d > p["OBST_SLOW_EXIT"] and not recent) else "slow"
        elif lvl == "slow":
            if stop_now:
                lvl = "stop"
            elif d > p["OBST_SLOW_EXIT"] and not recent:
                lvl = "clear"
        else:
            if stop_now:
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
        # Dur levhasi: STOP_SIGN_REARM_S boyunca yakin gorulmediyse yeni levha sayilir
        if not self.stop_sign_armed and t - self.stop_sign_last_seen >= p["STOP_SIGN_REARM_S"]:
            self.stop_sign_armed = True
        for d in self._confident(inp.detections):
            if d.cls == SIGN_STOP:
                if (self._close(d, "CLOSE_H_STOP_SIGN") and self.stop_sign_armed
                        and t >= self.stop_sign_ignore_until):
                    self.stop_sign_until = t + p["STOP_SIGN_WAIT"]
                    self.stop_sign_ignore_until = (
                        t + p["STOP_SIGN_WAIT"] + p["STOP_SIGN_IGNORE"])
                    self.stop_sign_armed = False
                # 2 Aralik: sadece yakinken say. Arac geri tasininca levha uzakta gorunur
                # kalsa da STOP_SIGN_REARM_S sonra yeniden durur (elle kapatmak gerekmez).
                if self._close(d, "CLOSE_H_STOP_SIGN"):
                    self.stop_sign_last_seen = t
            elif d.cls in (LIGHT_RED, LIGHT_YELLOW) and self._close(d, "CLOSE_H_LIGHT"):
                self.light_stop = True
                self.light_last_seen = t
            elif d.cls == LIGHT_GREEN:
                self.light_stop = False
            elif d.cls == SIGN_CROSSING and self._close(d, "CLOSE_H_CROSSING_SIGN"):
                self.crossing_until = t + p["CROSSING_SLOW_HOLD"]
            elif d.cls in SPEED_SIGNS and self._close(d, "CLOSE_H_SPEED_SIGN"):
                if d.cls == SIGN_SPEED_30:
                    self.speed_limit_until = -1.0      # 30: sinir kalkti, normal hiz
                else:
                    self.speed_limit_until = t + p["SPEED_LIMIT_HOLD"]
            elif (d.cls in (SIGN_TURN_LEFT, SIGN_TURN_RIGHT) and p["ENABLE_TURNS"]
                  and self._close(d, "CLOSE_H_TURN_SIGN")):
                if self.turn_until <= t:                      # donerken yeni levha alma
                    self.pending_turn = "left" if d.cls == SIGN_TURN_LEFT else "right"
            elif d.cls == SIGN_PARKING and self._close(d, "CLOSE_H_PARK_SIGN"):
                if self.park_phase is None and not self.parked:
                    self.park_phase, self.park_dist = "levha", 0.0
                if self.park_phase == "levha":
                    self.park_sign_last = t
            elif d.cls == SIGN_ROAD_WORK and self._close(d, "CLOSE_H_ROAD_WORK_SIGN"):
                if t >= self.road_work_until:
                    self.road_work_trigger = t + 1.0
                self.road_work_until = t + p["ROAD_WORK_HOLD"]
            elif d.cls == PEDESTRIAN:
                if self._in_center(d) and self._close(d, "CLOSE_H_PEDESTRIAN"):
                    pedestrian.append("stop")
                else:
                    pedestrian.append("slow")

        if self.light_stop and t - self.light_last_seen > p["LIGHT_TIMEOUT"]:
            self.light_stop = False
        self.det_notes = [self._explain(d, t) for d in inp.detections]
        return pedestrian

    # Hangi sinif hangi "yakin" esigine bakiyor (None = esik yok)
    _CLOSE_KEY = {
        SIGN_STOP: "CLOSE_H_STOP_SIGN", LIGHT_RED: "CLOSE_H_LIGHT", LIGHT_YELLOW: "CLOSE_H_LIGHT",
        LIGHT_GREEN: None, SIGN_CROSSING: "CLOSE_H_CROSSING_SIGN", SIGN_SPEED: "CLOSE_H_SPEED_SIGN",
        SIGN_SPEED_20: "CLOSE_H_SPEED_SIGN", SIGN_SPEED_30: "CLOSE_H_SPEED_SIGN",
        SIGN_TURN_LEFT: "CLOSE_H_TURN_SIGN", SIGN_TURN_RIGHT: "CLOSE_H_TURN_SIGN",
        SIGN_PARKING: "CLOSE_H_PARK_SIGN", SIGN_ROAD_WORK: "CLOSE_H_ROAD_WORK_SIGN",
        PEDESTRIAN: "CLOSE_H_PEDESTRIAN",
    }

    def _explain(self, d: Detection, t: float) -> dict:
        """Bir tespite karar motorunun ne yaptigini acik dille yazar.
        status: react (tepki verdi) | far (uzak) | low (guven dusuk) | ignored (bilerek yok sayildi)
                | unknown (karar motoru bu sinifi kullanmiyor)"""
        p = self.p
        key = self._CLOSE_KEY.get(d.cls, "-")
        need = p[key] if key not in (None, "-") else None
        n = {"cls": d.cls, "score": round(d.score, 2), "h": round(d.h), "cx": round(d.cx),
             "need_h": need}

        def out(status, text):
            n.update(status=status, text=text)
            return n

        if key == "-":
            return out("unknown", "karar motoru bu sinifi kullanmiyor")
        if d.score < p["MIN_SCORE"]:
            return out("low", "guven dusuk (%%%d < %%%d), yok sayildi"
                       % (round(d.score * 100), round(p["MIN_SCORE"] * 100)))
        if d.cls == PEDESTRIAN:
            if self._in_center(d) and d.h >= need:
                return out("react", "yaya onde ve yakin: DUR")
            why = "ortada degil" if not self._in_center(d) else "uzak %d/%d px" % (d.h, need)
            return out("react", "yaya: yavasla (durmak icin %s)" % why)
        if need is not None and d.h < need:
            return out("far", "uzak (%d/%d px), henuz tepki yok" % (d.h, need))
        if d.cls == SIGN_STOP:
            if t < self.stop_sign_until:
                return out("react", "DUR levhasi: %.1f sn bekleniyor" % (self.stop_sign_until - t))
            return out("ignored", "az once durdu; levha gorunmez olunca tekrar sayilir")
        if d.cls in (LIGHT_RED, LIGHT_YELLOW):
            return out("react", "kirmizi/sari isik: DUR")
        if d.cls == LIGHT_GREEN:
            return out("react", "yesil isik: devam")
        if d.cls == SIGN_CROSSING:
            return out("react", "yaya gecidi: yavasla")
        if d.cls == SIGN_SPEED_30:
            return out("react", "hiz siniri 30: normal hiz")
        if d.cls in (SIGN_SPEED, SIGN_SPEED_20):
            return out("react", "hiz siniri 20: yavasla")
        if d.cls in (SIGN_TURN_LEFT, SIGN_TURN_RIGHT):
            if not self.p["ENABLE_TURNS"]:
                return out("ignored", "pistte kavsak yok, donus levhasi yok sayildi")
            if self.turn_until > t:
                return out("ignored", "donus suruyor, yeni levha alinmaz")
            return out("react", "donus hatirlandi, kavsakta donulecek")
        if d.cls == SIGN_PARKING:
            if self.parked:
                return out("ignored", "zaten park edildi")
            return out("react", "park levhasi: gecince cebe girilecek")
        if d.cls == SIGN_ROAD_WORK:
            if self.p["ENABLE_DAMAGE_AVOID"]:
                return out("react", "yol calismasi: sag seride gecilecek")
            return out("react", "yol calismasi: yavasla")
        return out("react", "tepki verildi")

    # ---- ana karar ----------------------------------------------------------
    def update(self, inp: Inputs) -> Decision:
        k = self._update(inp)
        self._last_t = inp.t
        self._last_speed = k.speed or 0.0
        return k

    def _travelled(self, t: float) -> float:
        """Son adimdan beri gidilen yol (m). Arac gidiyorsa REAL_SPEED_MPS x gecen zaman
        (30 Kasim: 0,2 ve 0,3 komutunda gercek hiz 0,86 m/s); 0 ise verilen hiz kullanilir."""
        if self._last_t is None or t <= self._last_t or not self._last_speed:
            return 0.0
        v = self.p.get("REAL_SPEED_MPS") or self._last_speed
        return v * (t - self._last_t)

    def _update(self, inp: Inputs) -> Decision:
        p = self.p
        t = inp.t

        # Hafizayi her durumda guncelle (manuelde bile levhalari takip et).
        self._update_obstacle(inp)
        lane_lost_for = self._update_lane(inp)
        pedestrian = self._update_detections(inp)
        if inp.road_damage:
            self.damage_until = t + p["DAMAGE_SLOW_HOLD"]

        # 1) Manuel her seyi ezer.
        if inp.manual:
            self.started = False   # LB birakilinca tekrar "basla" beklenir
            self._avoid_cancel()
            self._park_cancel()
            return self._set(MANUAL_OVERRIDE, None, ["joystick LB basili"])

        # 2) Driver Station (laptop) durdurduysa: dur ve yeniden "basla" bekle.
        if inp.remote_stop:
            self.started = False
            self._avoid_cancel()
            if not self.parked:
                self._park_cancel()
            return self._set(STOP, 0.0, [inp.remote_stop])

        # 3) Basla komutu.
        if inp.start_pressed:
            self.started = True
            if self.parked:
                self.parked = False
                self._park_cancel()
                self._lane_cmd = "cancel"        # cepten cikarken hedef kendi seridine doner
        if not self.started:
            self._avoid_cancel()
            return self._set(STOP, 0.0, ["basla komutu bekleniyor"])

        # FR-21 park
        park = self._park_update(inp)
        if self.parked:
            return self._set(STOP, 0.0, ["park tamamlandi"])

        # Durma sebepleri
        stop_reasons = []
        avoid = False if park else self._avoid_update(inp, lane_lost_for)
        if avoid:
            if (self.avoid_close_since is not None
                    and t - self.avoid_close_since >= p["OBST_CONFIRM_S"]):
                stop_reasons.append("sollarken engel cok yakin")
        elif park == "kay":
            pass                         # cepte ondeki kutu park sonu; _park_update bakar
        elif self.obstacle_level == "stop":
            stop_reasons.append("engel cok yakin")
        if self.light_stop:
            stop_reasons.append("kirmizi/sari isik")
        if t < self.stop_sign_until:
            stop_reasons.append("dur levhasi")
        if "stop" in pedestrian:
            stop_reasons.append("seritte yaya")
        if lane_lost_for >= p["LANE_LOST_STOP"] and park != "kay":
            stop_reasons.append("serit kayip (%.1f sn)" % lane_lost_for)
        if stop_reasons:
            return self._set(STOP, 0.0, stop_reasons)

        # FR-18: kavsakta bekleyen donusu baslat / surdur
        if inp.at_intersection and self.pending_turn and self.turn_until <= t:
            self.turn_dir = self.pending_turn
            self.pending_turn = None
            self.turn_until = t + p["TURN_DURATION"]
        if t < self.turn_until:
            sign = 1.0 if self.turn_dir == "left" else -1.0
            return self._set(TURN, p["SPEED_TURN"],
                             ["kavsakta donus: %s" % ("sol" if self.turn_dir == "left" else "sag")],
                             steering=sign * p["TURN_STEERING"])

        # FR-21: park cebine yavasca gir
        if park == "kay":
            return self._set(PARK, p["SPEED_PARK"],
                             ["park: cebe giriliyor", "%.1f m" % self.park_dist])

        # Serit degistirme (sollama / bozuk yol / yol calismasi)
        if avoid:
            ne = {"bozuk": "bozuk yol", "yol_calismasi": "yol calismasi"}.get(self.avoid_mode, "sollama")
            why = ("%s: yan seride geciliyor" % ne if self.avoid_phase == "gecis"
                   else "%s: kendi seridine donuluyor" % ne)
            return self._set(AVOID_OBSTACLE, p["SPEED_AVOID"], [why, "%.1f m" % self.avoid_dist])

        # Yavaslama sebepleri
        slow_reasons = []
        if self.obstacle_level == "slow":
            slow_reasons.append("engel yaklasiyor")
        if "slow" in pedestrian:
            slow_reasons.append("yaya var")
        if t < self.crossing_until:
            slow_reasons.append("yaya gecidi levhasi")
        if t < self.speed_limit_until:
            slow_reasons.append("hiz siniri 20")
        if lane_lost_for >= p["LANE_LOST_SLOW"]:
            slow_reasons.append("serit kayip (%.1f sn)" % lane_lost_for)
        if t < self.damage_until:
            slow_reasons.append("bozuk yol")
        if park == "levha" or park == "gec":
            slow_reasons.append("park levhasi")
        if slow_reasons:
            return self._set(SLOW_DOWN, p["SPEED_SLOW"], slow_reasons + self._pending_note())

        # FR-24: yol calismasi bolgesi (serit degistirme kapaliysa ya da yapilamadiysa)
        if t < self.road_work_until:
            return self._set(ROAD_WORK, p["SPEED_SLOW"], ["yol calismasi"] + self._pending_note())

        # Engel yok: normal surus
        return self._set(DRIVE, p["SPEED_DRIVE"], ["yol acik"] + self._pending_note())

    # ---- park (FR-21) ----------------------------------------------------------
    def _park_cancel(self) -> None:
        if self.park_phase == "kay":
            self._lane_cmd = "cancel"
        self.park_phase = None
        self.park_dist = 0.0
        self.park_close_since = None

    def _park_update(self, inp: Inputs) -> Optional[str]:
        """Park evresini ilerletir; evreyi dondurur (None = park yok)."""
        p, t = self.p, inp.t
        if self.park_phase is None or self.parked:
            return None
        step = self._travelled(t)
        if self.park_phase == "levha":
            # Levha goruntuden cikti: arac levhanin yanina geldi
            if t - self.park_sign_last > 0.5:
                self.park_phase, self.park_dist = "gec", 0.0
            return self.park_phase
        self.park_dist += step
        if self.park_phase == "gec":
            if self.park_dist >= p["PARK_AFTER_SIGN_M"]:
                self.park_phase, self.park_dist = "kay", 0.0
                self._lane_cmd = "park"
            return self.park_phase
        # "kay": cebe giriliyor. Ondeki kutu PARK_STOP_M'den yakin (0,2 sn) ya da yol bitti: park tamam
        d = inp.obstacle_m if (inp.obstacle_m is not None and inp.obstacle_valid) else None
        if d is not None and d < p["PARK_STOP_M"]:
            if self.park_close_since is None:
                self.park_close_since = t
        else:
            self.park_close_since = None
        if inp.park_kayiyor:
            # 3 Aralik: 2 Aralik kayitlarinda kutu parkin 1,5-2,0 m'sinde gorulmus; planli S 2,2 m
            # surer. S bitmeden durursa arac capraz kalir: sadece cok yakin kutu durdurur.
            if d is not None and d < p["PARK_SERT_DUR_M"]:
                self.parked = True
                self.park_phase = None
            return self.park_phase if not self.parked else None
        if ((self.park_close_since is not None and t - self.park_close_since >= p["OBST_CONFIRM_S"])
                or (d is not None and d <= 0.0) or self.park_dist >= p["PARK_MAX_M"]):
            self.parked = True
            self.park_phase = None
        return self.park_phase if not self.parked else None

    # ---- serit degistirme (FR-23 / FR-24, Esma'nin tasarimi) ---------------------
    def _avoid_cancel(self) -> None:
        if self.avoid_phase is not None:
            self._lane_cmd = "cancel"
        self.avoid_phase = None
        self.avoid_dist = 0.0
        self.avoid_close_since = None

    def _avoid_update(self, inp: Inputs, lane_lost_for: float) -> bool:
        """Serit degistirme evresini ilerletir. Suruyorsa True."""
        p, t = self.p, inp.t
        d = inp.obstacle_m if (inp.obstacle_m is not None and inp.obstacle_valid) else None
        right_ok = inp.right_lane or not p["AVOID_NEED_RIGHT_LANE"]
        lines_ok = (inp.line_count or 0) >= p["AVOID_NEED_LINES"] and lane_lost_for == 0.0

        if self.avoid_phase is None:
            # Bozuk yol (kamera) ya da yol calismasi levhasi: sag seride gec
            wants = "bozuk" if inp.road_damage else ("yol_calismasi" if t < self.road_work_trigger else None)
            if (p["ENABLE_DAMAGE_AVOID"] and wants and right_ok and lines_ok
                    and (inp.side_lane_free or not p["DAMAGE_NEED_SIDE_FREE"])):
                self.avoid_phase, self.avoid_dist, self.avoid_mode = "gecis", 0.0, wants
                self.avoid_close_since = None
                self._lane_cmd = "start"
                return True
            # Engel: sollama
            if not p["ENABLE_AVOID"] or d is None or d <= 0.0 or d >= p["AVOID_START_M"]:
                self.avoid_close_since = None
                return False
            if self.avoid_close_since is None:
                self.avoid_close_since = t
            if not (t - self.avoid_close_since >= p["OBST_CONFIRM_S"] and inp.side_lane_free
                    and right_ok and lines_ok):
                return False
            self.avoid_phase, self.avoid_dist, self.avoid_mode = "gecis", 0.0, "engel"
            self.avoid_close_since = None
            self._lane_cmd = "start"
            return True

        # suruyor: gidilen yolu say
        self.avoid_dist += self._travelled(t)
        if self.avoid_phase == "gecis":
            if (self.avoid_mode == "engel" and self.avoid_dist < p["AVOID_ABORT_M"]
                    and not inp.side_lane_free):
                self._avoid_cancel()
                return False
            gec = p["AVOID_PASS_M"] if self.avoid_mode == "engel" else p["DAMAGE_PASS_M"]
            if self.avoid_dist >= gec:
                self.avoid_phase, self.avoid_dist = "donus", 0.0
                self._lane_cmd = "back"
        elif self.avoid_phase == "donus" and self.avoid_dist >= p["AVOID_RETURN_M"]:
            self.avoid_phase, self.avoid_dist = None, 0.0
            return False
        # serit degistirirken bile onde cok yakin engel: dur (cagiran taraf 0,2 sn onaylar)
        if d is not None and d < p["AVOID_STOP_M"]:
            if self.avoid_close_since is None:
                self.avoid_close_since = t
        else:
            self.avoid_close_since = None
        return True

    def _pending_note(self) -> List[str]:
        if self.pending_turn:
            return ["bekleyen donus: %s" % ("sol" if self.pending_turn == "left" else "sag")]
        return []

    def _set(self, state: str, speed: Optional[float], reasons: List[str],
             steering: Optional[float] = None) -> Decision:
        self.state = state
        cmd, self._lane_cmd = self._lane_cmd, None
        return Decision(state, speed, reasons, steering, cmd)
