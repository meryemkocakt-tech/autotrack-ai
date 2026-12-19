"""
AutoTrack AI - Karar dugumunun beyni (WP4 + WP7)
Sorumlu: Meryem Nur Kocak

Bu dosya ROS gerektirmez. Kanallardan gelen son bilgileri saklar, belli araliklarla
durum makinesine (state_machine.py) ve Esma'nin PID'ine sorar, sonunda tek bir
surus komutu cikarir: mod, hiz, direksiyon.

ROS'la konusan kisim decision_node.py'dedir; o dosya sadece mesajlari acip buraya
verir ve buradan cikan komutu /drive_raw'a yazar. Boylece butun mantik ROS
olmadan test edilebilir (test_decision_core.py).

Driver Station (laptop uygulamasi, src/bridge/ds_bridge_node.py) /autotrack/ds_control
kanalindan tek bir sayi gonderir:
      0 = uygulama bagli degil   -> sadece joystick kurallari gecerli (eskisi gibi)
      1 = bagli, Disable         -> arac durur, joystick Start'i da calistiramaz
      2 = bagli, Enable          -> Enable'a basildigi an "basla" sayilir
      3 = bagli, Teleop modu     -> otonom durur, arac joystick (LB) ile surulur
  Uygulama Enable'dayken baglanti koparsa (0'a duserse ya da mesaj kesilirse) arac durur.

Guvenlik kurallari:
  - Bir sensorden belli bir sure bilgi gelmezse "bilgi yok" sayilir:
      serit bilgisi yoksa   -> serit kayip sayilir (yavasla, sonra dur)
      engel bilgisi yoksa   -> engel cok yakin sayilir (dur)
      tespit bilgisi yoksa  -> tespit yok sayilir
  - Bozuk sayi (NaN/inf) gelirse o mesaj yok sayilir.
  - Arac duruyorsa direksiyon 0 ve PID sifirlanir.
  - Manuel modda /drive_raw'a hic komut yazilmaz; joystick oncelik secicide zaten onde.
"""

import dataclasses
import math
import os
import sys
from dataclasses import dataclass
from typing import List, Optional

from state_machine import (DecisionFSM, Inputs, Detection, MANUAL_OVERRIDE,
                           DRIVE, SLOW_DOWN, AVOID_OBSTACLE, PARK)
from bozuk_yol_gecisi import BozukYolGecisi

# Esma'nin serit kaydirma modulu (src/control/lane_offset.py): sollama, bozuk yol ve parkta
# PID'in hedefini yana kaydirir. Dosya yoksa kaydirma yapilmaz, gerisi calisir.
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "control"))
try:
    from lane_offset import LaneOffset   # noqa: E402
except ImportError:                      # pragma: no cover
    LaneOffset = None


CORE_PARAMS = {
    "LANE_TIMEOUT": 0.5,        # sn: serit mesaji bu kadar gelmezse kayip say
    "OBSTACLE_TIMEOUT": 0.5,    # sn: engel mesaji bu kadar gelmezse dur
    "DETECTION_TIMEOUT": 0.5,   # sn: tespit mesaji bu kadar gelmezse bos say
    "INTERSECTION_TIMEOUT": 0.5,  # sn: kavsak bilgisi bu kadar eskiyse "kavsak yok" say
    # Sevval'in engel dugumu henuz yok. Arac gelip engel dugumu olmadan
    # denemek gerekirse bu False yapilir (o zaman engel bilgisi yokken durmaz).
    "REQUIRE_OBSTACLE": True,
    # Esma: aci hatasinin PID hatasina katkisi (metre / radyan).
    # PID'e giden hata = yanal_sapma + HEADING_GAIN x aci_hatasi
    # 0 = eskisi gibi sadece yanal sapma. Viraji erken gormek icin 0.1-0.3 denenir.
    # Isaret (Sevval): aci (+) = serit ileride SAGA donuyor -> saga donmeli,
    # yanal (+) = serit ortasi aracin SAGINDA -> saga donmeli. Ikisi ayni yonde toplanir.
    "HEADING_GAIN": 0.0,
    # 1 Aralik: keskin virajda aci agirligi (0 = kapali). Ayrinti _pid_error'da.
    "VIRAJ_GAIN": 0.0,
    "VIRAJ_ACI_BAS": 0.25,
    "VIRAJ_ACI_TAM": 0.40,
    "VIRAJ_SUZGEC": 0.25,
    # 2 Aralik pist: parkta arac cebe kaydiktan sonra burnu 0,2-0,6 rad saga bakiyor,
    # HEADING_GAIN (0,15) duzeltmeye yetmiyor, kutunun onunde capraz duruyor.
    # Kayma bitince aci agirligi bu olur (0 = kapali, HEADING_GAIN gecerli).
    "PARK_HEADING_GAIN": 0.0,
    # 3 Aralik pist: park dengesizdi. Cebe girerken cizgiler kayboluyor, direksiyon 0'a dusuyor
    # ve arac ilk kirdigi aciyla capraz gidiyordu (her turda baska yerde). PARK_PLANLI True ise
    # park, bozuk yol gecisindeki gibi planli yolla yapilir (Sevval'in BozukYolGecisi sinifi,
    # dosyasi degistirilmeden ayri bir kopya): PARK_SHIFT_M saga S cizerek kay, aci tahminiyle
    # burnu duzelt, cepte duz git. Cizgiye ihtiyac yok. False = eski yontem (lane_offset).
    "PARK_PLANLI": False,
    "PARK_GECIS_M": 2.2,         # saga kayma bu kadar yolda biter (bozuk yol gecisiyle ayni)
    # Bozuk yol gecisi (ve planli park) bittikten sonra viraj eki bu kadar sn kapali kalir.
    # Sollama/lane_offset icin 1,5 sn sabit (kisalinca arac karsi seride tasiyor, sim testi).
    # 3 Aralik pist: gecis biter bitmez ilk viraj basliyor; 1,5 sn kapaliyken virajda aci
    # 0,5 rad iken direksiyon 0,1 kaliyor, arac viraj disina cikiyordu.
    "VIRAJ_KAPALI_BOZUK_S": 1.5,
    # Driver Station mesaji bu kadar sn gelmezse "uygulama bagli degil" sayilir.
    "DS_TIMEOUT": 0.5,
    # NFR-05: Driver Station baglantisi koparsa arac durmasin, RB basili oldugu surece
    # otonom devam etsin (joystick Jetson'a bagli; RB birakilinca durur). yaml: driver_station.kopunca_devam
    "DS_KOPUNCA_DEVAM": False,
    # Arac gercekten hareket etmiyorsa (odometri bu hizin altinda) PID integrali biriktirmez.
    # 19 Kasim: RB birakilinca karar DRIVE'da kaldi, integral direksiyonu 0.13'ten 0.31'e tasidi.
    "MOVING_MIN_SPEED": 0.05,
    # Odometri bu kadar sn gelmezse "bilinmiyor" sayilir: integral eskisi gibi calisir
    # (Esma'nin i_max siniri yine korur).
    "ODOM_TIMEOUT": 0.5,
    # Odometriden bagimsiz yedek (23 Kasim: odom hiz hep 0,864 gosterdi, durdugunu anlamadi).
    # Motor bu hizin altindaki komutla donmuyor (23 Kasim pist: 0,15 yurumedi, 0,20 yurudu).
    # Karar bundan dusuk hiz veriyorsa arac duruyordur: integral biriktirmez.
    "MOTOR_MIN_SPEED": 0.20,
    # 24 Kasim (Esma, bag analizi): VESC dusuk devirde hizi olcemiyor. Komut 0,20-0,30 iken
    # /odom hep 0,864, 0,15'te hep 0. "Gidiyor mu" karari odometriye birakilmaz; odometri
    # sadece telemetride bilgi olarak kalir. VESC duzelince True yapilabilir.
    "USE_ODOM": False,
    # Engel kilidi (26 Kasim pist: kutuya ve insana carpti). Engel kodu LiDAR'a 20 cm'den yakin
    # noktalari aracin govdesi sayip atiyor; LiDAR-tampon 13 cm. Tampona yaklasan engel bir anda
    # "yok" (10 m) oluyor ve arac 0,30 ile devam ediyordu (bugun 108 kez). Engel CLOSE_LATCH_M'den
    # yakinken bir sonraki olcumde LATCH_FAR_M'den uzak gorunurse buna inanilmaz: arac durur ve
    # Driver Station'dan yeniden Enable (ya da joystick Start) bekler. Uzaklasan engel arada
    # 0,4-0,9 m gibi ara degerlerden gectigi icin kilidi tetiklemez.
    # 29 Kasim: 26 Kasim kayitlarinin hepsinde 0,6 m'nin altindan 1 m'nin ustune 146 sicrama var;
    # arac engel icin durmus/yavaslamisken 76 kez bu yuzden tekrar gitmis. Esik 0,35 -> 0,6.
    "ENABLE_CLOSE_LATCH": True,
    "CLOSE_LATCH_M": 0.60,
    "LATCH_FAR_M": 1.0,
}

# Driver Station kanalindaki sayilar (src/bridge/ds_bridge_core.py ile ayni)
DS_NONE, DS_DISABLED, DS_ENABLED, DS_TELEOP = 0, 1, 2, 3


@dataclass
class Command:
    state: str
    speed: Optional[float]      # m/s
    steering: float             # radyan, eksi = saga
    publish: bool               # /drive_raw'a yazilsin mi (manuelde hayir)
    reasons: List[str]


def _ok(x) -> bool:
    return x is not None and isinstance(x, (int, float)) and math.isfinite(x)


class DecisionCore:
    def __init__(self, pid, fsm: Optional[DecisionFSM] = None, params: Optional[dict] = None,
                 lane_offset: Optional[dict] = None,
                 bozuk_yol: Optional[BozukYolGecisi] = None):
        """
        pid: Esma'nin PIDController'i (compute(error, cizgi_sayisi, current_time) ve reset()).
        lane_offset: yaml'daki lane_offset: bolumu (width, duration, jump_tol, enabled).
        bozuk_yol: Sevval'in bozuk yol gecisi (verilmezse kapali olani kullanilir).
        """
        self.pid = pid
        self.offset = LaneOffset(**(lane_offset or {})) if LaneOffset else None
        self.offset_width = self.offset.p["width"] if self.offset else None
        self.fsm = fsm or DecisionFSM()
        self.bozuk_yol = bozuk_yol or BozukYolGecisi()
        self.park_plan = None       # PARK_PLANLI: parkta planli yol (BozukYolGecisi kopyasi)
        self.poz = None             # son ZED konumu (t, x, y, yaw); planli park baslarken verilir
        self.p = dict(CORE_PARAMS)
        if params:
            self.p.update(params)

        # Son gelen bilgiler ve geldikleri an
        self.manual = False
        self.start_pressed = False
        self.lane = None            # (t, lateral_error_m, heading_error_rad, line_count)
        self.obstacle = None        # (t, front_distance_m, valid, side_lane_free)
        self.detections = None      # (t, [Detection, ...])
        self.intersection = None    # (t, bool)  FR-18, Sevval
        self.road_damage = None     # (t, bool)  kendi seridimizde bozuk yol (Esma, lane_node)
        self.right_lane = None      # (t, bool)  sagda 3. serit goruluyor mu (Esma, lane_node)
        self.ds = None              # (t, deger)  Driver Station, yukaridaki 0-3
        self.ds_prev = DS_NONE      # bir onceki adimdaki Driver Station degeri
        self.odom = None            # (t, olculen hiz m/s)
        self.rb_held = None         # RB (otonom izni) basili mi; joystick'ten hic bilgi yoksa None
        self.obst_latch = None      # (t, son yakin mesafe): yakindaki engel bir anda kayboldu

    # ---- kanallardan gelen bilgiler -----------------------------------------
    def on_joy(self, t: float, lb_pressed: bool, start_pressed: bool,
               rb_pressed: Optional[bool] = None) -> None:
        self.manual = bool(lb_pressed)
        if rb_pressed is not None:
            self.rb_held = bool(rb_pressed)
        if start_pressed:
            self.start_pressed = True   # bir sonraki adimda kullanilir

    def on_lane(self, t: float, lateral_error_m: float, heading_error_rad: float,
                line_count: int) -> None:
        if not _ok(lateral_error_m) or not _ok(line_count):
            return
        self.lane = (t, float(lateral_error_m), heading_error_rad, int(line_count))
        self.bozuk_yol.on_lane(t, lateral_error_m, line_count, heading_error_rad)

    def on_obstacle(self, t: float, front_distance_m: float, valid: bool,
                    side_lane_free: bool) -> None:
        if not _ok(front_distance_m):
            valid = False
            front_distance_m = None
        prev = self.obstacle
        shifting = self.offset is not None and self.offset.active   # serit degistirirken engel yana kayar
        if (self.p.get("ENABLE_CLOSE_LATCH", True) and self.obst_latch is None and not shifting
                and prev is not None and prev[2] and prev[1] is not None
                and 0.0 < prev[1] < self.p["CLOSE_LATCH_M"]
                and valid and front_distance_m is not None
                and front_distance_m >= self.p["LATCH_FAR_M"]):
            self.obst_latch = (t, prev[1])
        self.obstacle = (t, front_distance_m, bool(valid), bool(side_lane_free))

    def on_detections(self, t: float, detections: List[Detection]) -> None:
        clean = [d for d in detections
                 if _ok(d.score) and _ok(d.cx) and _ok(d.h)]
        self.detections = (t, clean)
        self.bozuk_yol.on_detections(t, clean)

    def on_intersection(self, t: float, at_intersection: bool) -> None:
        self.intersection = (t, bool(at_intersection))

    def on_road_damage(self, t: float, seen: bool) -> None:
        self.road_damage = (t, bool(seen))
        self.bozuk_yol.on_road_damage(t, seen)       # Sevval'in gecisi de kullanir

    def on_right_lane(self, t: float, seen: bool) -> None:
        self.right_lane = (t, bool(seen))
        self.bozuk_yol.on_right_lane(t, seen)

    def on_odom(self, t: float, speed_mps: float) -> None:
        if _ok(speed_mps):
            self.odom = (t, float(speed_mps))
        self.bozuk_yol.on_odom(t, speed_mps)
        if self.park_plan is not None:
            self.park_plan.on_odom(t, speed_mps)

    def on_pose(self, t: float, x: float, y: float, yaw: float) -> None:
        """ZED gorsel odometri konumu (bozuk yol gecisi olcum icin kullanir, 3 Aralik)."""
        self.bozuk_yol.on_pose(t, x, y, yaw)
        self.poz = (t, x, y, yaw)
        if self.park_plan is not None:
            self.park_plan.on_pose(t, x, y, yaw)      # planli park da ZED ile olcer

    def _moving(self, t: float) -> bool:
        """PID integrali biriksin mi: arac hareket ediyorsa ya da hizi bilinmiyorsa evet."""
        if self.odom is None or t - self.odom[0] > self.p["ODOM_TIMEOUT"]:
            return True
        return abs(self.odom[1]) >= self.p["MOVING_MIN_SPEED"]

    def _integrate_ok(self, t: float, speed: float) -> bool:
        """Integral ancak arac gercekten gidebiliyorsa birikir. Uc kontrol, hepsi gecmeli:
        1) verilen hiz motoru dondurecek kadar mi (odometriye bakmaz),
        2) RB basili mi (birakilinca oncelik secici otonom komutu araca iletmez),
        3) odometri aracin durdugunu soylemiyor mu."""
        if speed < self.p["MOTOR_MIN_SPEED"]:
            return False
        if self.rb_held is False:
            return False
        return self._moving(t) if self.p["USE_ODOM"] else True

    def on_ds(self, t: float, value: int) -> None:
        if value in (DS_NONE, DS_DISABLED, DS_ENABLED, DS_TELEOP):
            self.ds = (t, int(value))

    def _ds_step(self, t: float):
        """Driver Station'dan bu adimda gelen komut: (basla_mi, durdurma_sebebi)."""
        now = DS_NONE
        if self.ds is not None and t - self.ds[0] <= self.p["DS_TIMEOUT"]:
            now = self.ds[1]
        prev, self.ds_prev = self.ds_prev, now
        if now == DS_DISABLED:
            return False, "Driver Station: Disable"
        if now == DS_TELEOP:
            return False, "Driver Station: Teleop modu (joystick LB ile surun)"
        if now == DS_NONE and prev == DS_ENABLED and not self.p.get("DS_KOPUNCA_DEVAM"):
            return False, "Driver Station baglantisi koptu"
        return now == DS_ENABLED and prev != DS_ENABLED, None

    def _apply_offset(self, cmd, lateral, line_count, t):
        """lane_cmd'yi lane_offset'e iletir, PID'e gidecek yanal hatayi dondurur."""
        o = self.offset
        if o is None:
            return lateral
        side = self.fsm.p.get("AVOID_SIDE", "sag")
        if cmd in ("start", "park"):
            w = self.fsm.p["PARK_SHIFT_M"] if cmd == "park" else self.offset_width
            o.set_params(width=w)
            o.start(side, t)
        elif cmd == "back":
            o.back(t)
        elif cmd == "cancel":
            o.cancel()
            o.set_params(width=self.offset_width)
        # Kaydirma sadece gecerli olcume uygulanir: cizgi yokken gelen 0 yeniden kilitlenmeyi bozar
        if lateral is not None and line_count > 0:
            return o.apply(lateral, t)
        return lateral

    def _pid_error(self, lateral, heading, viraj=True):
        """PID'e giden hata: yanal sapma + HEADING_GAIN x aci hatasi (Esma).
        Aci bozuk/eksikse ya da kazanc 0 ise sadece yanal sapma kullanilir."""
        if lateral is None:
            return None
        k = self.p.get("HEADING_GAIN", 0.0)
        if not _ok(k) or k == 0.0 or not _ok(heading):
            return lateral
        k = float(k)
        # 1 Aralik pist: keskin virajda direksiyon yetmiyordu (aci ~0,4 rad'da komut 0,10).
        # Virajda aci agirligi VIRAJ_GAIN'e kadar artar; duzde HEADING_GAIN aynen kalir.
        # "Virajda miyiz" karari anlik aciya degil son ~0,3 sn'nin ortalamasina gore verilir:
        # viraj cikisinda tek cizgi gorulunce aci tek karede ziplar, bu zikzaga yol aciyordu.
        a = float(self.p.get("VIRAJ_SUZGEC", 0.25))
        ort = getattr(self, "_viraj_aci", 0.0)
        ort = ort + min(1.0, max(0.0, a)) * (abs(float(heading)) - ort)
        self._viraj_aci = ort
        kv = self.p.get("VIRAJ_GAIN", 0.0)
        if viraj and _ok(kv) and kv > k:
            h0 = float(self.p.get("VIRAJ_ACI_BAS", 0.25))
            h1 = float(self.p.get("VIRAJ_ACI_TAM", 0.40))
            oran = (ort - h0) / max(1e-6, h1 - h0)
            oran = min(1.0, max(0.0, oran))
            k = k + (float(kv) - k) * oran
        return lateral + k * float(heading)

    # ---- her adimda karar ---------------------------------------------------
    def step(self, t: float) -> Command:
        p = self.p
        extra = []

        # Serit
        lateral = None
        heading = None
        line_count = 0
        if self.lane is not None and t - self.lane[0] <= p["LANE_TIMEOUT"]:
            _, lateral, heading, line_count = self.lane
        else:
            extra.append("serit bilgisi gelmiyor")

        # Engel
        obstacle_m, obstacle_valid, side_free = None, True, False
        if self.obstacle is not None and t - self.obstacle[0] <= p["OBSTACLE_TIMEOUT"]:
            _, obstacle_m, obstacle_valid, side_free = self.obstacle
        elif p["REQUIRE_OBSTACLE"]:
            obstacle_m, obstacle_valid = 0.0, True   # bilgi yok: guvenli taraf, dur
            extra.append("engel bilgisi gelmiyor")

        # Tespit
        dets = []
        if self.detections is not None and t - self.detections[0] <= p["DETECTION_TIMEOUT"]:
            dets = self.detections[1]

        at_inter = (self.intersection is not None
                    and t - self.intersection[0] <= p["INTERSECTION_TIMEOUT"]
                    and self.intersection[1])

        damage = (self.road_damage is not None and t - self.road_damage[0] <= p["LANE_TIMEOUT"]
                  and self.road_damage[1])
        right = (self.right_lane is not None and t - self.right_lane[0] <= p["LANE_TIMEOUT"]
                 and self.right_lane[1])

        ds_start, ds_stop = self._ds_step(t)

        # Engel kilidi: yakindaki engel bir anda kaybolduysa yeniden baslatilana kadar dur.
        if self.obst_latch is not None and (ds_start or self.start_pressed):
            self.obst_latch = None
        # Arac zaten durmus ve "basla" bekliyorsa (LB'ye basildi, Driver Station durdurdu) kilide
        # gerek yok: engeli kaldiran operator zaten yeniden baslatacak.
        if self.obst_latch is not None and (self.manual or not self.fsm.started):
            self.obst_latch = None
        if self.obst_latch is not None and not ds_stop:
            ds_stop = ("engel %.2f m'de kayboldu: kontrol edip yeniden Enable verin"
                       % self.obst_latch[1])

        # Bozuk yol gecisi suruyorsa arac planli yolu izliyor: cep girisinde cizgilerin
        # kaybolmasi "serit kayip" durmasina yol acmasin (gecis kendi sinirlariyla biter).
        if self.bozuk_yol.aktif and line_count == 0:
            line_count = 2
        if self._park_plan_aktif() and line_count == 0:
            line_count = 2

        decision = self.fsm.update(Inputs(
            t=t,
            manual=self.manual,
            start_pressed=self.start_pressed or ds_start,
            remote_stop=ds_stop,
            line_count=line_count,
            obstacle_m=obstacle_m,
            obstacle_valid=obstacle_valid,
            side_lane_free=side_free,
            at_intersection=at_inter,
            road_damage=damage,
            right_lane=right,
            detections=dets,
            park_kayiyor=self._park_kayiyor(),
        ))
        self.start_pressed = False
        reasons = decision.reasons + extra

        # Planli park: cebe kayma lane_offset yerine planli yolla (PARK_PLANLI)
        lane_cmd = decision.lane_cmd
        if self.p.get("PARK_PLANLI") and lane_cmd == "park":
            self._park_baslat(t)
            lane_cmd = None
        if self.park_plan is not None and decision.state != PARK:
            self.park_plan = None
        if self._park_plan_aktif():
            gec = self.park_plan.adim(t, True, bool(decision.speed) and decision.speed > 0)
            if gec is None:
                self.park_plan = None
            else:
                reasons = reasons + ["planli park %.2f m" % self.park_plan.kayma_m]

        # Hedef seridi kaydir / geri getir (sollama, bozuk yol, park)
        lateral = self._apply_offset(lane_cmd, lateral, line_count, t)
        if self.offset is not None and self.offset.active:
            reasons = reasons + ["hedef kaydirma %.2f m" % self.offset.offset(t)]

        # Bozuk yol gecisi (Sevval, yaml bozuk_yol_gecisi.enabled). Kapaliyken hicbir sey yapmaz.
        state = decision.state
        normal = state in (DRIVE, SLOW_DOWN)
        if state == MANUAL_OVERRIDE:
            self.bozuk_yol.reset()          # surucu aldi: gecisi birak
        else:
            gecis = self.bozuk_yol.adim(t, normal, bool(decision.speed) and decision.speed > 0)
            if gecis is not None:
                reasons = [gecis] + reasons
                if normal:
                    state = AVOID_OBSTACLE  # lane_node bunu gorunce serit degisimi moduna gecer
            # Gecis yeni bittiyse kisa sure yavas git (3 Aralik: seritten cikislar hep
            # gecisten hemen sonraki ilk virajdaydi).
            yavas = self.fsm.p.get("SPEED_SLOW")
            if (gecis is None and normal and self.bozuk_yol.yavas_kal(t) and _ok(yavas)
                    and decision.speed and decision.speed > yavas):
                decision = dataclasses.replace(decision, speed=float(yavas))
                reasons = reasons + ["bozuk yol sonrasi yavas"]

        # Manuel: komut yazma, joystick suruyor.
        if state == MANUAL_OVERRIDE:
            self.pid.reset()
            return Command(state, None, 0.0, False, reasons)

        # Duruyorsa direksiyonu duz tut.
        if not decision.speed:
            self.pid.reset()
            self.bozuk_yol.komut(0.0)
            if self.park_plan is not None:
                self.park_plan.komut(0.0)
            return Command(state, 0.0, 0.0, True, reasons)

        # Kavsakta donus (FR-18): direksiyonu durum makinesi belirler.
        if decision.steering_override is not None:
            self.pid.reset()
            self.bozuk_yol.komut(decision.steering_override)
            return Command(state, decision.speed, float(decision.steering_override),
                           True, reasons)

        # Gecise girerken ve cikarken PID'in gecmisi (turev, integral) baska hataya ait
        aktif = self.bozuk_yol.aktif or self._park_plan_aktif()
        if aktif != getattr(self, "_bozuk_aktifti", False):
            self.pid.reset()
        self._bozuk_aktifti = aktif

        sonra = float(self.p.get("VIRAJ_KAPALI_BOZUK_S", 1.5))   # bozuk yol / planli park sonrasi
        # Gidiyorsa direksiyonu Esma'nin PID'i belirler.
        if self._park_plan_aktif():
            # Planli park: cizgi yok sayilir, plana gore konum tahmini (bozuk yol gibi)
            self._viraj_kapali_t = t + sonra
            self._viraj_aci = 0.0
            steering = self.pid.compute(self.park_plan.hata(None, t), 2, t,
                                        integrate=self._integrate_ok(t, decision.speed))
            if _ok(steering):
                steering += self.park_plan.ileri_besleme()
        elif self.bozuk_yol.aktif:
            # Gecis: serit olcumu yerine planli yola gore hata (aci terimi icinde)
            self._viraj_kapali_t = t + sonra        # gecis sirasinda ve sonrasinda viraj eki kapali
            self._viraj_aci = 0.0
            hata = self.bozuk_yol.hata(lateral, t)
            steering = self.pid.compute(hata, 2, t,
                                        integrate=self._integrate_ok(t, decision.speed))
            if _ok(steering):
                steering += self.bozuk_yol.ileri_besleme()
        else:
            # Serit degisiminde (sollama, park) ve bittikten sonraki 1,5 sn viraj eki kapali:
            # manevrada aci bilerek buyuk, ek devreye girerse arac karsi seride tasiyor.
            if self.offset is not None and self.offset.active:
                self._viraj_kapali_t = t + 1.5
                self._viraj_aci = 0.0
            viraj = t >= getattr(self, "_viraj_kapali_t", -1.0)
            hata = self._pid_error(lateral, heading, viraj)
            kp = self.p.get("PARK_HEADING_GAIN", 0.0)
            if (state == PARK and _ok(kp) and kp > 0.0 and lateral is not None and _ok(heading)
                    and self.offset is not None and self.offset.active
                    and abs(self.offset.offset(t)) >= 0.95 * abs(float(self.fsm.p["PARK_SHIFT_M"]))):
                hata = lateral + float(kp) * float(heading)    # cebe kaydi: once burnu duzelt
            steering = self.pid.compute(hata, line_count, t,
                                        integrate=self._integrate_ok(t, decision.speed))
        if not _ok(steering):
            self.pid.reset()
            self.bozuk_yol.komut(0.0)
            return Command(state, 0.0, 0.0, True, reasons + ["PID bozuk deger verdi"])
        self.bozuk_yol.komut(steering)
        if self.park_plan is not None:
            self.park_plan.komut(steering)
        return Command(state, decision.speed, float(steering), True, reasons)

    # ---- planli park (PARK_PLANLI) ------------------------------------------
    def _park_plan_aktif(self) -> bool:
        return self.park_plan is not None and self.park_plan.aktif

    def _park_kayiyor(self) -> bool:
        """Planli parkta S (saga kayma) henuz bitmedi mi."""
        return self._park_plan_aktif() and self.park_plan.durum == "saga_geciliyor"

    def _park_baslat(self, t: float) -> None:
        """Sevval'in planli yol hesabini park icin kullanir: saga kay, sonra cepte duz git.
        Geri donus yok (donus_mesafe_m cok uzak); parki durum makinesi bitirir (kutu/PARK_MAX_M)."""
        # Bozuk yol gecisinin butun ayarlari aynen alinir (dingil, aci kazanci, ileride eklenecek
        # yol olcumu duzeltmesi vb.): Sevval'in sinifinda yapilan duzeltme parka da gecer.
        plan = BozukYolGecisi()
        plan.p.update(self.bozuk_yol.p)
        plan.p.update({
            "enabled": True,
            "kayma_m": float(self.fsm.p["PARK_SHIFT_M"]),
            "gecis_mesafe_m": float(self.p.get("PARK_GECIS_M", 2.2)),
            "donus_mesafe_m": 1000.0,           # geri donus yok
            "sag_serit_sart": False,
            "tabela_tetik": False,
            "max_sure_s": 60.0,
        })
        if self.odom is not None:
            plan.on_odom(self.odom[0], self.odom[1])
        if self.poz is not None and hasattr(plan, "on_pose"):
            plan.on_pose(*self.poz)             # ZED varsa S'i olcerek yap (Sevval #64)
        plan.on_road_damage(t, True)            # tetik: park baslasin
        plan.adim(t, True, True)
        self.park_plan = plan
