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

import math
from dataclasses import dataclass
from typing import List, Optional

from state_machine import (DecisionFSM, Inputs, Detection, MANUAL_OVERRIDE,
                           DRIVE, SLOW_DOWN, AVOID_OBSTACLE)
from bozuk_yol_gecisi import BozukYolGecisi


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
    # Driver Station mesaji bu kadar sn gelmezse "uygulama bagli degil" sayilir.
    "DS_TIMEOUT": 0.5,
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
                 bozuk_yol: Optional[BozukYolGecisi] = None):
        """
        pid: Esma'nin PIDController'i (compute(error, cizgi_sayisi, current_time) ve reset()).
        bozuk_yol: Sevval'in bozuk yol gecisi (verilmezse kapali olani kullanilir).
        """
        self.pid = pid
        self.fsm = fsm or DecisionFSM()
        self.bozuk_yol = bozuk_yol or BozukYolGecisi()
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
        self.ds = None              # (t, deger)  Driver Station, yukaridaki 0-3
        self.ds_prev = DS_NONE      # bir onceki adimdaki Driver Station degeri
        self.odom = None            # (t, olculen hiz m/s)
        self.rb_held = None         # RB (otonom izni) basili mi; joystick'ten hic bilgi yoksa None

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
        self.bozuk_yol.on_lane(t, lateral_error_m, line_count)

    def on_obstacle(self, t: float, front_distance_m: float, valid: bool,
                    side_lane_free: bool) -> None:
        if not _ok(front_distance_m):
            valid = False
            front_distance_m = None
        self.obstacle = (t, front_distance_m, bool(valid), bool(side_lane_free))

    def on_detections(self, t: float, detections: List[Detection]) -> None:
        clean = [d for d in detections
                 if _ok(d.score) and _ok(d.cx) and _ok(d.h)]
        self.detections = (t, clean)
        self.bozuk_yol.on_detections(t, clean)

    def on_intersection(self, t: float, at_intersection: bool) -> None:
        self.intersection = (t, bool(at_intersection))

    def on_odom(self, t: float, speed_mps: float) -> None:
        if _ok(speed_mps):
            self.odom = (t, float(speed_mps))
        self.bozuk_yol.on_odom(t, speed_mps)

    def on_road_damage(self, t: float, var: bool) -> None:
        self.bozuk_yol.on_road_damage(t, var)

    def on_right_lane(self, t: float, var: bool) -> None:
        self.bozuk_yol.on_right_lane(t, var)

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
        if now == DS_NONE and prev == DS_ENABLED:
            return False, "Driver Station baglantisi koptu"
        return now == DS_ENABLED and prev != DS_ENABLED, None

    def _pid_error(self, lateral, heading):
        """PID'e giden hata: yanal sapma + HEADING_GAIN x aci hatasi (Esma).
        Aci bozuk/eksikse ya da kazanc 0 ise sadece yanal sapma kullanilir."""
        if lateral is None:
            return None
        k = self.p.get("HEADING_GAIN", 0.0)
        if not _ok(k) or k == 0.0 or not _ok(heading):
            return lateral
        return lateral + float(k) * float(heading)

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

        ds_start, ds_stop = self._ds_step(t)

        # Bozuk yol gecisi suruyorsa arac planli yolu izliyor: cep girisinde cizgilerin
        # kaybolmasi "serit kayip" durmasina yol acmasin (gecis kendi sinirlariyla biter).
        if self.bozuk_yol.aktif and line_count == 0:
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
            detections=dets,
        ))
        self.start_pressed = False
        reasons = decision.reasons + extra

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

        # Manuel: komut yazma, joystick suruyor.
        if state == MANUAL_OVERRIDE:
            self.pid.reset()
            return Command(state, None, 0.0, False, reasons)

        # Duruyorsa direksiyonu duz tut.
        if not decision.speed:
            self.pid.reset()
            self.bozuk_yol.komut(0.0)
            return Command(state, 0.0, 0.0, True, reasons)

        # Kavsakta donus (FR-18): direksiyonu durum makinesi belirler.
        if decision.steering_override is not None:
            self.pid.reset()
            self.bozuk_yol.komut(decision.steering_override)
            return Command(state, decision.speed, float(decision.steering_override),
                           True, reasons)

        # Gecise girerken ve cikarken PID'in gecmisi (turev, integral) baska hataya ait
        aktif = self.bozuk_yol.aktif
        if aktif != getattr(self, "_bozuk_aktifti", False):
            self.pid.reset()
        self._bozuk_aktifti = aktif

        # Gidiyorsa direksiyonu Esma'nin PID'i belirler.
        if self.bozuk_yol.aktif:
            # Gecis: serit olcumu yerine planli yola gore hata (aci terimi icinde)
            hata = self.bozuk_yol.hata(lateral, t)
            steering = self.pid.compute(hata, 2, t,
                                        integrate=self._integrate_ok(t, decision.speed))
            if _ok(steering):
                steering += self.bozuk_yol.ileri_besleme()
        else:
            steering = self.pid.compute(self._pid_error(lateral, heading), line_count, t,
                                        integrate=self._integrate_ok(t, decision.speed))
        if not _ok(steering):
            self.pid.reset()
            self.bozuk_yol.komut(0.0)
            return Command(state, 0.0, 0.0, True, reasons + ["PID bozuk deger verdi"])
        self.bozuk_yol.komut(steering)
        return Command(state, decision.speed, float(steering), True, reasons)
