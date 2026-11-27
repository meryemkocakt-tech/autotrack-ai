"""
AutoTrack AI - Bozuk yol gecisi (FR-24, pist 27 Kasim)
Sorumlu: Sevval Boyraz

ROS gerektirmez. decision_core her adimda bunu cagirir. Kapaliyken (enabled: false)
hicbir sey yapmaz; karar motoru eskisi gibi calisir.

Pist: kendi seridimizde bozuk yol yamalari var, hemen saginda 3 m'lik yan serit (cep).
  yan serit basi -> ilk yama 1,32 m; bozuk bolge 0,44 m; son yama -> yan serit sonu 1,60 m
Akis:
  1) BEKLIYOR    : kamera bozuk yol gordu (road_damage) VE sagda serit var (right_lane)
                   -> Esma'nin LaneOffset'i ile hedef 0,64 m saga kayar
  2) YAN_SERITTE : arac yan seritte ilerler; gidilen yol olculur
  3) DONUS       : donus_mesafe_m gidilince hedef 0'a doner (kendi seridimize)
  4) bitti       : bekleme_mesafe_m boyunca yeniden baslamaz (ayni yamalar tekrar tetiklemesin)

Neden donus mesafeye bagli: arac saga gecince yamalar kameraya gore sol seritte kalir,
bozuk yol isareti erkenden "bitti" der. Sure de olmaz, cunku arac 0,3 komutunda
gercekte ~0,9 m/s gidiyor (26 Kasim LiDAR'la olculdu). Gidilen yol odometriden toplanir;
odometri yoksa yedek_hiz_mps x sure kullanilir.
"""

import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "control"))
from lane_offset import LaneOffset  # noqa: E402  (Esma, src/control)

DEFAULTS = {
    "enabled": False,
    "donus_mesafe_m": 2.2,      # bozuk yol gorulduktan sonra bu kadar gidince geri don
                                # (~1,2 m onde gorulur + 0,44 bozuk bolge + 0,56 arac boyu)
    "sag_serit_sart": True,     # saga gecis icin kamera sagda serit gormus olmali
    "sag_serit_pencere_s": 2.0, # sag serit son bu kadar sn icinde gorulduyse yeter
    "bozuk_timeout_s": 0.5,     # road_damage mesaji bundan eskiyse yok say
    "yedek_hiz_mps": 0.9,       # odometri yoksa gidilen yol bu hizla tahmin edilir
    "odom_timeout_s": 0.5,
    "max_sure_s": 10.0,         # gecis bundan uzun surerse (takildi) yine geri don
    "bekleme_mesafe_m": 3.0,    # bittikten sonra bu kadar yol yeniden baslamaz
    "durus_iptal_s": 5.0,       # gecis sirasinda arac bu kadar sn durursa (Disable, elle
                                # tasima) gecis iptal: tekrar kalkinca eski kaydirma kalmasin
}

BEKLIYOR, SAGA_GECIS, YAN_SERITTE, DONUS = "bekliyor", "saga_geciliyor", "yan_seritte", "donuluyor"


def _ok(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


class BozukYolGecisi:
    def __init__(self, params=None, offset_params=None):
        self.p = dict(DEFAULTS)
        for k, v in (params or {}).items():
            if k not in DEFAULTS:
                raise ValueError("bilinmeyen ayar: bozuk_yol_gecisi.%s" % k)
            if k in ("enabled", "sag_serit_sart"):
                self.p[k] = bool(v)
            elif not _ok(v) or v <= 0:
                raise ValueError("gecersiz ayar: bozuk_yol_gecisi.%s = %r" % (k, v))
            else:
                self.p[k] = float(v)
        self.offset = LaneOffset(**dict(offset_params or {}, enabled=True))
        self.bozuk = None        # (t, bool)
        self.sag_son = None      # sag seridin en son goruldugu an
        self.odom = None         # (t, hiz)
        self.reset()

    def reset(self):
        self.durum = BEKLIYOR
        self.t_bas = None
        self.t_donus = None
        self.yol = 0.0           # gecis basladiktan sonra gidilen yol (m)
        self.bekleme = 0.0       # bittikten sonra kalan bekleme yolu (m)
        self.t_son = None
        self.t_hareket = None
        self.offset.reset()

    # ---- kanallar -----------------------------------------------------------
    def on_road_damage(self, t, var):
        self.bozuk = (t, bool(var))

    def on_right_lane(self, t, var):
        if var:
            self.sag_son = t

    def on_odom(self, t, hiz):
        if _ok(hiz):
            self.odom = (t, abs(float(hiz)))

    # ---- yardimcilar --------------------------------------------------------
    def _hiz(self, t):
        if self.odom is not None and t - self.odom[0] <= self.p["odom_timeout_s"]:
            return self.odom[1]
        return self.p["yedek_hiz_mps"]

    def _bozuk_var(self, t):
        return (self.bozuk is not None and self.bozuk[1]
                and t - self.bozuk[0] <= self.p["bozuk_timeout_s"])

    def _sag_var(self, t):
        if not self.p["sag_serit_sart"]:
            return True
        return self.sag_son is not None and t - self.sag_son <= self.p["sag_serit_pencere_s"]

    @property
    def aktif(self):
        return self.durum != BEKLIYOR

    # ---- her adim -----------------------------------------------------------
    def adim(self, t, gidebilir, hareket_ediyor):
        """
        t              : zaman (s)
        gidebilir      : karar motoru normal suruste mi (DRIVE / SLOW_DOWN)
        hareket_ediyor : bu adimda araca sifirdan buyuk hiz veriliyor mu
        Donus: sebep yazisi (gecis yoksa None).
        """
        dt = 0.0 if self.t_son is None else max(0.0, min(0.5, t - self.t_son))
        self.t_son = t
        adim_yol = self._hiz(t) * dt if hareket_ediyor else 0.0
        if hareket_ediyor:
            self.t_hareket = t

        if not self.p["enabled"]:
            if self.aktif:
                self.reset()
            return None

        if self.durum == BEKLIYOR:
            self.bekleme = max(0.0, self.bekleme - adim_yol)
            # odometri "duruyor" diyorsa baslama (26 Kasim 16:52: arac elle tutulurken
            # kameraya giren el bozuk yol + sag serit gibi goruldu)
            if (gidebilir and hareket_ediyor and self._hiz(t) > 0.05
                    and self.bekleme == 0.0 and self._bozuk_var(t)
                    and self._sag_var(t) and self.offset.start("sag", t)):
                self.durum, self.t_bas, self.yol = SAGA_GECIS, t, 0.0
                self.t_hareket = t
            else:
                return None
        else:
            if self.t_hareket is None or t - self.t_hareket > self.p["durus_iptal_s"]:
                self.reset()
                return None
            self.yol += adim_yol

        if self.durum in (SAGA_GECIS, YAN_SERITTE):
            self.offset.offset(t)                     # rampa bittiyse durumu gunceller
            if self.offset.in_side_lane:
                self.durum = YAN_SERITTE
            if (self.yol >= self.p["donus_mesafe_m"]
                    or t - self.t_bas >= self.p["max_sure_s"]):
                self.offset.back(t)
                self.durum, self.t_donus = DONUS, t

        if self.durum == DONUS:
            self.offset.offset(t)
            # Serit kodu kendi seridimize geri kilitlenmezse rampa bitse de LaneOffset
            # bekler; rampa suresinden 3 sn sonra yine de bitir.
            if t - self.t_donus > self.offset.p["duration"] + 3.0:
                self.offset.reset()
            if not self.offset.active:
                self.durum = BEKLIYOR
                self.bekleme = self.p["bekleme_mesafe_m"]
                return None
            return "bozuk yol: kendi seridine donuluyor; %.1f m" % self.yol
        return "bozuk yol: yan seride geciliyor; %.1f m" % self.yol

    def hata(self, yanal, t):
        """PID'e gidecek yanal hata (gecis yoksa aynen doner)."""
        if not self.aktif:
            return yanal
        return self.offset.apply(yanal, t)
