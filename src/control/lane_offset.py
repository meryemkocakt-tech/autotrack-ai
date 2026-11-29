"""
AutoTrack AI - Serit kaydirma (sollama / yol calismasi / hasarli yol, FR-23, FR-24)
Sorumlu: Meryem Esma Eroz (WP1)

ROS gerektirmez. decision_core (Meryem Nur) PID'e giden yanal hatayi bu sinifin
apply() fonksiyonundan gecirir; boylece PID aracin hedefini bir serit yana kaydirir
ve geri getirir. Hangi anda baslayip bitecegine durum makinesi karar verir.

Isaret: /lane_error x pozitif = serit ortasi aracin SAGINDA. Sag serite gecmek,
hedefi `width` kadar saga almak demektir: hata = yanal + width.

Akis:
    start("sag", t)  -> hedef yumusakca 0'dan +width'e gider (duration saniyede)
    back(t)          -> hedef bulundugu yerden 0'a doner
    apply(yanal, t)  -> PID'e gidecek hata

Yeniden kilitlenme: Arac yan serite gecerken serit kodu yeni seridi "kendi seridi"
sanabilir; o karede yanal hata bir serit genisligi kadar ziplar. apply() bunu
yakalar ve hedefi ayni miktarda kaydirir, boylece arac iki kat yana gitmez.

Pist (23 Kasim): normal serit 65,5 cm, yan serit 62,5 cm (bant ortasindan ortasina)
-> iki serit ortasi arasi ~ (65,5 + 62,5) / 2 = 64 cm.

Simulasyon (test_lane_offset.py, gercek PIDController, Kp 1.5 / Ki 0.05 / Kd 0.1,
0,3 m/s, dingil 35 cm): HEADING_GAIN 0 ile arac yan seride ~3,2 m'de yerlesir ve
hedefi %27 asar (~17 cm, dis cizgiye kadar). HEADING_GAIN 0,3 ile ~2 m'de, asmadan
yerlesir. Gidis + donus ~4,5 m yol ister: 3 m'lik sollama bolumu kisa kalabilir.
"""

import math

DEFAULTS = {
    "enabled": True,
    "width": 0.64,       # m: iki serit ortasi arasi
    "duration": 2.0,     # s: hedefin kayma suresi (0,3 m/s'de ~60 cm yol); aracin
                         #    yerlesmesi PID'e bagli, simulasyonda ~2 m (asagiya bak)
    "jump_tol": 0.15,    # m: ziplama width'e bu kadar yakinsa yeniden kilitlenme sayilir
}

YONLER = {"sag": 1.0, "sag_serit": 1.0, "right": 1.0,
          "sol": -1.0, "sol_serit": -1.0, "left": -1.0}

IDLE, GOING, HOLDING, RETURNING = "bekliyor", "gidiyor", "yan_seritte", "donuyor"


def _ok(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


def _smooth(k):
    """0..1 -> 0..1, basta ve sonda yavas (yarim kosinus)."""
    k = min(1.0, max(0.0, k))
    return 0.5 - 0.5 * math.cos(math.pi * k)


class LaneOffset:
    def __init__(self, **params):
        self.p = dict(DEFAULTS)
        if not self.set_params(**params):
            raise ValueError("gecersiz parametre: %r" % (params,))
        self.relocks = 0        # toplam yeniden kilitlenme sayisi (telemetri/test icin)
        self.reset()

    # ---- ayarlar -------------------------------------------------------------
    def set_params(self, **params):
        """Bilinmeyen anahtar, NaN, sifir/eksi deger -> reddeder, False doner."""
        new = dict(self.p)
        for k, v in params.items():
            if k not in DEFAULTS:
                return False
            if k == "enabled":
                new[k] = bool(v)
                continue
            if not _ok(v) or v <= 0:
                return False
            new[k] = float(v)
        if new["jump_tol"] >= new["width"] / 2:
            return False
        self.p = new
        return True

    def reset(self):
        self.state = IDLE
        self.sign = 0.0
        self.from_off = 0.0     # rampanin basladigi hedef (m, orijinal seride gore)
        self.to_off = 0.0       # rampanin bitecegi hedef
        self.t0 = None
        self.shift = 0.0        # serit kodunun referans seridi orijinalden ne kadar kaymis
        self.last_raw = None

    # ---- komutlar ------------------------------------------------------------
    def start(self, direction, t):
        """Yan serite gecisi baslat. direction: 'sag' ya da 'sol'. Basarili ise True."""
        s = YONLER.get(str(direction).strip().lower())
        if s is None or not _ok(t) or not self.p["enabled"]:
            return False
        if self.state != IDLE and s != self.sign:
            return False            # once geri donmeden ters yone gecilmez
        cur = self.offset(t)
        self.sign = s
        self.from_off, self.to_off, self.t0 = cur, s * self.p["width"], t
        self.state = GOING
        return True

    def back(self, t):
        """Orijinal serite donusu baslat."""
        if self.state == IDLE or not _ok(t):
            return False
        self.from_off, self.to_off, self.t0 = self.offset(t), 0.0, t
        self.state = RETURNING
        return True

    def cancel(self):
        """Acil durum: kaydirmayi hemen birak (durum makinesi STOP'a gecerken)."""
        self.reset()

    # ---- hesap ---------------------------------------------------------------
    def offset(self, t):
        """t anindaki hedef kaydirma (m, orijinal seride gore; + = sag)."""
        if self.state == IDLE or self.t0 is None or not _ok(t):
            return 0.0 if self.state == IDLE else self.to_off
        k = (t - self.t0) / self.p["duration"]
        if k >= 1.0:
            if self.state == GOING:
                self.state = HOLDING
            elif self.state == RETURNING:
                done = self.shift == 0.0
                self.from_off = self.to_off = 0.0
                if done:
                    self.reset()
                return 0.0
            return self.to_off
        return self.from_off + (self.to_off - self.from_off) * _smooth(k)

    def _check_relock(self, raw):
        if self.last_raw is None or self.state == IDLE:
            return
        jump = raw - self.last_raw
        w, tol = self.p["width"], self.p["jump_tol"]
        # yan serite kilitlendi: olculen serit ortasi bir anda sign*w kadar ileri
        # (sag gecista saga) atladi, cunku artik yan seridin ortasi olculuyor
        if abs(jump - self.sign * w) < tol and self.shift == 0.0:
            self.shift = self.sign * w
            self.relocks += 1
        # orijinal serite geri kilitlendi
        elif abs(jump + self.sign * w) < tol and self.shift != 0.0:
            self.shift = 0.0
            self.relocks += 1

    def apply(self, lateral, t):
        """PID'e gidecek hata. Yanal hata bozuksa (None/NaN) aynen doner."""
        if not _ok(lateral):
            return lateral
        if not self.p["enabled"] or self.state == IDLE:
            self.last_raw = lateral
            return lateral
        self._check_relock(lateral)
        self.last_raw = lateral
        out = lateral + self.offset(t) - self.shift
        if self.state == IDLE:      # donus bu adimda bitti
            return lateral
        return out

    @property
    def active(self):
        return self.state != IDLE

    @property
    def in_side_lane(self):
        """Arac hedefe vardi ve yan seritte ilerliyor."""
        return self.state == HOLDING
