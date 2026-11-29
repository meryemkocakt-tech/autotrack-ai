"""
AutoTrack AI - Kopru cikis/inis hiz kontrolu (FR-04, gorev 7)
Sorumlu: Meryem Esma Eroz (WP1)

ZED2'nin IMU'sundan aracin burun egimini (pitch) okur:
  - CIKIS (burun yukari): hiz en az `cikis_min_hiz` olur -> rampada stop etmez, geri kacmaz.
                          en fazla `cikis_max_hiz`.
  - INIS  (burun asagi) : hiz en fazla `inis_max_hiz` -> kontrollu iner.
  - DUZ                 : hiza dokunulmaz.

Guvenlik kurallari:
  - Karar motoru DUR dediyse (hiz <= 0) kopru modu hizi ASLA artirmaz.
  - IMU susarsa (imu_zaman_asimi_s) DUZ kabul edilir, normal surus devam eder.
  - Acilista ilk `sifir_ornek` olcumun ortalamasi "duz" kabul edilir (kamera hafif egik takili olabilir).
    Bu yuzden araci DUZ zeminde baslatin.

ROS gerektirmez; test_kopru.py ile denenir. speed_limiter_node.py kullanir.
"""

import math

DUZ, CIKIS, INIS = "DUZ", "CIKIS", "INIS"

DEFAULTS = {
    "enabled": True,
    "giris_derece": 4.0,      # bu egimin ustu kopru sayilir
    "cikis_derece": 2.0,      # bu egimin alti duz sayilir (histerezis: titremede gidip gelmesin)
    "bekle_s": 0.3,           # duze indikten sonra bu kadar daha kopru modunda kal (arka tekerler)
    "cikis_min_hiz": 0.35,    # m/s, rampa cikarken en az (30 Kas: joystick ile olculecek)
    "cikis_max_hiz": 0.45,    # m/s, rampa cikarken en fazla
    "inis_max_hiz": 0.25,     # m/s, rampa inerken en fazla
    "isaret": 1.0,            # IMU ters takiliysa -1 (30 Kas: burun yukari = + mi kontrol)
    "tau_s": 0.15,            # egim suzgeci (titresimi bastirir)
    "sifir_ornek": 50,        # acilista duz kabul edilen olcum sayisi (~0,1-0,5 s)
    "imu_zaman_asimi_s": 0.5,
}


def egim_derece(qx, qy, qz, qw):
    """Kuaterniyondan burun egimi (derece). ROS: x ileri, y sol, z yukari.
    ROS'ta + pitch burun ASAGI demek; burada isaret cevrilir: + = burun YUKARI."""
    sinp = 2.0 * (qw * qy - qz * qx)
    sinp = max(-1.0, min(1.0, sinp))
    return -math.degrees(math.asin(sinp))


class Kopru:
    def __init__(self, **ayar):
        self.p = dict(DEFAULTS)
        self.set_params(**ayar)
        self.sifirla()

    def set_params(self, **kv):
        for k, v in kv.items():
            if k not in DEFAULTS:
                raise KeyError("bilinmeyen kopru ayari: %s" % k)
            self.p[k] = bool(v) if k == "enabled" else type(DEFAULTS[k])(v)
        p = self.p
        if p["cikis_derece"] >= p["giris_derece"] or p["cikis_derece"] < 0:
            raise ValueError("0 <= cikis_derece < giris_derece olmali")
        if p["cikis_min_hiz"] > p["cikis_max_hiz"]:
            raise ValueError("cikis_min_hiz <= cikis_max_hiz olmali")
        return True

    def sifirla(self):
        self.durum = DUZ
        self.egim = 0.0           # suzulmus, sifirlanmis egim (derece, + burun yukari)
        self.sifir = None         # acilistaki duz egim
        self._toplam = 0.0
        self._n = 0
        self._t_imu = None
        self._t_duz = None        # egimin ilk kez cikis_derece altina indigi an

    @property
    def hazir(self):
        return self.sifir is not None

    def imu(self, ham_derece, t):
        """Her IMU olcumunde cagrilir. ham_derece: egim_derece() sonucu. Durumu dondurur."""
        ham = self.p["isaret"] * float(ham_derece)
        if not math.isfinite(ham):
            return self.durum
        if self.sifir is None:
            self._toplam += ham
            self._n += 1
            if self._n >= self.p["sifir_ornek"]:
                self.sifir = self._toplam / self._n
            self._t_imu = t
            return self.durum
        x = ham - self.sifir
        if self._t_imu is None or t - self._t_imu > self.p["imu_zaman_asimi_s"]:
            self.egim = x
        else:
            dt = max(0.0, t - self._t_imu)
            k = dt / (self.p["tau_s"] + dt) if self.p["tau_s"] > 0 else 1.0
            self.egim += k * (x - self.egim)
        self._t_imu = t
        self._gecis(t)
        return self.durum

    def _gecis(self, t):
        p, e = self.p, self.egim
        if e >= p["giris_derece"]:
            self.durum, self._t_duz = CIKIS, None
        elif e <= -p["giris_derece"]:
            self.durum, self._t_duz = INIS, None
        elif self.durum != DUZ and abs(e) < p["cikis_derece"]:
            if self._t_duz is None:
                self._t_duz = t
            elif t - self._t_duz >= p["bekle_s"]:
                self.durum, self._t_duz = DUZ, None
        else:
            self._t_duz = None

    def aktif_durum(self, t):
        """IMU sustuysa DUZ say (eski egime gore surmeyelim)."""
        if self._t_imu is None or t - self._t_imu > self.p["imu_zaman_asimi_s"]:
            return DUZ
        return self.durum

    def uygula(self, hiz, t, max_hiz=None):
        """Komut hizini kopru durumuna gore duzenler. Hiz <= 0 ise dokunmaz (DUR/geri komutu)."""
        if not self.p["enabled"] or hiz <= 0:
            return hiz
        d = self.aktif_durum(t)
        if d == CIKIS:
            hiz = max(self.p["cikis_min_hiz"], min(self.p["cikis_max_hiz"], hiz))
        elif d == INIS:
            hiz = min(self.p["inis_max_hiz"], hiz)
        if max_hiz is not None:
            hiz = min(hiz, max_hiz)
        return hiz
