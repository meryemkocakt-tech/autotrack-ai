"""
AutoTrack AI - Bozuk yol gecisi (FR-24)
Sorumlu: Sevval Boyraz

ROS gerektirmez. decision_core her adimda bunu cagirir. Kapaliyken (enabled: false)
hicbir sey yapmaz; karar motoru eskisi gibi calisir.

Pist: kendi seridimizde bozuk yol yamalari var, hemen saginda 3 m'lik yan serit (cep).
  yan serit basi -> ilk yama 1,32 m; bozuk bolge 0,44 m; son yama -> yan serit sonu 1,60 m

1 Aralik surumu: PLANLI YOL + KONUM TAHMINI
-------------------------------------------
30 Kasim pistinde gecis serit kodunun olcumune gore yapiliyordu ve iki kez bozuldu:
  - 1. deneme (t=307): serit kodu gecis sirasinda cizgi degistirdi (2 -> 1 cizgi, yanal
    -0,16 -> -0,50 -> -0,20), direksiyon saga-sola sallandi. Konum tahminine gore arac
    0,64 m yerine sadece ~0,35 m saga gecti ve kendi seridine 26 derece yamuk dondu.
  - 2. deneme (t=378): cep girisinde cizgiler kayboldu; karar kodu direksiyonu 0'a
    cekti, arac 38 derece aciyla saga gidip seritten cikti (tahmin: 1 m saga).
Bu surumde gecis boyunca serit olcumune guvenilmez. Arac onceden cizilmis bir yolu izler:
  y(s): 0 -> 0,64 m (gecis_mesafe_m), duz, donus_mesafe_m'de 0,64 -> 0 (donus_gecis_mesafe_m)
Aracin bu yola gore nerede oldugu, verilen direksiyon ve gidilen yoldan hesaplanir
(bisiklet modeli, dingil 0,35 m). Cizgi kaybolsa da arac plani izlemeye devam eder.
Donus bitince "oturma": arac kendi seridinin ortasini hedeflemeye devam eder. Gecis ancak
konum tahmini cepten cikildigini soyledikten (|y| <= oturma_tahmin_m) VE serit kodu iki
cizgiyi ortada gordukten (ya da oturma_max_m gidildikten) sonra biter: 30 Kasim'da gecis
arac hala cepteyken bitiyordu. max_sure_s her durumda son sinirdir.

Direksiyon: PID (plana gore hata) + ileri besleme (planin egriligi icin gereken aci).
Fizik siniri: direksiyon en fazla ~0,34 rad, yama ~1,2 m onde gorulur. Simulasyonda
(Esma'nin PID'i, 0,86 m/s, 0,1 sn gecikme) arac yamanin basinda ~0,58 m saga kaymis,
en fazla 0,76 m'ye cikiyor (cebin dis cizgisi ~0,96 m); direksiyon %20 az donerse 0,44 m.

3 Aralik: KAMERANIN KONUM OLCUMU (ZED gorsel odometri)
-------------------------------------------------------
3 Aralik bag'inde (14:13) ZED'in kendi konum olcumuyle iki gecis olculdu: plan 0,52 m
kayma / ~21 derece isterken arac 0,8-0,9 m saga gitti, ~37 derece dondu (cebin dis
cizgisinin ustu); hiz 0,86 varsayilirken gercekte 0,4-0,7 m/s. Yavas giden turda donus
"bitti" sayildiginda arac hala 0,9 m sagdaydi ve seritten cikti. Yani komuttan tahmin
gercegi tutmuyor. zed_konum acikken (varsayilan) gecis basinda ZED konumu kaydedilir;
s (gidilen yol), y (yanal) ve psi (aci) her adimda bu konuma gore OLCULUR. ZED konumu
gelmezse (pose_timeout_s) eski tahmine dusulur, gelince yine olcume gecilir.
Gecis bitince sonra_yavas_s kadar arac yavas kalir (decision_core SPEED_SLOW'a ceker):
3 Aralik'ta seritten cikislarin hepsi gecisten hemen sonraki ilk virajdaydi.

Tetik: (a) kamera bozuk yol (road_damage) VE sagda serit (right_lane), ya da
(b) istege bagli: yol calismasi levhasi (tabela_tetik, varsayilan kapali; esik pistte
ayarlanmali, 30 Kasim kayitlarinda levha gecis aninda gorulmemisti).
"""

import math

DEFAULTS = {
    "enabled": False,
    "kayma_m": 0.64,             # yan seride kayma (serit genisligi)
    "gecis_mesafe_m": 1.6,       # saga kayma bu kadar yolda biter
    "donus_mesafe_m": 2.2,       # gorulduktan sonra bu kadar gidince donuse basla
    "donus_gecis_mesafe_m": 1.6, # geri kayma bu kadar yolda biter
    "oturma_max_m": 1.2,         # donusten sonra serit kodu oturmazsa en fazla bu kadar duz git
    "oturma_yanal_m": 0.15,      # serit kodu |yanal| bundan kucuk ve 2 cizgi gorurse oturdu
    "oturma_kare": 3,            # ...bu kadar olcum ust uste
    "oturma_tahmin_m": 0.25,     # ...ve konum tahmini kendi seridimizin ortasina bu kadar yakinsa.
                                 # Cepteyken serit kodu cebin iki cizgisini "ortada" gorebilir;
                                 # tahmin de cepten cikildigini soylemeden bitmez.
    "aci_kazanci": 0.6,          # PID hatasi = (hedef y - y) + aci_kazanci x (hedef aci - aci)
    # 2 Aralik pist: donuste arac planladigindan fazla sola donuyordu (donus bitince 0,4-0,6 rad
    # sola bakiyordu). Donus ve oturmada serit kodu 2 cizgi goruyorsa aci tahmini olculen aciya
    # bu oranda cekilir (seritler paralel: aci hangi seritte olursak olalim ayni). 0 = kapali.
    "aci_olcum_agirligi": 0.0,
    "dingil_m": 0.35,
    "sag_serit_sart": True,      # saga gecis icin kamera sagda serit gormus olmali
    "sag_serit_pencere_s": 2.0,
    "bozuk_timeout_s": 0.5,
    "yedek_hiz_mps": 0.86,       # odometri yoksa (26-30 Kasim: 0,2-0,3 komutunda 0,86 m/s)
    "odom_timeout_s": 0.5,
    "zed_konum": True,           # ZED konum olcumu varsa tahmin yerine onu kullan (3 Aralik)
    "pose_timeout_s": 0.5,       # ZED konumu bu kadar sn gelmezse tahmine dus
    "sonra_yavas_s": 1.5,        # gecis bittikten sonra bu kadar sn yavas git (0 = kapali)
    "max_sure_s": 12.0,          # gecis bundan uzun surerse yine birak
    "bekleme_mesafe_m": 3.0,     # bittikten sonra bu kadar yol yeniden baslamaz
    "durus_iptal_s": 5.0,        # gecis sirasinda bu kadar sn durursa iptal
    "tabela_tetik": False,       # yol calismasi levhasiyla da basla
    "tabela_sinif": "sign_road_work",
    "tabela_min_skor": 0.70,
    "tabela_min_yukseklik_px": 30.0,  # levha kutusu bu kadar buyukse yeterince yakin (pistte ayarla)
}
_BOOL = ("enabled", "sag_serit_sart", "tabela_tetik", "zed_konum")
_SIFIR_OLUR = ("aci_olcum_agirligi", "sonra_yavas_s")
_STR = ("tabela_sinif",)

BEKLIYOR, SAGA_GECIS, YAN_SERITTE, DONUS, OTURMA = (
    "bekliyor", "saga_geciliyor", "yan_seritte", "donuluyor", "seride_oturuyor")


def _ok(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


def _rampa(s, d):
    """0..1 arasi yumusak (kosinus) rampa, egimi (1/m) ve egriligi (1/m^2)."""
    if s <= 0.0 or s >= d:
        return (0.0 if s <= 0.0 else 1.0), 0.0, 0.0
    k = math.pi / d
    return 0.5 - 0.5 * math.cos(k * s), 0.5 * k * math.sin(k * s), 0.5 * k * k * math.cos(k * s)


class BozukYolGecisi:
    def __init__(self, params=None, offset_params=None):
        self.p = dict(DEFAULTS)
        op = dict(offset_params or {})
        if _ok(op.get("width")):
            self.p["kayma_m"] = float(op["width"])          # Esma'nin lane_offset.width
        for k, v in (params or {}).items():
            if k not in DEFAULTS:
                raise ValueError("bilinmeyen ayar: bozuk_yol_gecisi.%s" % k)
            if k in _BOOL:
                self.p[k] = bool(v)
            elif k in _STR:
                self.p[k] = str(v)
            elif k in _SIFIR_OLUR and _ok(v) and v >= 0:
                self.p[k] = float(v)
            elif not _ok(v) or v <= 0:
                raise ValueError("gecersiz ayar: bozuk_yol_gecisi.%s = %r" % (k, v))
            else:
                self.p[k] = float(v)
        self.bozuk = None        # (t, bool)
        self.sag_son = None      # sag seridin en son goruldugu an
        self.tabela_son = None   # levhanin yeterince yakin en son goruldugu an
        self.odom = None         # (t, hiz)
        self.serit = None        # (t, yanal, cizgi sayisi)
        self.poz = None          # (t, x, y, yaw) ZED odom cercevesinde
        self.yavas_bitis = -1.0
        self.reset()

    def reset(self):
        self.durum = BEKLIYOR
        self.tetik = None
        self.t_bas = None
        self.s = 0.0             # gecis basladiktan sonra gidilen yol (m)
        self.y = 0.0             # tahmini yanal konum (m, + = sag), baslangic seridine gore
        self.psi = 0.0           # tahmini aci (rad, + = saga donuk)
        self.s_oturma = None
        self.oturma_say = 0
        self.son_dir = 0.0       # son verilen direksiyon (rad, + = sol)
        self.bekleme = getattr(self, "bekleme", 0.0)
        self.t_son = None
        self.t_hareket = None
        self.poz0 = None         # gecis basindaki ZED konumu (x, y, yaw)
        self.poz_son = None      # yol icin son kullanilan ZED konumu (x, y)
        self.olcum = False       # bu adimda konum olcumden mi geldi (telemetri/test)

    # ---- kanallar -----------------------------------------------------------
    def on_road_damage(self, t, var):
        self.bozuk = (t, bool(var))

    def on_right_lane(self, t, var):
        if var:
            self.sag_son = t

    def on_odom(self, t, hiz):
        if _ok(hiz):
            self.odom = (t, abs(float(hiz)))

    def on_pose(self, t, x, y, yaw):
        """ZED gorsel odometri: odom cercevesinde konum (m) ve aci (rad, + = sola, ROS)."""
        if _ok(x) and _ok(y) and _ok(yaw):
            self.poz = (t, float(x), float(y), float(yaw))

    def on_lane(self, t, yanal, cizgi, aci=None):
        if _ok(yanal) and _ok(cizgi):
            self.serit = (t, float(yanal), int(cizgi))
            self.serit_aci = (t, float(aci), int(cizgi)) if _ok(aci) else None
            if self.durum == OTURMA:
                if int(cizgi) >= 2 and abs(float(yanal)) <= self.p["oturma_yanal_m"]:
                    self.oturma_say += 1
                else:
                    self.oturma_say = 0

    def on_detections(self, t, tespitler):
        """Betul'un tespitleri (state_machine.Detection: cls, score, h)."""
        for d in tespitler or ():
            if (getattr(d, "cls", None) == self.p["tabela_sinif"]
                    and _ok(getattr(d, "score", None)) and d.score >= self.p["tabela_min_skor"]
                    and _ok(getattr(d, "h", None)) and d.h >= self.p["tabela_min_yukseklik_px"]):
                self.tabela_son = t

    def komut(self, direksiyon):
        """decision_core'un bu adimda verdigi direksiyon (konum tahmini icin)."""
        self.son_dir = float(direksiyon) if _ok(direksiyon) else 0.0

    # ---- yardimcilar --------------------------------------------------------
    def _hiz(self, t):
        if self.odom is not None and t - self.odom[0] <= self.p["odom_timeout_s"]:
            return self.odom[1]
        return self.p["yedek_hiz_mps"]

    def _poz_taze(self, t):
        return (self.p["zed_konum"] and self.poz is not None
                and t - self.poz[0] <= self.p["pose_timeout_s"])

    def yavas_kal(self, t):
        """Gecis yeni bittiyse True: karar motoru hizi SPEED_SLOW'a ceker."""
        return (not self.aktif) and t < self.yavas_bitis

    def _olc(self, t):
        """ZED konumundan s, y, psi. Olcum yoksa False (tahmin kullanilir)."""
        if self.poz0 is None or not self._poz_taze(t):
            return False
        _, x, y, yaw = self.poz
        x0, y0, h0 = self.poz0
        if self.poz_son is not None:
            self.s += math.hypot(x - self.poz_son[0], y - self.poz_son[1])
        self.poz_son = (x, y)
        dx, dy = x - x0, y - y0
        self.y = dx * math.sin(h0) - dy * math.cos(h0)          # + = sag
        self.psi = -math.atan2(math.sin(yaw - h0), math.cos(yaw - h0))   # + = saga donuk
        return True

    def _tetik_var(self, t):
        bozuk = (self.bozuk is not None and self.bozuk[1]
                 and t - self.bozuk[0] <= self.p["bozuk_timeout_s"])
        tabela = (self.p["tabela_tetik"] and self.tabela_son is not None
                  and t - self.tabela_son <= self.p["bozuk_timeout_s"])
        if not (bozuk or tabela):
            return None
        if self.p["sag_serit_sart"] and not (
                self.sag_son is not None and t - self.sag_son <= self.p["sag_serit_pencere_s"]):
            return None
        return "bozuk yol" if bozuk else "yol calismasi"

    def _hedef(self, s):
        """Planlanan yol: hedef yanal konum (m, + = sag), hedef aci (rad), egrilik (1/m)."""
        p = self.p
        a, da, dda = _rampa(s, p["gecis_mesafe_m"])
        b, db, ddb = _rampa(s - p["donus_mesafe_m"], p["donus_gecis_mesafe_m"])
        A = p["kayma_m"]
        egim = A * (da - db)
        egrilik = A * (dda - ddb) / (1.0 + egim * egim) ** 1.5
        return A * (a - b), math.atan(egim), egrilik

    @property
    def aktif(self):
        return self.durum != BEKLIYOR

    @property
    def kayma_m(self):
        """Su anki hedef kaydirma (m, + = sag). Telemetri ve test icin."""
        return self._hedef(self.s)[0] if self.aktif else 0.0

    def ileri_besleme(self):
        """Planli yolun egriligi icin gereken direksiyon (rad, + = sol). PID'e eklenir:
        PID sadece hataya bakarsa arac plani geriden izler (simulasyon: yama basinda 0,36 m
        yerine 0,58 m saga kayiyor)."""
        if not self.aktif:
            return 0.0
        return -math.atan(self.p["dingil_m"] * self._hedef(self.s)[2])

    # ---- her adim -----------------------------------------------------------
    def adim(self, t, gidebilir, hareket_ediyor):
        """
        t              : zaman (s)
        gidebilir      : karar motoru normal suruste mi (DRIVE / SLOW_DOWN)
        hareket_ediyor : bu adimda araca sifirdan buyuk hiz veriliyor mu
        Donus: sebep yazisi (gecis yoksa None).
        """
        p = self.p
        dt = 0.0 if self.t_son is None else max(0.0, min(0.5, t - self.t_son))
        self.t_son = t
        ds = self._hiz(t) * dt if hareket_ediyor else 0.0
        if hareket_ediyor:
            self.t_hareket = t

        if not p["enabled"]:
            if self.aktif:
                self.reset()
            return None

        if self.durum == BEKLIYOR:
            self.bekleme = max(0.0, self.bekleme - ds)
            tetik = self._tetik_var(t)
            # odometri "duruyor" diyorsa baslama (26 Kasim 16:52: arac elle tutulurken
            # kameraya giren el bozuk yol + sag serit gibi goruldu)
            if not (gidebilir and hareket_ediyor and self._hiz(t) > 0.05
                    and self.bekleme == 0.0 and tetik):
                return None
            self.bekleme = 0.0
            self.reset()
            self.durum, self.tetik, self.t_bas, self.t_hareket, self.t_son = (
                SAGA_GECIS, tetik, t, t, t)
            if self._poz_taze(t):
                self.poz0 = self.poz[1:]
                self.poz_son = self.poz[1:3]
            return "%s: yan seride geciliyor; 0.0 m" % tetik

        if self.t_hareket is None or t - self.t_hareket > p["durus_iptal_s"]:
            self.reset()
            return None

        # konum: ZED olcumu varsa o; yoksa bir onceki adimin direksiyonuyla ds kadar git
        # (bisiklet modeli). Olcum arada kesilirse tahmin olcumun son degerinden devam eder.
        self.olcum = self._olc(t)
        if not self.olcum and self.poz_son is not None:
            self.poz_son = None          # olcum donunce yol farki kesintiyi saymasin
        if not self.olcum and ds > 0.0:
            self.psi += ds / p["dingil_m"] * math.tan(-self.son_dir)
            self.y += ds * math.sin(self.psi)
            self.s += ds

        # donuste/oturmada aci tahminini olculen aciya cek (+ aci = arac sola bakiyor, psi + = sag)
        w = min(1.0, max(0.0, float(p["aci_olcum_agirligi"])))
        sa = getattr(self, "serit_aci", None)
        if (w > 0.0 and not self.olcum and self.durum in (DONUS, OTURMA) and sa is not None
                and sa[2] >= 2 and t - sa[0] <= 0.3):
            self.psi += w * (-sa[1] - self.psi)

        s = self.s
        if self.durum == SAGA_GECIS and s >= p["gecis_mesafe_m"]:
            self.durum = YAN_SERITTE
        if self.durum in (SAGA_GECIS, YAN_SERITTE) and s >= p["donus_mesafe_m"]:
            self.durum = DONUS
        if self.durum == DONUS and s >= p["donus_mesafe_m"] + p["donus_gecis_mesafe_m"]:
            self.durum, self.s_oturma, self.oturma_say = OTURMA, s, 0
        if self.durum == OTURMA:
            cikti = abs(self.y) <= p["oturma_tahmin_m"]
            if ((cikti and (self.oturma_say >= p["oturma_kare"]
                            or s - self.s_oturma >= p["oturma_max_m"]))
                    or t - self.t_bas >= p["max_sure_s"]):
                self.durum = BEKLIYOR
                self.bekleme = p["bekleme_mesafe_m"]
                self.yavas_bitis = t + p["sonra_yavas_s"]
                return None
            return "%s: seride oturuluyor; %.1f m" % (self.tetik, s)
        if t - self.t_bas >= p["max_sure_s"]:
            self.reset()
            return None
        if self.durum == DONUS:
            return "%s: kendi seridine donuluyor; %.1f m" % (self.tetik, s)
        return "%s: yan seride geciliyor; %.1f m" % (self.tetik, s)

    def hata(self, yanal=None, t=None):
        """
        PID'e gidecek hata (m). Gecis yoksa serit olcumu aynen doner.
        Gecis sirasinda serit olcumu kullanilmaz: planlanan yola gore konum tahmini.
        Isaret serit olcumuyle ayni: + = gidilmesi gereken yer aracin saginda.
        """
        if not self.aktif:
            return yanal
        y_h, psi_h, _ = self._hedef(self.s)
        return (y_h - self.y) + self.p["aci_kazanci"] * (psi_h - self.psi)
