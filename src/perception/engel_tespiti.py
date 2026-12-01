"""AutoTrack AI - LiDAR ile engel tespiti (FR-22) ve yan serit kontrolu (FR-23)
Hazirlayan: Sevval Boyraz

obstacle_node.py icin fonksiyon: engel_bul(scan)

17 Kasim: 16 Kasim telemetrisine gore iki filtre eklendi.
  * On koridor X_MIN_M'den baslar: LiDAR'in hemen yanindaki noktalar (arac govdesi,
    tekerlek, kablo) engel sayilmaz. Surus sirasindaki kisa "engel cok yakin" duruslarinda
    mesafe ortancasi 0,05 m idi; bunlar LiDAR'in yanindaki noktalar.
  * Mesafe son ORTANCA_TARAMA taramanin ortancasidir: tek taramalik hayalet okuma
    (ornegin [10, 0.05, 10]) yok sayilir. Durmak icin ayrica karar dugumunde 0,2 sn
    onay var (kocak/obstacle-confirm); ikisi birlikte ~0,3 sn gecikme.
  MIN_MESAFE_M bilerek 0,20'de birakildi: 0,40 yapilsaydi 0,40 m'den yakin GERCEK
  bir engel kaybolur, arac tekrar kalkardi.

29 Kasim (26-27 Kasim kayitlari: engel yaklasinca LiDAR'da kayboluyor, mesafe 0,5'ten
1,5-2 m'ye ziplayip arac tekrar kalkiyordu; carpmalar bundan). Uc duzeltme:
  1) Govde filtresi: 20 cm'den yakin HER nokta atiliyordu; tampon LiDAR'dan 13 cm onde oldugu
     icin tampona yaklasan engel de atiliyordu. Kayitlarda aracin kendi govdesi sadece LiDAR'in
     ARKASINDA (x < 0) gorunuyor. Artik sadece govde kutusunun (GOVDE_*) icindeki noktalar
     atilir; MIN_MESAFE_M sadece olcum hatasi (birkac cm) icindir. Tamponun hemen onu
     (GOVDE_ON_X_M..X_MIN_M, arac genisliginde) "tampon bolgesi" olarak engel sayilir.
     Esma'nin koridor ayarlari (X_MIN_M, koridor bukulmesi) degismedi.
  2) Bos isinlar: engel cok yaklasinca ondeki isinlarin %20-70'i inf/0 donuyor (acik yolda en
     fazla %20). Yakinda engel varken onde isinlar bosalirsa "uzak" degil "hala yakin" denir.
  3) Zipama: yakin (< ZIPLAMA_YAKIN_M) olan mesafe bir anda ZIPLAMA_UZAK_M'den uzaga ziplarsa
     ZIPLAMA_ONAY tarama ust uste uzak ve isinlar dolu olmadan "uzak"a gecilmez; o sure
     son yakin mesafe verilir.
"""
import math
import time
from collections import deque

import numpy as np

# --- Ayarlar (NFR-06: koda gomulu degil, burada) ---
ON_ACI_RAD      = math.pi  # Aracin onu LiDAR'in hangi acisinda. Kayda gore 180 derece (LiDAR ters takili / TF yanlis).
MIN_MESAFE_M    = 0.03     # Bundan kisa okumalar olcum hatasi sayilir (29 Kasim: govde artik GOVDE_* ile)
GOVDE_ON_X_M    = 0.05     # Aracin kendi govdesi (LiDAR'a gore kutu): x bu degerin gerisi...
GOVDE_ARKA_X_M  = -0.60    # ...ile bu deger arasi,
GOVDE_YARI_EN_M = 0.17     # |y| bundan kucuk. Kayitlarda govde noktalari x -0,05..-0,14, |y| < 0,07.
X_MIN_M         = 0.15     # On koridor LiDAR'dan bu kadar ileride baslar (aracta LiDAR-tampon mesafesine gore ayarlanacak)
MAX_BAKIS_M     = 3.0      # Onde bu kadar ileriye kadar bakilir
ARAC_YARI_EN_M  = 0.20     # Aracin yari genisligi + pay (on koridor genisligi = 2 * bu)
SERIT_EN_M      = 0.64     # Yan seridin genisligi (23 Kasim olcumu: yan serit 62,5, normal 65,5 cm)
YAN_TARAF       = "sag"    # Sollama/yan serit hangi tarafta. Pistte yan serit SAGDA (23 Kasim).
YAN_ARKA_M      = -0.30    # Yan serit kontrolu: aracin bu kadar arkasindan...
YAN_ON_M        = 1.50     # ...bu kadar onune kadar
MIN_NOKTA       = 3        # Bir seyi engel saymak icin gereken en az nokta sayisi
YOK_MESAFE_M    = 10.0     # Onde engel yoksa dondurulecek deger
ORTANCA_TARAMA  = 3        # Mesafe son bu kadar taramanin ortancasi (1 = filtre kapali)
# 29 Kasim: yakindaki engel bir anda "uzak" olmasin (26 Kasim'da 146 kez, carpmalar bundan)
ZIPLAMA_YAKIN_M = 0.70     # son verilen mesafe bundan yakinken...
ZIPLAMA_UZAK_M  = 1.00     # ...yeni olcum bundan uzaksa hemen inanilmaz:
ZIPLAMA_ONAY    = 5        # bu kadar tarama (~0,5 sn) ust uste uzak VE isinlar dolu olmali
BOS_ACI_DER     = 30.0     # bos isin orani onde +-bu kadar derecede olculur
BOS_ORAN_ESIK   = 0.25     # bundan fazlasi bossa "engel cok yakin, isinlar donmuyor" sayilir
                           # (kayit: acik yolda en fazla %20, 20 cm'deki engelde ortanca %29, en cok %63)

_gecmis = deque(maxlen=ORTANCA_TARAMA)   # son taramalarin ham mesafeleri
_TUT = {'son': None, 'uzak': 0}          # 3) son verilen mesafe, ust uste "uzak" tarama sayisi


def sifirla():
    """Gecmisi temizler (test ve yeniden baslatma icin)."""
    _gecmis.clear()
    _TUT['son'], _TUT['uzak'] = None, 0


def _noktalar(ranges, angle_min, angle_increment):
    r = np.asarray(ranges, dtype=np.float32)
    a = angle_min + np.arange(len(r)) * angle_increment - ON_ACI_RAD   # arac eksenine cevir
    x = r * np.cos(a)   # (+) ileri
    y = r * np.sin(a)   # (+) sol
    govde = (x < GOVDE_ON_X_M) & (x > GOVDE_ARKA_X_M) & (np.abs(y) < GOVDE_YARI_EN_M)
    gecerli = np.isfinite(r) & (r > MIN_MESAFE_M) & ~govde
    return x, y, gecerli


def _ortanca(ham):
    """Son ORTANCA_TARAMA taramanin ham mesafelerinin ortancasini dondurur."""
    if _gecmis.maxlen != max(1, ORTANCA_TARAMA):   # ayar calisirken degistiyse
        _gecmis.__init__(list(_gecmis), maxlen=max(1, ORTANCA_TARAMA))
    _gecmis.append(ham)
    return float(np.median(_gecmis))


TEKER_ARASI_M  = 0.35      # On-arka dingil arasi (23 Kasim olcumu: 35 cm)
MIN_DIREKSIYON = 0.02      # Bundan kucuk direksiyonda koridor duz
# 26 Kasim pist: arac duz yolda hafif zikzak yaparken koridor her an direksiyonla saga-sola
# bukuluyor, onundeki kutuyu ancak ~0,5 m kala goruyor ve kutuya carpti. Iki onlem:
DIREKSIYON_TAU_S = 0.8     # koridor anlik direksiyona degil, bu sureli ortalamaya gore bukulur
                           # (virajda direksiyon uzun sure kirik kalir; zikzak ortalamada ~0)
DUZ_KORIDOR_M  = 1.0       # aracin tam onu bu mesafeye kadar her zaman bakilir (bukulmeden).
                           # Pistte virajlar duvardan >= 40 cm uzak: virajda 1 m duz ileride duvar yok.
_DIR = {'aci': 0.0, 't': None}   # suzulmus, son HAREKET HALINDEKI direksiyon (rad, + sola)


def direksiyon_guncelle(aci, hiz, t=None):
    """obstacle_node /ackermann_cmd geldikce cagirir. Arac dururken gelen 0 yok sayilir;
    yoksa durduktan sonra koridor duzlesir, duvari gorur ve arac hic kalkmaz.
    t: saniye (verilmezse saat); direksiyon DIREKSIYON_TAU_S ile suzulur."""
    if abs(hiz) <= 0.05:
        return
    if t is None:
        t = time.monotonic()
    son = _DIR['t']
    _DIR['t'] = t
    if son is None or DIREKSIYON_TAU_S <= 0 or t - son > 1.0:
        _DIR['aci'] = float(aci)
        return
    k = min(1.0, max(0.0, (t - son) / (DIREKSIYON_TAU_S + (t - son))))
    _DIR['aci'] += k * (float(aci) - _DIR['aci'])


def _yol_ortasi(x):
    """Aracin gidecegi yayin her x'teki yanal konumu (m, + sol)."""
    d = _DIR['aci']
    if abs(d) < MIN_DIREKSIYON:
        return 0.0
    R = TEKER_ARASI_M / math.tan(d)                 # (+) sola donus
    xx = np.clip(x, 0.0, abs(R) * 0.999)
    return np.sign(R) * (abs(R) - np.sqrt(R * R - xx * xx))


AYAR_ADLARI = ("ON_ACI_RAD", "MIN_MESAFE_M", "X_MIN_M", "MAX_BAKIS_M", "ARAC_YARI_EN_M",
               "SERIT_EN_M", "YAN_TARAF", "YAN_ARKA_M", "YAN_ON_M", "MIN_NOKTA",
               "ORTANCA_TARAMA", "TEKER_ARASI_M", "DIREKSIYON_TAU_S", "DUZ_KORIDOR_M",
               "GOVDE_ON_X_M", "GOVDE_ARKA_X_M", "GOVDE_YARI_EN_M",
               "ZIPLAMA_YAKIN_M", "ZIPLAMA_UZAK_M", "ZIPLAMA_ONAY", "BOS_ACI_DER", "BOS_ORAN_ESIK")


def ayarla(**kv):
    """configs/autotrack.yaml -> obstacle: bolumunu uygular (NFR-06). Bilinmeyen anahtar hata verir.
    Anahtarlar kucuk harfle de yazilabilir (x_min_m: 0.15)."""
    g = globals()
    for k, v in kv.items():
        ad = k.upper()
        if ad not in AYAR_ADLARI:
            raise KeyError("bilinmeyen engel ayari: %s" % k)
        if ad == "YAN_TARAF":
            v = str(v).strip().lower()
            if v not in ("sag", "sol"):
                raise ValueError("yan_taraf 'sag' ya da 'sol' olmali: %r" % v)
            g[ad] = v
        else:
            g[ad] = type(g[ad])(v)


def _bos_oran(r, aci):
    """Onde +-BOS_ACI_DER derecedeki isinlarin bos (inf/0/nan) donen orani."""
    on = np.abs(aci) < math.radians(BOS_ACI_DER)
    n = np.count_nonzero(on)
    if n == 0:
        return 0.0
    bos = on & ~(np.isfinite(r) & (r > 0))
    return np.count_nonzero(bos) / float(n)


def _yakin_tut(mesafe, bos_oran):
    """2) ve 3): yakindaki engel bir anda "uzak" gorunurse hemen inanma."""
    son = _TUT['son']
    if son is not None and son < ZIPLAMA_YAKIN_M and mesafe > ZIPLAMA_UZAK_M:
        if bos_oran >= BOS_ORAN_ESIK:
            _TUT['uzak'] = 0                 # isinlar donmuyor: engel hala cok yakin
            return son
        _TUT['uzak'] += 1
        if _TUT['uzak'] < max(1, ZIPLAMA_ONAY):
            return son                       # tek-iki taramalik zipama: son yakin mesafe
    _TUT['uzak'] = 0
    _TUT['son'] = mesafe
    return mesafe


def engel_bul(scan, angle_min=None, angle_increment=None):
    """LiDAR taramasindan on engeli ve yan seridi kontrol eder.

    Girdi : scan -> sensor_msgs/LaserScan mesaji
            (ya da scan=ranges listesi, angle_min, angle_increment ayri verilir)
    Cikti : (mesafe_m, guvenilir, yan_serit_bos)
            mesafe_m      : aracin onundeki en yakin engelin mesafesi (m). Onde bir sey yoksa 10.0
            guvenilir     : tarama on bolgede yeterince gecerli olcum iceriyorsa True
            yan_serit_bos : YAN_TARAF'taki seritte arac yanindan 1,5 m onune kadar engel yoksa True
    """
    if angle_min is None:
        ranges, angle_min, angle_increment = scan.ranges, scan.angle_min, scan.angle_increment
    else:
        ranges = scan
    x, y, gecerli = _noktalar(ranges, angle_min, angle_increment)

    # Guvenilirlik: on +-45 derecelik bolgede olcumlerin en az yarisi gecerli mi
    # Yakin (MIN_MESAFE_M'den kisa) okumalar da olcumdur: on cok yakin bir engelle doluysa
    # tarama guvenilmez SAYILMAMALI (17 Kasim kutu testi, 0,17 m'de y=0 cikiyordu).
    r = np.asarray(ranges, dtype=np.float32)
    aci = angle_min + np.arange(len(r)) * angle_increment - ON_ACI_RAD
    aci = (aci + math.pi) % (2 * math.pi) - math.pi
    on_bolge = np.abs(aci) < math.radians(45)
    olcum = np.isfinite(r) & (r > 0)
    toplam_on = np.count_nonzero(on_bolge)
    guvenilir = toplam_on > 0 and np.count_nonzero(on_bolge & olcum) >= 0.5 * toplam_on

    # On koridor: aracin genisligi kadar serit, X_MIN_M'den MAX_BAKIS_M'e kadar
    # Koridor aracin gidecegi yaya gore bukulur: virajda dis duvar engel sayilmaz,
    # aracin gidecegi yolun ustundeki engel yine gorulur (23 Kasim, 2. viraj).
    yc = _yol_ortasi(x)
    koridor = gecerli & (x > X_MIN_M) & (x < MAX_BAKIS_M) & (np.abs(y - yc) < ARAC_YARI_EN_M)
    koridor |= gecerli & (x > X_MIN_M) & (x < DUZ_KORIDOR_M) & (np.abs(y) < ARAC_YARI_EN_M)
    # 1) Tampon bolgesi: govdenin onu ile koridor baslangici arasi (tampona degen engel)
    koridor |= gecerli & (x >= GOVDE_ON_X_M) & (x <= X_MIN_M) & (np.abs(y) < ARAC_YARI_EN_M)
    xs = np.sort(x[koridor])
    if len(xs) >= MIN_NOKTA:
        ham = float(xs[MIN_NOKTA - 1])   # tek bir gurultu noktasina kanmamak icin 3. en yakin nokta
    else:
        ham = YOK_MESAFE_M
    mesafe = _yakin_tut(_ortanca(ham), _bos_oran(r, aci))

    # Yan serit: pistte SAGDA (y < 0). Koridor gibi aracin gidecegi yaya gore kaydirilir.
    # Kenar: kendi serit cizgimiz aracin ~SERIT_EN/2 yaninda; yan serit ondan sonra baslar.
    yon = -1.0 if YAN_TARAF == "sag" else 1.0
    yy = yon * (y - yc)                                  # yan serite dogru (+)
    ic = SERIT_EN_M / 2 - 0.05
    yan = gecerli & (x > YAN_ARKA_M) & (x < YAN_ON_M) & (yy > ic) & (yy < ic + SERIT_EN_M)
    yan_serit_bos = int(np.count_nonzero(yan)) < MIN_NOKTA

    return mesafe, bool(guvenilir), bool(yan_serit_bos)
