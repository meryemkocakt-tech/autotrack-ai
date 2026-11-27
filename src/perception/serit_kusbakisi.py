"""
AutoTrack AI - Kusbakisi (BEV) serit takibi (FR-06)
Ilk surum: Sevval Boyraz (serit_algilama.py, kalibrasyon ve donusum)
Kusbakisi takip: 25 Kasim

Neden: 19-24 Kasim pistlerinde eski algilama
  - 2. sag virajda zemindeki lekeleri cizgi sandi ve egrisini bozdu,
  - tek cizgi kalinca hangi tarafin cizgisi oldugunu karistirip direksiyonu ters kirdi,
  - yaya gecidi bantlarini (seritle ayni yonde) cizgi sandi,
  - sollama bolumunde yan seridin cizgisini kendi seridi sandi.
Kusbakisi goruntude bant 5,5 cm genisliginde duz bir seritten ibaret; leke, zebra ve yan
serit bu gorunumde kolayca ayrilir.

Yontem
  1) Goruntu, Sevval'in kalibrasyonuyla (H_ZEMIN) zemine cevrilir: X = yana (+ sag), Y = tampondan ileri (cm).
  2) Beyaz bant maskesi: parlaklik top-hat (ince parlak yapilar) + dusuk renk doygunlugu.
  3) Sol ve sag cizgi AYRI AYRI takip edilir: her karede onceki karenin cizgi konumunun
     etrafinda aranir (kayan pencere). Zebra bantlari ve yan seridin cizgisi bu pencerelere
     girmez. Ilk karede (ya da takip kopunca) en altta, araci ortalayan ve araligi serit
     genisligine uyan cizgi cifti secilir.
  4) Tek cizgi gorulurse hangi taraf oldugu, takip edilen sol/sag konuma yakinliktan bilinir.
  5) Merkez BAKIS_CM ilerideki noktada hesaplanir; aci ayni noktadaki egimden.

Cikti sozlesmesi seridi_bul ile ayni: (sapma_m, aci_rad, cizgi_sayisi)
  sapma_m (+) = arac serit merkezinin SAGINDA ; aci_rad (+) = serit ileride saga donuyor.
"""

import math

import cv2
import numpy as np

# --- Kalibrasyon (serit_algilama.py ile ayni, 12 Kasim A4 olcumu) ---
KALIB_PIKSEL = np.float32([[381.7, 370.7], [530.7, 363.4], [574.2, 420.5], [362.6, 427.2]])
KALIB_ZEMIN = np.float32([[-14.85, 56.0], [14.85, 56.0], [14.85, 35.0], [-14.85, 35.0]])
KALIB_BOYUT = (896, 512)
H_ZEMIN = cv2.getPerspectiveTransform(KALIB_PIKSEL, KALIB_ZEMIN)

# --- Ayarlar (lane: bolumunden degistirilebilir, ayarla()) ---
AYAR = {
    "serit_cm": 65.0,        # bant ortasindan ortasina (23 Kasim olcumu: 64,5-65,5)
    "bakis_cm": 40.0,        # sapma ve aci tampondan bu kadar ileride olculur
    "px_cm": 2.0,            # kusbakisi cozunurlugu
    "x_min": -95.0, "x_max": 95.0,     # kusbakisi alani (cm)
    "y_min": 22.0, "y_max": 150.0,
    "bant_max_cm": 13.0,     # bir penceredeki beyaz bolge bundan genisse bant degil (leke/parlama)
    "tophat_cm": 16.0,       # top-hat cekirdegi: bant (5,5 cm) gecer, genis parlak alanlar gider
    "parlaklik_esik": 28,    # top-hat sonrasi en az parlaklik farki
    "doygunluk_max": 60,     # beyaz bant renksizdir
    "pencere_sayisi": 10,
    "pencere_yari_cm": 9.0,  # cizgi takip penceresinin yari genisligi
    "takip_yari_cm": 14.0,   # onceki konum etrafinda arama yari genisligi
    "min_piksel": 25,        # bir pencerede cizgi sayilmak icin en az piksel
    "min_boy_cm": 25.0,      # gecerli cizginin en az boyu (Y yonunde)
    "genislik_min_cm": 50.0,
    "genislik_max_cm": 82.0,
    "unut_kare": 15,         # bu kadar kare ust uste serit yoksa takip unutulur (15 fps ~ 1 sn)
    "max_merkez_cm": 48.0,   # merkez araca bundan uzaksa olcum reddedilir
    "max_sicrama_cm": 18.0,  # takip varken merkez tek karede bundan fazla atlarsa reddedilir
    "max_red": 3,            # en fazla bu kadar kare ust uste reddedilir, sonra kabul edilir
    # 26 Kasim pist kaydi: tavan lambalarinin cilali zemindeki parlamasi aracin tam onunde
    # (x ~ -5..+10 cm) seridi boyunca uzanan beyaz bir serit gibi gorunuyor ve cizgi saniliyordu
    # (duz yolda zikzak). Arac seridin icindeyken gercek cizgiler en altta aracin en az
    # ~12 cm yaninda olur; tam onunde baslayan "cizgi" parlamadir ve elenir.
    "orta_yasak_cm": 12.0,
    # Bozuk yol / yol calismasi (26 Kasim): kendi seridimizde, cizgilerden 8 cm icerde, en alttan
    # bozuk_bakis_cm ileriye kadar zeminden belirgin koyu (medyanin bozuk_koyu kati altinda) alan orani.
    # Pist kareleri: bozuk yol 1 m'de %12-13; normal pist (duz, viraj, zebra, parlama) < %3.
    "bozuk_bakis_cm": 128.0,  # kusbakisinin sonuna kadar (150 cm)
    "bozuk_koyu": 0.55,
    "bozuk_esik": 4.0,       # % : bozuk yol 1 m %11, 1,5 m %1,3; normal pist en cok %0,7
    "bozuk_kare": 3,
    # Sagda 3. serit var mi (26 Kasim): sag cizginin bu kadar sagina kadar bir cizgi daha aranir.
    # Pist kareleri: 3. seritte dis cizgi sag cizginin 40-48 cm sagi; duz yol/viraj/zebrada yok.
    "sag_serit_min_cm": 30.0,
    "sag_serit_max_cm": 85.0,         # ust uste bu kadar kare aday olunca "bozuk yol var" (15 fps ~0,2 s)
}

# Eski algilamanin 17 Kasim canli testinden gelen olcum duzeltmesi (ham cm -> gercek cm).
# Ayni kalibrasyonu kullandigimiz icin aynen uygulanir.
DUZELTME = (0.0, 1.11682, -0.84522)


def ayarla(**kv):
    """configs/autotrack.yaml'daki lane: degerlerini uygular. Bilinmeyen anahtari reddeder."""
    for k, v in kv.items():
        if k not in AYAR:
            raise KeyError("bilinmeyen serit ayari: %s" % k)
        AYAR[k] = type(AYAR[k])(v)
    _BEV.clear()


_BEV = {}


def _bev_matrisi(w, h):
    """Kusbakisi piksel -> kamera pikseli (w x h goruntu icin)."""
    key = (w, h, AYAR["px_cm"], AYAR["x_min"], AYAR["x_max"], AYAR["y_min"], AYAR["y_max"])
    if _BEV.get("key") != key:
        px = AYAR["px_cm"]
        g = np.array([[1 / px, 0, AYAR["x_min"]], [0, -1 / px, AYAR["y_max"]], [0, 0, 1]], np.float64)
        s = np.diag([w / KALIB_BOYUT[0], h / KALIB_BOYUT[1], 1.0])
        m = s @ np.linalg.inv(H_ZEMIN) @ g
        bw = int(round((AYAR["x_max"] - AYAR["x_min"]) * px))
        bh = int(round((AYAR["y_max"] - AYAR["y_min"]) * px))
        _BEV.update(key=key, m=m, size=(bw, bh))
    return _BEV["m"], _BEV["size"]


def kusbakisi(img):
    m, size = _bev_matrisi(img.shape[1], img.shape[0])
    bev = cv2.warpPerspective(img, m, size, flags=cv2.WARP_INVERSE_MAP | cv2.INTER_LINEAR,
                              borderMode=cv2.BORDER_CONSTANT, borderValue=0)
    gecerli = cv2.warpPerspective(np.full(img.shape[:2], 255, np.uint8), m, size,
                                  flags=cv2.WARP_INVERSE_MAP | cv2.INTER_NEAREST)
    return bev, gecerli


def bant_maskesi(bev, gecerli):
    px = AYAR["px_cm"]
    hls = cv2.cvtColor(bev, cv2.COLOR_BGR2HLS)
    light = hls[:, :, 1]
    b = bev.astype(np.int16)
    spread = (b.max(2) - b.min(2)).astype(np.int16)
    k = max(3, int(AYAR["tophat_cm"] * px) | 1)
    th = cv2.morphologyEx(light, cv2.MORPH_TOPHAT, cv2.getStructuringElement(cv2.MORPH_RECT, (k, 1)))
    m = ((th > AYAR["parlaklik_esik"]) & (spread < AYAR["doygunluk_max"])).astype(np.uint8) * 255
    # gecerli alanin kenarlari (siyah dolgu siniri) yanlis kenar olusturmasin
    m &= cv2.erode(gecerli, np.ones((5, 5), np.uint8))
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    return m


def _x_cm(col):
    return AYAR["x_min"] + col / AYAR["px_cm"]


def _col(x_cm):
    return (x_cm - AYAR["x_min"]) * AYAR["px_cm"]


def _y_cm(row):
    return AYAR["y_max"] - row / AYAR["px_cm"]


def _parcalar(dolu):
    """Mantiksal dizideki ardisik True bolgeleri (bas, son)."""
    parcalar, bas = [], None
    for j, d in enumerate(dolu):
        if d and bas is None:
            bas = j
        if (not d or j == len(dolu) - 1) and bas is not None:
            parcalar.append((bas, j if d else j - 1))
            bas = None
    return parcalar


def _satir_genisligi_cm(pencere):
    """Bandin satir satir yatay kalinligi (ortanca). Egik bant da ince sayilir."""
    gen = []
    for row in pencere:
        nz = np.flatnonzero(row)
        if len(nz):
            gen.append(nz[-1] - nz[0] + 1)
    return (float(np.median(gen)) / AYAR["px_cm"]) if gen else 0.0


def _cizgi_izle(m, x0_cm, arama_yari_cm):
    """En alttan yukari kayan pencereyle bir cizgiyi izler. Donus: (ys, xs) cm ya da None."""
    h, w = m.shape
    nwin = AYAR["pencere_sayisi"]
    wh = h // nwin
    px = AYAR["px_cm"]
    x = _col(x0_cm)
    dx = 0.0                                   # son iki pencere arasi kayma (egik cizgi icin)
    yari = int(arama_yari_cm * px)
    ys, xs = [], []
    bos = 0
    for i in range(nwin):
        y1, y2 = h - (i + 1) * wh, h - i * wh
        tahmin = x + dx
        c1, c2 = max(0, int(tahmin) - yari), min(w, int(tahmin) + yari)
        if c2 <= c1:
            break
        pencere = m[y1:y2, c1:c2]
        yy, xx = np.nonzero(pencere)
        bulundu = False
        if len(xx) >= AYAR["min_piksel"]:
            hist = np.convolve(np.bincount(xx, minlength=c2 - c1).astype(np.float32), np.ones(5), "same")
            parcalar = _parcalar(hist > 0)
            if parcalar:
                hedef = tahmin - c1
                p = min(parcalar, key=lambda ab: abs((ab[0] + ab[1]) / 2 - hedef))
                sec = (xx >= p[0]) & (xx <= p[1])
                if np.count_nonzero(sec) >= AYAR["min_piksel"]:
                    alt = pencere[:, p[0]:p[1] + 1]
                    if _satir_genisligi_cm(alt) <= AYAR["bant_max_cm"]:
                        xm = float((xx[sec] + c1).mean())
                        ys += list(_y_cm(yy[sec] + y1))
                        xs += list(_x_cm(xx[sec] + c1))
                        if i > 0 and bos == 0:
                            dx = 0.5 * dx + 0.5 * (xm - x)
                        x = xm
                        yari = int(AYAR["pencere_yari_cm"] * px)
                        bos = 0
                        bulundu = True
        if not bulundu:
            x = tahmin
            bos += 1
            if bos >= 3 and ys:
                break
    if not ys:
        return None
    ys, xs = np.asarray(ys), np.asarray(xs)
    if np.ptp(ys) < AYAR["min_boy_cm"]:
        return None
    return ys, xs


def _uydur(ys, xs):
    """x = f(y) (cm). Kisa cizgide dogru, uzunda 2. derece."""
    derece = 2 if np.ptp(ys) > 60 else 1
    return np.polyfit(ys, xs, derece)


def _x_at(f, y):
    return float(np.polyval(f, y))


def _egim_at(f, y):
    return float(np.polyval(np.polyder(f), y))


def _konum_uygun(f):
    """Cizgi en altta aracin tam onunde degilse (parlama degilse) True."""
    return abs(_x_at(f, AYAR["y_min"])) >= AYAR["orta_yasak_cm"]


def _iz(m, x0_cm, arama_yari_cm, orta_kontrol=True):
    """_cizgi_izle + uydurma + konum kontrolu. Donus: (f, iz) ya da None.
    orta_kontrol=False: zaten takip edilen cizgi (serit degistirirken aracin altindan gecer,
    parlama sayilmamali; 26 Kasim pist: kontrol yuzunden serit degisiminde serit kayboluyordu)."""
    iz = _cizgi_izle(m, x0_cm, arama_yari_cm)
    if iz is None:
        return None
    f = _uydur(*iz)
    return (f, iz) if (not orta_kontrol or _konum_uygun(f)) else None


def _adaylar(m):
    """En alt bolgede bant olabilecek sutunlar (cm), en guclu once."""
    h, w = m.shape
    alt = m[int(h * 0.55):, :]
    hist = alt.sum(0).astype(np.float32) / 255.0
    hist = np.convolve(hist, np.ones(7) / 7.0, "same")
    adaylar = []
    hist = hist.copy()
    ayir = int(18 * AYAR["px_cm"])
    for _ in range(5):
        p = int(np.argmax(hist))
        if hist[p] < 6:
            break
        adaylar.append(_x_cm(p))
        hist[max(0, p - ayir):p + ayir] = 0
    return adaylar


class SeritTakip:
    def __init__(self):
        # Arac serit degistirirken (karar: AVOID_OBSTACLE) True. O zaman aracin altindan gecen
        # cizgi parlama sayilmaz. Diger zamanlarda tam ondeki cizgi her zaman elenir (parlama).
        self.serit_degisimi = False
        self.sifirla()

    def sifirla(self):
        self.sol = None          # takip edilen sol cizginin en alttaki x'i (cm)
        self.sag = None
        self.genislik = AYAR["serit_cm"]
        self.kayip = 0
        self.son = None          # son kabul edilen (merkez_cm, aci)
        self.red = 0

    # --- ilk bulma ---
    def _cift_sec(self, m):
        adaylar = _adaylar(m)
        izler = []
        for x in adaylar:
            z = _iz(m, x, AYAR["takip_yari_cm"], orta_kontrol=not self.serit_degisimi)
            if z is not None:
                izler.append(z)
        if not izler:
            return None, None
        yb = AYAR["bakis_cm"]
        en_iyi, skor = None, None
        for i in range(len(izler)):
            for j in range(len(izler)):
                if i == j:
                    continue
                fl, fr = izler[i][0], izler[j][0]
                xl, xr = _x_at(fl, yb), _x_at(fr, yb)
                g = xr - xl
                if not (AYAR["genislik_min_cm"] <= g <= AYAR["genislik_max_cm"]):
                    continue
                if not (xl < 0 < xr):
                    continue                           # arac iki cizginin arasinda olmali
                s = abs(g - self.genislik) + 0.5 * abs((xl + xr) / 2)
                if skor is None or s < skor:
                    en_iyi, skor = (izler[i], izler[j]), s
        if en_iyi:
            return en_iyi                              # genisligi tutan cift: ortadaki cizgi de olabilir
        # cift yok: araca en yakin tek cizgi, tarafi konumundan. Tek basina aracin tam onundeki
        # "cizgi" parlama olabilir, elenir.
        izler = [z for z in izler if _konum_uygun(z[0])]
        if not izler:
            return None, None
        tek = min(izler, key=lambda z: abs(_x_at(z[0], yb)))
        return (tek, None) if _x_at(tek[0], yb) < 0 else (None, tek)

    # --- her kare ---
    def guncelle(self, m):
        yb = AYAR["bakis_cm"]
        sol = sag = None
        if self.sol is not None or self.sag is not None:
            if self.sol is not None:
                sol = _iz(m, self.sol, AYAR["takip_yari_cm"], orta_kontrol=not self.serit_degisimi)
            if self.sag is not None:
                sag = _iz(m, self.sag, AYAR["takip_yari_cm"], orta_kontrol=not self.serit_degisimi)
            # iki takip ayni cizgiye kaydiysa (cok yakin) uzak olani birak
            if sol and sag and abs(_x_at(sag[0], yb) - _x_at(sol[0], yb)) < AYAR["genislik_min_cm"]:
                if abs(_x_at(sol[0], yb) - (self.sol or 0)) <= abs(_x_at(sag[0], yb) - (self.sag or 0)):
                    sag = None
                else:
                    sol = None
            # takip edilen taraf kaybolduysa, diger tarafin bir serit otesinde ara
            if sol and not sag:
                tahmin = _x_at(sol[0], AYAR["y_min"]) + self.genislik
                sag = _iz(m, tahmin, AYAR["takip_yari_cm"])
            elif sag and not sol:
                tahmin = _x_at(sag[0], AYAR["y_min"]) - self.genislik
                sol = _iz(m, tahmin, AYAR["takip_yari_cm"])
            if sol and sag:
                g = _x_at(sag[0], yb) - _x_at(sol[0], yb)
                if not (AYAR["genislik_min_cm"] <= g <= AYAR["genislik_max_cm"]):
                    # genislik uymuyor: onceki konumuna daha yakin olan cizgiyi tut
                    ds = abs(_x_at(sol[0], AYAR["y_min"]) - self.sol) if self.sol is not None else 1e9
                    dr = abs(_x_at(sag[0], AYAR["y_min"]) - self.sag) if self.sag is not None else 1e9
                    if ds <= dr:
                        sag = None
                    else:
                        sol = None
        else:
            sol, sag = self._cift_sec(m)

        if not sol and not sag:
            self.kayip += 1
            if self.kayip > AYAR["unut_kare"]:
                self.sifirla()
            return None
        self.kayip = 0

        if sol and sag:
            xl, xr = _x_at(sol[0], yb), _x_at(sag[0], yb)
            merkez = (xl + xr) / 2
            egim = (_egim_at(sol[0], yb) + _egim_at(sag[0], yb)) / 2
            self.genislik = 0.8 * self.genislik + 0.2 * (xr - xl)
            n = 2
        elif sol:
            merkez = _x_at(sol[0], yb) + self.genislik / 2
            egim = _egim_at(sol[0], yb)
            n = 1
        else:
            merkez = _x_at(sag[0], yb) - self.genislik / 2
            egim = _egim_at(sag[0], yb)
            n = 1

        # takip konumlarini guncelle (en alttaki x); kaybolan taraf, digerinden tahmin
        y0 = AYAR["y_min"]
        self.sol = _x_at(sol[0], y0) if sol else (_x_at(sag[0], y0) - self.genislik)
        self.sag = _x_at(sag[0], y0) if sag else (_x_at(sol[0], y0) + self.genislik)
        self._son_cizgiler = (sol, sag)
        return merkez, math.atan(egim), n


_TAKIP = SeritTakip()


def sifirla():
    _TAKIP.sifirla()


def serit_degisimi(acik):
    """lane_node karar motorunun modunu dinler; AVOID_OBSTACLE iken True verir."""
    _TAKIP.serit_degisimi = bool(acik)


def olc(img, takip=None):
    """BGR goruntu -> (sapma_m, aci_rad, cizgi_sayisi) ya da (0, 0, 0)."""
    t = takip or _TAKIP
    if img is None:
        return 0.0, 0.0, 0
    if img.ndim == 3 and img.shape[2] == 4:
        img = img[:, :, :3]
    bev, gecerli = kusbakisi(np.ascontiguousarray(img))
    t._son_bev = (bev, gecerli)
    m = bant_maskesi(bev, gecerli)
    t._son_maske = m
    r = t.guncelle(m)
    if r is None:
        return 0.0, 0.0, 0
    merkez, aci, n = r
    if abs(merkez) > AYAR["max_merkez_cm"]:
        t.sifirla()
        return 0.0, 0.0, 0
    # tek karelik buyuk sicrama: birkac kare reddet (gercekse sonra kabul edilir)
    if t.son is not None and abs(merkez - t.son[0]) > AYAR["max_sicrama_cm"]:
        t.red += 1
        if t.red <= AYAR["max_red"]:
            m_eski, a_eski, n_eski = t.son
            return _cikis(m_eski, a_eski, n_eski)
    t.red = 0
    t.son = (merkez, aci, n)
    return _cikis(merkez, aci, n)


def bozuk_oran(takip=None):
    """Son olc() karesinde kendi seridimizdeki koyu (bozuk yol) alanin orani, %.
    Serit hic bilinmiyorsa aracin onundeki bir serit genisligine bakar."""
    t = takip or _TAKIP
    son = getattr(t, "_son_bev", None)
    if son is None:
        return 0.0
    bev, gecerli = son
    gray = cv2.cvtColor(bev, cv2.COLOR_BGR2GRAY)
    h, w = gray.shape
    yari = AYAR["serit_cm"] / 2
    sol = t.sol if t.sol is not None else -yari
    sag = t.sag if t.sag is not None else yari
    c1, c2 = int(max(0, _col(sol + 8))), int(min(w, _col(sag - 8)))
    r1 = int(max(0, (AYAR["y_max"] - (AYAR["y_min"] + AYAR["bozuk_bakis_cm"])) * AYAR["px_cm"]))
    if c2 <= c1:
        return 0.0
    bolge = cv2.erode(gecerli, np.ones((7, 7), np.uint8))[r1:, c1:c2] > 0
    if np.count_nonzero(bolge) < 200:
        return 0.0
    g = gray[r1:, c1:c2]
    med = float(np.median(g[bolge]))
    koyu = bolge & (g < AYAR["bozuk_koyu"] * med)
    return 100.0 * np.count_nonzero(koyu) / np.count_nonzero(bolge)


def sag_serit_var(takip=None):
    """Son karede kendi seridimizin sag cizgisinin sagında ikinci bir cizgi (3. serit) var mi."""
    t = takip or _TAKIP
    m = getattr(t, "_son_maske", None)
    if m is None or t.sag is None:
        return False
    # 3. seridin dis cizgisi bir serit genisligi saginda aranir (dar pencere: sag cizgiye yakin
    # catal/parca secilmesin). Cizgi uzakta baslayip capraz gelebilir; en alta uzatilmis konumu kontrol edilir.
    # 27 Kasim (Sevval, 26 Kasim 18:27 kaydi): bozuk yolun oldugu yerde dis cizgi kusbakisinda
    # sag cizginin ~30-40 cm sagindaydi ve en altta yan seridin capraz girisi sag cizgiye
    # yaklasiyordu. Eski kontrol sag + serit_cm (~65 cm) +-14 cm'de arayip mesafeyi en altta
    # (y_min) olctugu icin hic bulamiyordu. Simdi: pencere min..max araliginda kaydirilarak
    # aranir; mesafe, bulunan noktalarla ayni yukseklikteki sag cizgiye gore (ortanca) olculur.
    cizgiler = getattr(t, "_son_cizgiler", (None, None))
    sag_f = cizgiler[1][0] if cizgiler and cizgiler[1] is not None else None
    bas, son = AYAR["sag_serit_min_cm"], AYAR["sag_serit_max_cm"]
    yari = AYAR["takip_yari_cm"]
    x = bas + yari
    while x - yari < son:
        iz = _cizgi_izle(m, t.sag + x, yari)
        if iz is not None:
            ys, xs = iz
            if sag_f is not None:
                fark = float(np.median(xs - np.polyval(sag_f, ys)))
            else:
                fark = _x_at(_uydur(*iz), AYAR["y_min"]) - t.sag
            if bas <= fark <= son:
                return True
        x += yari
    return False


class BozukYol:
    """Ust uste bozuk_kare kare bozuk_esik'i asarsa True. Tek karelik golge/el tetiklemez."""

    def __init__(self):
        self.say = 0

    def guncelle(self, oran):
        self.say = self.say + 1 if oran >= AYAR["bozuk_esik"] else 0
        return self.say >= AYAR["bozuk_kare"]


class Onay:
    """Ust uste n kare True gelince True (sag serit var mi gibi kararlar icin)."""

    def __init__(self, n=None):
        self.n = n
        self.say = 0

    def guncelle(self, deger):
        self.say = self.say + 1 if deger else 0
        return self.say >= (self.n or AYAR["bozuk_kare"])


def _cikis(merkez_cm, aci, n):
    ham = -merkez_cm                                   # (+) arac merkezin sagında
    lat = float(np.polyval(DUZELTME, ham)) / 100.0
    return lat, float(aci), int(n)


def ciz(img, takip=None):
    """Hata ayiklama: kusbakisi goruntu + maske + bulunan cizgiler."""
    t = takip or _TAKIP
    bev, gecerli = kusbakisi(img)
    m = bant_maskesi(bev, gecerli)
    out = bev.copy()
    out[m > 0] = (0, 0, 255)
    cizgiler = getattr(t, "_son_cizgiler", (None, None))
    renk = [(0, 255, 0), (255, 128, 0)]
    for c, r in zip(cizgiler, renk):
        if c is None:
            continue
        ys = np.linspace(AYAR["y_min"], AYAR["y_max"], 40)
        pts = np.stack([_col(np.polyval(c[0], ys)), (AYAR["y_max"] - ys) * AYAR["px_cm"]], 1)
        cv2.polylines(out, [pts.astype(np.int32)], False, r, 2)
    yb = (AYAR["y_max"] - AYAR["bakis_cm"]) * AYAR["px_cm"]
    cv2.line(out, (0, int(yb)), (out.shape[1], int(yb)), (255, 255, 255), 1)
    cv2.line(out, (int(_col(0)), 0), (int(_col(0)), out.shape[0]), (200, 200, 200), 1)
    return out
