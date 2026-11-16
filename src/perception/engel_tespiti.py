"""AutoTrack AI - LiDAR ile engel tespiti (FR-22) ve yan serit kontrolu (FR-23)
Hazirlayan: Sevval Boyraz

obstacle_node.py icin fonksiyon: engel_bul(scan)
"""
import math
import numpy as np

# --- Ayarlar (NFR-06: koda gomulu degil, burada) ---
ON_ACI_RAD      = math.pi  # Aracin onu LiDAR'in hangi acisinda. Kayda gore 180 derece (LiDAR ters takili / TF yanlis).
MIN_MESAFE_M    = 0.20     # Bundan yakin noktalar aracin kendi govdesi sayilir ve atilir
MAX_BAKIS_M     = 3.0      # Onde bu kadar ileriye kadar bakilir
ARAC_YARI_EN_M  = 0.20     # Aracin yari genisligi + pay (on koridor genisligi = 2 * bu)
SERIT_EN_M      = 0.675    # Serit genisligi (serit_algilama.py LANE_M ile ayni, 12 Kasim olcumu)
YAN_ARKA_M      = -0.30    # Yan serit kontrolu: aracin bu kadar arkasindan...
YAN_ON_M        = 1.50     # ...bu kadar onune kadar
MIN_NOKTA       = 3        # Bir seyi engel saymak icin gereken en az nokta sayisi
YOK_MESAFE_M    = 10.0     # Onde engel yoksa dondurulecek deger


def _noktalar(ranges, angle_min, angle_increment):
    r = np.asarray(ranges, dtype=np.float32)
    a = angle_min + np.arange(len(r)) * angle_increment - ON_ACI_RAD   # arac eksenine cevir
    gecerli = np.isfinite(r) & (r > MIN_MESAFE_M)
    x = r * np.cos(a)   # (+) ileri
    y = r * np.sin(a)   # (+) sol
    return x, y, gecerli


def engel_bul(scan, angle_min=None, angle_increment=None):
    """LiDAR taramasindan on engeli ve yan seridi kontrol eder.

    Girdi : scan -> sensor_msgs/LaserScan mesaji
            (ya da scan=ranges listesi, angle_min, angle_increment ayri verilir)
    Cikti : (mesafe_m, guvenilir, yan_serit_bos)
            mesafe_m      : aracin onundeki en yakin engelin mesafesi (m). Onde bir sey yoksa 10.0
            guvenilir     : tarama on bolgede yeterince gecerli olcum iceriyorsa True
            yan_serit_bos : sol (sollama) seridinde arac yanindan 1,5 m onune kadar engel yoksa True
    """
    if angle_min is None:
        ranges, angle_min, angle_increment = scan.ranges, scan.angle_min, scan.angle_increment
    else:
        ranges = scan
    x, y, gecerli = _noktalar(ranges, angle_min, angle_increment)

    # Guvenilirlik: on +-45 derecelik bolgede olcumlerin en az yarisi gecerli mi
    aci = np.arctan2(y, x)
    on_bolge = np.abs(np.asarray(aci)) < math.radians(45)
    toplam_on = np.count_nonzero(on_bolge)
    guvenilir = toplam_on > 0 and np.count_nonzero(on_bolge & gecerli) >= 0.5 * toplam_on

    # On koridor: aracin genisligi kadar serit, MAX_BAKIS_M'e kadar
    koridor = gecerli & (x > 0) & (x < MAX_BAKIS_M) & (np.abs(y) < ARAC_YARI_EN_M)
    xs = np.sort(x[koridor])
    if len(xs) >= MIN_NOKTA:
        mesafe = float(xs[MIN_NOKTA - 1])   # tek bir gurultu noktasina kanmamak icin 3. en yakin nokta
    else:
        mesafe = YOK_MESAFE_M

    # Sol yan serit (Turkiye'de sollama soldan)
    yan = gecerli & (x > YAN_ARKA_M) & (x < YAN_ON_M) & (y > ARAC_YARI_EN_M) & (y < ARAC_YARI_EN_M + SERIT_EN_M)
    yan_serit_bos = int(np.count_nonzero(yan)) < MIN_NOKTA

    return mesafe, bool(guvenilir), bool(yan_serit_bos)
