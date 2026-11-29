# AutoTrack AI – SRS Denetimi ve Düzeltmeler (25 Kasım 2026)

Hazırlayan: Meryem Esma Eröz (WP1/WP8). Kaynak: SRS (FR-01…FR-29, NFR-01…NFR-09), 23 Kasım pist kayıtları
(`2026-11-23_1849_test` bag, 6 kamera karesi), 24 Kasım sürüş analizi, kodun 25 Kasım `main` hali.

Durum: **Hazır** = kodda var ve test edildi · **Kısmen** = çalışıyor ama eksik/ölçülmedi · **Eksik** = yok.

## 1. Bu dalda (esma/tam-duzeltme) yapılanlar

| Sorun (kaynak) | Kök neden | Düzeltme | Dosya |
|---|---|---|---|
| 2. virajda tek çizgi kalınca araç sola kırdı (23 Kas, 1/3) | Eski bulucu tek çizgide çizginin hangi taraf olduğunu bilmiyordu | **Kuşbakışı şerit takipçisi**: sol ve sağ çizgi ayrı ayrı izlenir, kaybolan taraf diğerinden bir şerit genişliği ötede aranır | `src/perception/serit_kusbakisi.py` (yeni) |
| Zebrada şerit kayboldu (23 Kas) | Zebra şeritleri çizgi sanıldı | Kuşbakışında zebra yatay bant; satır satır bant kalınlığı kontrolüyle elenir | aynı |
| Zemin lekeleri çizgi sanıldı (kare2) | Görüntü uzayında maske | Kuşbakışında bant 5,5 cm sabit kalınlıkta; geniş leke elenir | aynı |
| Yan şerit başında yanlış çift (kare3) | — | Araç iki çizginin arasında olmalı + genişlik 50–82 cm + takip edilen genişliğe en yakın çift | aynı |
| Şerit genişliği 67,5 cm yazıyordu | 23 Kas pist yeniden yapıldı: 65 cm | `lane.serit_cm: 65`, `obstacle.serit_en_m: 0.64` | `configs/autotrack.yaml` |
| Şerit kodu yavaş (38 ms/kare) | — | Kuşbakışı 10 ms/kare (NFR-02) | — |
| Zikzak, direksiyon 0 ↔ −0,3 (24 Kas) | Tek karelik şerit kaybında PID 0 döndürüp sıfırlanıyordu; türev sıçraması | `hold_lost`, `d_jump`, `d_tau`, `d_max` | `src/control/pid_controller.py` |
| 2. viraj (sağ) sapma 23–34 cm (simülasyon) | Sadece yanal hata; viraj geç görülüyor | `HEADING_GAIN: 0.3`, `Kp 1.2`, `Kd 0.2` → sapma 10 cm, zıplama 0–1 | yaml |
| Hız sınırlayıcı açılmadı (24 Kas 21:07) | Tam sayı parametre `.double_value` ile 0 okunuyordu; hata sessizdi | `parse_max_speed`, açılış/izleme logları, hata olursa 0 yayınlar | `src/control/speed_limiter_*.py` |
| **Sollama hiç yoktu** (FR-23, `ENABLE_AVOID: false`) | Yan şeride geçiş manevrası yazılmamıştı | Durum makinesinde sollama evreleri + hedef şeridi kaydırma (`lane_offset.py`) + yeniden kilitlenme | `state_machine.py`, `decision_core.py`, `src/control/lane_offset.py` |
| Yan şerit kontrolü SOLA bakıyordu | Pistte yan şerit SAĞDA | `yan_taraf: sag`, araç yayına göre kaydırıldı | `src/perception/engel_tespiti.py` |
| Engel koridoru dingil 0,25 ile bükülüyordu | Ölçüm 0,35 m | `teker_arasi_m: 0.35` | aynı |
| Engel ayarları koda gömülüydü (NFR-06) | — | `obstacle:` yaml bölümü, `ayarla()` | `obstacle_node.py` |
| Eski bulucu filtre 0,05/5 (main) ≠ Jetson 0,08/3 | Jetson'daki çalışan ayar main'e girmemişti | 0,08 / 3 | `serit_algilama.py` |
| `test_config` yeni PID anahtarlarında kırılıyordu | — | Güncellendi + lane/obstacle/lane_offset/yön tutarlılığı testleri | `src/common/test_config.py` |

Testler: **185 test geçiyor** (`src/common` 20, `src/control` 62, `src/decision` 67, `src/perception` 35, `tests` 1).
Yeni testler: kuşbakışı (sentetik perspektif sahneler + 5 gerçek pist karesi), engel (sentetik LiDAR), sollama kapalı döngü
(gerçek PID + durum makinesi + kaydırma + yeniden kilitlenme), lane_offset, PID zikzak, hız sınırlayıcı.

Gerçek veriyle doğrulama: 23 Kasım bag'indeki 13 646 LiDAR taraması yeni engel koduyla yeniden oynatıldı. 800 sn otonom
sürüşte sollamanın tetikleneceği 8 an var; hepsi şeritteki dar cisimler (kutu testleri, 20–30 cm). Duvar tetiklemedi.

## 2. Gereksinim tablosu

| ID | Gereksinim | Durum | Not / kalan iş |
|---|---|---|---|
| FR-01 | Donanım envanteri | Hazır | `docs/hardware.md` |
| FR-02 | Joystick sürüş, kalibre | Hazır | |
| FR-03 | Duran başlangıç, manuel devralma | Hazır | LB her şeyi ezer; DS Enable/Disable |
| FR-04 | Köprü çıkış/iniş | **Eksik** | Rampa çizildi (DXF), henüz yapılmadı/test edilmedi. Hız 0,20'de motor duruyor olabilir: rampada `SPEED_SLOW` denenecek |
| FR-05 | Pist | Kısmen | Yan şerit 3 m → **en az 3,5 m (tercihen 5 m)**; kutu yan şerit başından ≥1,2 m içeride. Park cebi, kavşak yok |
| FR-06 | Şerit tespiti, yanal + açı hatası | Hazır (yeni) | Perşembe pistte doğrulanacak |
| FR-07 | PID ile şeritte kalma | Kısmen | Yeni ayarlar simülasyonda iyi; pistte 2. viraj 3/3 hedef |
| FR-08 | Hasarlı yol | Kısmen | Hasarlı yol bölgesi sollama bölgesiyle aynı; LiDAR (18 cm) alçak çıtaları görmez, sollamayı kutu tetikler. Hasarlı yola özel yavaşlama yok |
| FR-09 | Şerit kaybında yavaşla, ara | Kısmen | 0,5 sn yavaşla, 1,5 sn dur. "Arama" yok (durmak güvenli) |
| FR-10 | 7 levha sınıfı | **Eksik** | Modelde 7 sınıf var ama LEFT, RIGHT, PARKING, ROAD WORK yok (`configs/classes.txt`). Veri + eğitim gerekiyor (Betül); karar motoru isimleri hazır |
| FR-11 | Işık durumları | Kısmen | Ekrandaki kırmızı ışık tanınmadı (23 Kas). Gerçek ışık/tablet ile veri |
| FR-12 | Yaya | Kısmen | Sınıf var, pistte test edilmedi |
| FR-13 | Veri seti | Kısmen | Yeni sınıflar için toplanacak |
| FR-14 | N kare doğrulama | Hazır | `confirm_frames: 3`, ışık 5 |
| FR-15 | Durum makinesi | Hazır | |
| FR-16 | Kırmızıda dur, yeşilde devam | Kısmen | Mantık hazır; tanıma eksik (FR-11) |
| FR-17 | STOP'ta bekle, devam | Hazır | 23 Kas: 1,5 m'den gördü, durdu |
| FR-18 | Dönüş levhası → kavşakta dön | **Eksik** | Kavşak bilgisini (`/autotrack/intersection`) yayınlayan düğüm yok; U pistte kavşak yok. Levha sınıfları da yok |
| FR-19 | Hız: geometri + hız levhası | Hazır | Viraj yavaşlatma + hız levhası |
| FR-20 | Yaya geçidi | Kısmen | Levha/yaya ile yavaşla-dur hazır; zebra artık şeridi bozmuyor |
| FR-21 | Park | **Eksik** | Levhadan sonra 3 sn yavaş gidip duruyor; park cebi yok, sınıf yok |
| FR-22 | Önde engel, dur | Hazır | 0,50 m (LiDAR) = tampona ~32 cm |
| FR-23 | Sollama | Hazır (yeni) | Simülasyonda geçiyor; **Perşembe ilk pist testi** |
| FR-24 | Yol çalışması etrafından dolaş | Kısmen | Levha sınıfı yok; koniler LiDAR'a görünüyorsa sollama ile dolaşır |
| FR-25 | Hareketli engel | Hazır (Could) | Engel yaklaşınca yavaşla/dur |
| FR-26 | Telemetri | Hazır | Hız, direksiyon, tespit, durum, FPS, gecikme |
| FR-27 | Debug ekranı | Hazır | Driver Station (kopma sorunu: kamera 10 fps/640'a indirildi) |
| FR-28 | Kayıt tekrar oynatma | Kısmen | rosbag var; kamera kaydı her sürüşte açılmalı |
| FR-29 | Tam parkur | **Eksik** | 4 Aralık hedef |
| NFR-01 | Jetson'da çıkarım | Hazır | |
| NFR-02 | ≥15 FPS | Hazır | Şerit 10 ms/kare; taniyıcı 15 Hz |
| NFR-03 | TensorRT | Kısmen | `.engine` kullanılıyor; PyTorch vs TensorRT raporu yok (Betül) |
| NFR-04 | Yazılım hız sınırı | Hazır | 0,6 m/s |
| NFR-05 | Bağlantı koparsa otonom devam | Hazır | `start_autotrack.sh` (setsid) |
| NFR-06 | Sayılar config'te | Hazır | lane/obstacle/lane_offset bölümleri eklendi |
| NFR-07 | Modüler düğümler | Hazır | |
| NFR-08 | GitHub | Hazır | |
| NFR-09 | Tekrarlı ölçüm | Kısmen | Test tablosu var; görev başına başarı oranı Perşembe'den itibaren |

## 3. Perşembe (26 Kasım) pist sırası

Önce Jetson'da: `git fetch && git checkout esma/tam-duzeltme`, sonra her zamanki açılış. Log'da şunları gör:
`Serit yontemi: kusbakisi`, `Engel ayarlari: yan serit sag`, `Ilk /drive yayinlandi`.

1. **Şerit (araç havada değil, elle itilerek):** `ros2 topic echo /lane_error` — şerit ortasında x≈0, aracı 10 cm sola it → x≈+0,10
   (şerit ortası sağda). 2. viraja elle sok: y (açı) **artı** olmalı. Zebra üstünde z=2 kalmalı.
2. **Düz + virajlar, 3 tur** (Kp 1,2 / Kd 0,2 / heading 0,3). Her tur: 1. viraj, 2. viraj, zebra geçti mi.
   Zikzak olursa: `ros2 param set /decision_node heading_gain 0.2`, sonra Kd 0,3.
   Dışa açılırsa: `heading_gain 0.4`. Hiç düzelmezse `heading_gain 0` + `Kp 1.5 Kd 0.1` (eski).
3. **Sollama:** yan şeridi en az 3,5 m yap, kutuyu yan şerit başından ≥1,2 m içeriye, kendi şeridin ortasına koy.
   Önce yan şeride ikinci bir kutu koy → araç kutunun önünde **durmalı** (yan şerit dolu). Sonra kaldır → geçmeli,
   geri dönmeli. Geç dönüyorsa `AVOID_PASS_M`'i azalt, kutuya sürtüyorsa artır; erken başlıyorsa `AVOID_START_M`.
   Sorun çıkarsa `ENABLE_AVOID: false` (eski davranış: kutuda durur).
4. **Ölç:** LiDAR–tampon mesafesi (hesap 18 cm) → `obstacle.x_min_m` ve `OBST_STOP_ENTER` kontrolü.
5. Her denemede `ros2 bag record` (kamera dahil) — sonraki analiz için.

Yeni şerit kodunda sorun çıkarsa tek satırla eskiye dönülür: `lane.yontem: eski`.
