# AutoTrack AI – Arayüz Belgesi (v0.5)

**Sorumlu:** Meryem Nur Koçak (WP7, NFR-07)  
**Tarih:** 16 Kasım 2026  
**Durum:** v0.5. Şevval ve Esma'nın cevaplarıyla açık sorular kapatıldı. Kalan tek açık konu kavşak bilgisi (FR-18).  

Bu belge, araçtaki parçaların birbirine **hangi kanaldan, hangi bilgiyi, hangi birimle** gönderdiğini anlatır. Herkes kodunu bu belgeye göre yazar. Bir kanalın adı veya içeriği değişecekse önce bu belge güncellenir.

## v0.3'ten bu yana değişenler

- **Şerit açısı artık radyan** (`heading_error_rad`), Şevval'in önerisiyle. Engel bağlantısı LiDAR açılarını da radyan olarak veriyor. İşaret kararı kesinleşti: `-sapma` sadece Şevval'in kutusunda (Esma onayladı).
- **Ayar dosyası (NFR-06):** Bütün sayılar `configs/autotrack.yaml`'da (bölüm 7).
- **Aracı dosyalar (NFR-07):** Şevval için `src/perception/lane_node.py` ve `obstacle_node.py`, Meryem Betül için `src/perception/detector_node.py` (bölüm 8).
- **Yeni modlar:** `TURN` (FR-18), `PARK` (FR-21), `ROAD_WORK` (FR-24).
- **Yeni kanal:** `/autotrack/intersection` (kavşak bilgisi, Şevval, 3.10).
- **Telemetri:** FPS ve gecikme sütunları eklendi (FR-26).
- **Bağlantı kopsa da çalışan başlatma (NFR-05):** `scripts/start_autotrack.sh` (bölüm 6).

## v0.2 → v0.3 değişenler

- `/lane_error` ve `/autotrack/obstacle` için **geçici mesaj türü** belirlendi: `geometry_msgs/msg/Vector3` (3.1 ve 3.3). Karar düğümü şu an bunu dinliyor. Şevval onaylarsa kalıcı olur.
- Joystick tuşları belgeye eklendi (3.7).
- Yeni kanal: `/autotrack/reasons` (karar düğümünün sebepleri, 3.4).
- Karar düğümünün güvenlik kuralları (3.8) ve telemetri dosyası (3.9) eklendi.
- Başlatma dosyası: `launch/autotrack.launch.py` (bölüm 6).

## v0.1 → v0.2 değişenler

- Komut zinciri kesinleşti: `/drive_nav` yok; hız sınırlayıcı öncelik seçicinin otonom girişi olan `/drive`'a yazıyor (Esma, PR #1).
- Şerit kodu olarak Şevval'in `serit_algilama.py`'si seçildi; ortak birim **metre**.
- Tespit kanalı, mesaj türü ve sınıf adları kesinleşti (Meryem Betül).
- 3 karelik doğrulama filtresi sadece tanıyıcıda olacak.

---

## 1. Genel akış

```
Kamera ──► Şerit düğümü (Şevval) ──────────► /lane_error ───────────┐
   │                                                                │
   └────► Tanıyıcı (Meryem Betül) ─────────► /autotrack/detections ─┤
                                                                    │
LiDAR ───► Engel düğümü (Şevval) ──────────► /autotrack/obstacle ───┤
                                                                    ▼
Joystick ─► /joy ──────────────────────────────────► KARAR DÜĞÜMÜ (Meryem Nur)
                                                       │  (Esma'nın PID'ini kullanır)
                                                       ▼
                                                   /drive_raw
                                                       ▼
                                          Hız sınırlayıcı (Esma)
                                                       ▼
                                                     /drive        (öncelik 10)
                                                       ▼
Joystick sürüş komutu /teleop (öncelik 100) ──► Öncelik seçici (ackermann_mux, hazır)
                                                       ▼
                                                 /ackermann_cmd
                                                       ▼
                                          Motor sürücüsü (VESC, hazır)
```

Telemetri düğümü (Meryem Nur) bütün kanalları dinler ve kaydeder.

---

## 2. Hazır kanallar (OpenZeka sistemi)

Kaynak: `test_01` kaydının `metadata.yaml` dosyası. Hızlar bu kayıtta ölçülen değerlerdir.

| Kanal | Mesaj türü | Ne taşıyor | Kayıtta ölçülen hız |
|---|---|---|---|
| `/zed2/zed_node/rgb/image_rect_color` | `sensor_msgs/msg/Image` | Kamera görüntüsü (sıkıştırılmamış, ~1,8 MB) | 10 Hz kayda girdi |
| `/zed2/zed_node/rgb/camera_info` | `sensor_msgs/msg/CameraInfo` | Kameranın ayar bilgisi | 19 Hz |
| `/odom` | `nav_msgs/msg/Odometry` | Aracın konumu ve ölçülen hızı | 31 Hz |
| `/sensors/core` | `vesc_msgs/msg/VescStateStamped` | Motor sürücüsünün durumu | 31 Hz |
| `/joy` | `sensor_msgs/msg/Joy` | Joystick tuşları ve çubukları | 22 Hz |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | Parçaların birbirine göre konumu | 94 Hz / 14 Hz |
| `/teleop` | `ackermann_msgs/msg/AckermannDriveStamped` | Joystick'in sürüş komutu, öncelik 100 (Esma'ya göre) | — |
| `/ackermann_cmd` | `ackermann_msgs/msg/AckermannDriveStamped` | Öncelik seçicinin çıkışı, motor sürücüsüne gider | — |

LiDAR kanalının adı henüz kayıtlarda görülmedi (muhtemelen `/scan`, `sensor_msgs/msg/LaserScan`).

---

## 3. Bizim kanallarımız

### 3.1 `/lane_error`: şerit bilgisi
- **Gönderen:** Şerit düğümü (Şevval Boyraz, WP2). Kod: `serit_algilama.py`
- **Dinleyen:** Karar düğümü, PID (Esma), telemetri
- **Beklenen hız:** Kamera hızında

| Alan | Birim | Açıklama |
|---|---|---|
| zaman damgası | — | Sonucun ait olduğu kamera karesinin zamanı |
| `lateral_error_m` | **metre** | Aracın şerit ortasından sapması. **Artı = şerit ortası aracın sağında** (PID bu kuralı kullanıyor) |
| `heading_error_rad` | radyan | Aracın şerit yönüne göre açısı |
| `line_count` | 0, 1 veya 2 | O karede bulunan çizgi sayısı |

- **Geçici mesaj türü:** `geometry_msgs/msg/Vector3`. Karar düğümü bunu dinliyor:

| Vector3 alanı | Anlamı |
|---|---|
| `x` | `lateral_error_m` (metre) |
| `y` | `heading_error_rad` (radyan) |
| `z` | `line_count` (0, 1, 2) |

  Vector3'te zaman damgası yok; karar düğümü mesajın geldiği anı kullanır. Şevval özel bir mesaj isterse sadece karar düğümündeki tek fonksiyon (`_lane_cb`) değişir.
- **KARAR (Şevval, 16 Kasım):** Vector3 türü uygun. `seridi_bul` artı sapmayı "araç merkezin sağında" olarak verir; işaret sadece `lane_node.py`'nin kutusunda çevrilir (Esma'nın onayı). Böylece kanalda artı = şerit ortası sağda.
- Çizgi sayısı 0 olunca PID direksiyonu düz (0 rad) döndürür ve hıza dokunmaz. Yavaşlatma ve durdurma karar düğümünün işidir.

### 3.2 `/autotrack/detections`: levha, ışık, yaya ✅
- **Gönderen:** Tanıyıcı (Meryem Betül Abdulrahman, WP3)
- **Dinleyen:** Karar düğümü, telemetri, debug ekranı
- **Mesaj türü:** `vision_msgs/msg/Detection2DArray` (ROS 2'nin hazır nesne tespiti mesajı)
- **Beklenen hız:** En fazla kamera hızı (~15 Hz), Jetson'da ölçülecek

Her tespitte (ROS 2 Foxy alan adlarıyla):

| Alan | Açıklama |
|---|---|
| `header.stamp` | Kameranın görüntüyü çektiği an |
| `results[0].id` | Sınıf adı (metin), ör. `"sign_stop"` |
| `results[0].score` | Emin olma oranı, 0–1 |
| `bbox.center.x`, `bbox.center.y` | Kutunun merkezi, piksel (görüntü 896×512, ZED) |
| `bbox.size_x`, `bbox.size_y` | Kutunun genişliği ve yüksekliği, piksel |

**Sınıflar (stage4 modeli, Roboflow alfabetik sırası):**

| ID | Ad |
|---|---|
| 0 | `light_green` |
| 1 | `light_red` |
| 2 | `light_yellow` |
| 3 | `pedestrian` |
| 4 | `sign_parking` |
| 5 | `sign_pedestrian_crossing` |
| 6 | `sign_road_work` |
| 7 | `sign_speed_20` |
| 8 | `sign_speed_30` |
| 9 | `sign_stop` |
| 10 | `sign_turn_left` |
| 11 | `sign_turn_right` |

`sign_speed_limit` stage4'te kaldırıldı; yerine `sign_speed_20` ve `sign_speed_30` var.
ID'ler yeni sınıf eklenince kayar; kod sınıfı her zaman **ada** göre kontrol etmeli.

**Kurallar:**
- Karar düğümü sınıfı **ada** göre kontrol eder, ID'ye göre değil.
- Bir nesne ancak **3 kare üst üste** görülünce yayınlanır. Bu filtre **sadece tanıyıcıda** vardır; karar düğümünde ikinci bir filtre yoktur.
- Hız levhası iki sınıftır: `sign_speed_20` ve `sign_speed_30`. Karar motoru hangi hızın uygulanacağını sınıf adından okur.
- **Mesafe bilgisi yoktur.** Karar düğümü "yakın mı" sorusunu kutunun büyüklüğünden ve konumundan çıkarır.
- Yaya için model sadece "yaya var" der. Pistin kenarında yürüyen insanlar da yaya olarak görülebilir.

### 3.3 `/autotrack/obstacle`: öndeki engel
- **Gönderen:** Engel düğümü (Şevval Boyraz, WP5)
- **Dinleyen:** Karar düğümü, telemetri

| Alan | Birim | Açıklama |
|---|---|---|
| zaman damgası | — | LiDAR taramasının zamanı |
| `front_distance_m` | metre | Şeritteki en yakın engelin mesafesi |
| `valid` | evet/hayır | Ölçüm güvenilir mi |
| `side_lane_free` | evet/hayır | Sollama için yan şerit boş mu |

- **Önemli:** LiDAR, aracın kendi parçalarını yaklaşık 0,35 m'de görüyor. Bu ölçümler engel düğümünde filtrelenir.
- **Geçici mesaj türü:** `geometry_msgs/msg/Vector3`:

| Vector3 alanı | Anlamı |
|---|---|
| `x` | `front_distance_m` (metre) |
| `y` | `valid`: 1 = güvenilir, 0 = değil |
| `z` | `side_lane_free`: 1 = boş, 0 = dolu |

- **Kural:** Önde hiçbir şey yoksa büyük bir değer gönder (ör. 10.0), mesaj göndermeyi bırakma. Mesaj 0,5 sn gelmezse karar düğümü aracı **durdurur**.
- **KARAR (Şevval, 16 Kasım):** Vector3 türü uygun. LiDAR filtresi (yakın hayalet noktalar, ön açı) Şevval'in `engel_tespiti.py` dosyasında.
- **Araçta kontrol edilecek:** LiDAR aracın kendi parçalarını ~0,35 m'de görebiliyor, kod 0,20 m'den yakını atıyor. Önü boşken `x` 10.0 değil de 0,3–0,4 çıkarsa `MIN_MESAFE_M` yükseltilir (yoksa araç hiç kalkmaz).

### 3.4 `/autotrack/state`: aracın modu
- **Gönderen:** Karar düğümü (Meryem Nur)
- **Dinleyen:** Telemetri, debug ekranı
- **Mesaj türü:** `std_msgs/msg/String`
- **İçerik:** `DRIVE`, `SLOW_DOWN`, `STOP`, `AVOID_OBSTACLE`, `MANUAL_OVERRIDE`, `TURN`, `PARK`, `ROAD_WORK`
- **Ek kanal:** `/autotrack/reasons` (`std_msgs/msg/String`). Kararın sebepleri `; ` ile ayrılmış hâlde, ör. `kirmizi/sari isik; engel yaklasiyor`
- Saniyede 20 kez yayınlanır.

### 3.5 `/drive_raw`: karar düğümünün sürüş komutu ✅
- **Gönderen:** Karar düğümü (Meryem Nur)
- **Dinleyen:** Hız sınırlayıcı (Esma)
- **Mesaj türü:** `ackermann_msgs/msg/AckermannDriveStamped`
- `drive.speed`: m/s. Hızı karar düğümü belirler (0,5 / 0,25 / 0).
- `drive.steering_angle`: radyan, ±0,34 ile sınırlı. Direksiyonu Esma'nın PID'i belirler. **Eksi = sağa dönüş.**
- Hız ve açı **tek mesajda** gönderilir.

### 3.6 `/drive`: sınırlanmış komut ✅
- **Gönderen:** Hız sınırlayıcı (Esma)
- **Dinleyen:** Öncelik seçici (ackermann_mux), **öncelik 10**
- Sınırlayıcı sadece `drive.speed`'i `max_speed` ile kırpar, açıyı olduğu gibi geçirir. Başlatırken `max_speed:=0.6`. Başlatma dosyası bunu her zaman verir.

### 3.7 Joystick tuşları (`/joy`)
| Tuş | `buttons[]` sırası | Ne yapar |
|---|---|---|
| LB | 4 | Basılı tutulduğu sürece manuel mod |
| Start | 9 | "Başla": araç otonom sürüşe başlar (16 Kasım araçta ölçüldü, kumanda D modunda) |

- Numaralar araçta `ros2 topic echo /joy` ile kontrol edilecek. Değişirse sadece `configs/autotrack.yaml` → `joystick` bölümü değişir.
- **KARAR (Esma, 16 Kasım):** Otonom Start ile başlar, LB (4) basılıyken manuel.
- **Araçta görüldü (16 Kasım):** D modunda Start = 9 (7 değil). OpenZeka'nın joy_teleop deadman ayarı yüzünden otonom komutlar ancak Start **basılı tutulurken** geçiyor; bu bizim koddan değil. Demoda tek basışla mı çalışsın, ekip karar verecek.

### 3.8 Karar düğümünün güvenlik kuralları
- Araç açılınca **durur** ve "Başla"yı bekler. LB bırakılınca da durur ve yeniden "Başla"yı bekler.
- Şerit mesajı 0,5 sn gelmezse şerit kayıp sayılır: önce yavaşlar, 1,5 sn sonra durur.
- Engel mesajı 0,5 sn gelmezse **durur**.
- Tespit mesajı 0,5 sn gelmezse "tespit yok" sayılır.
- NaN veya sonsuz sayı içeren mesaj yok sayılır.
- Dururken direksiyon 0 gönderilir. Manuel modda `/drive_raw`'a hiç yazılmaz.
- Kapanırken son komut olarak hız 0 gönderilir.

### 3.9 Telemetri dosyası (FR-26)
- **Yazan:** Telemetri düğümü (Meryem Nur), `src/telemetry/telemetry_node.py`
- Her sürüş için `~/autotrack_logs/run_YYYY-MM-DD_HHMMSS.csv`, saniyede 10 satır.
- Sütunlar: `t_s, state, reasons, manual, speed_cmd, steering_cmd, speed_out, lateral_error_m, heading_error_rad, line_count, obstacle_m, obstacle_valid, detections, odom_speed_mps, camera_fps, lane_fps, detections_fps, detection_latency_ms`
- Gecikme, tanıyıcının mesajına kameranın zaman damgasını koymasıyla ölçülür (aracı dosya bunu yapıyor).

### 3.10 `/autotrack/intersection`: kavşak bilgisi (FR-18)
- **Gönderen:** Şevval (şerit tarafı) · **Dinleyen:** Karar düğümü
- **Mesaj türü:** `std_msgs/msg/Bool`. `true` = araç kavşağa geldi.
- Karar düğümü dönüş levhasını hatırlar (`bekleyen donus: sol`), bu mesaj `true` gelince o yöne döner.
- **AÇIK (Şevval, 16 Kasım):** Kavşak algılama henüz yok. Bu mesaj gelmediği sürece araç dönüş levhasını hatırlar ama dönmez; FR-18 araç testlerinden sonra ele alınacak.
- Özet: `python3 src/telemetry/telemetry_summary.py <dosya.csv>` her moddaki süreyi ve her duruşun sebebini yazar.

### 3.11 `/autotrack/ds_control`: Driver Station (laptop uygulaması)
- **Gönderen:** Driver Station köprüsü (Meryem Nur), `src/bridge/ds_bridge_node.py` · **Dinleyen:** Karar düğümü
- **Mesaj türü:** `std_msgs/msg/UInt8`, saniyede 20 kez.

| Değer | Anlamı | Karar düğümü ne yapar |
|---|---|---|
| 0 | Uygulama bağlı değil | Hiçbir şey; joystick kuralları eskisi gibi |
| 1 | Bağlı, **Disable** | Durur. Joystick Start'ı da aracı başlatamaz |
| 2 | Bağlı, **Enable** (Otonom) | Enable'a basıldığı an "Başla" sayılır |
| 3 | Bağlı, **Enable** (Teleop) | Otonom durur; araç joystick (LB) ile sürülür |

- Uygulama Enable'dayken bağlantı koparsa araç durur: uygulama 0,5 sn ses vermezse köprü 0 gönderir; köprü de çökerse mesaj kesilir ve karar düğümü 0,5 sn sonra durur (`DS_TIMEOUT`).
- LB her zaman en öncelikli: Driver Station ne derse desin LB basılıyken manuel.
- Motora giden zincir değişmedi: öncelik seçici (ackermann_mux) hâlâ Start'ın basılı tutulmasını istiyorsa, laptoptan Enable tek başına aracı hareket ettirmez.
- Uygulama: `driver_station/` (Electron, Mac + Windows). Ayrıntı: `driver_station/README.md`.

---

## 4. Ortak kurallar

1. **Birimler:** Mesafe ve şerit sapması metre, hız m/s, direksiyon radyan. İstisna: tespit kutuları piksel.
2. **Zaman damgası:** Sensörden türeyen her mesaj, ait olduğu ölçümün zamanını taşır.
3. **Adlar:** Kanal, dosya ve klasör adlarında Türkçe karakter yok (ş, ğ, ı, ö, ü, ç).
4. **Değişiklik:** Bir kanal değişecekse önce bu belge güncellenir, sonra kod.
5. **Güvenlik:** Hiçbir otonom komut öncelik seçiciyi atlayıp doğrudan `/ackermann_cmd`'ye yazılmaz. Joystick (öncelik 100) her zaman otonomu (öncelik 10) ezer.

---

## 5. Açık sorular

| Soru | Kime |
|---|---|
| ~~`/lane_error` için geçici Vector3 türü uygun mu?~~ Uygun (16 Kasım) | Şevval |
| ~~Şevval'in kodunda artı sapmanın anlamı~~ lane_node'da çevriliyor (16 Kasım) | Şevval |
| ~~"Başla" tuşu (Start uygun mu?)~~ Start (9, araçta ölçüldü); basılı tutma gerekiyor, karar bekliyor | Esma |
| ~~Engel için Vector3 türü, LiDAR filtresinin yeri~~ Uygun, filtre Şevval'de (16 Kasım) | Şevval |
| Kavşağa gelindiğini `/autotrack/intersection` ile bildirebilir misin? (FR-18) Henüz yok | Şevval |
| Kalan sınıf adları (dönüş, park, yol çalışması) | Meryem Betül |
| Tanıyıcının Jetson'daki gerçek hızı | Meryem Betül |

Not: Dönüş (FR-18), park (FR-21) ve yol çalışması modları karar düğümünde geçici sınıf adlarıyla (`sign_turn_left`, `sign_turn_right`, `sign_parking`, `sign_road_work`) yazıldı. Meryem Betül adları kesinleştirince sadece `state_machine.py`'nin başındaki adlar değişir.

---

## 6. Hepsini başlatmak (Jetson'da)

Önce OpenZeka'nın kendi sistemi (kamera, LiDAR, joystick, öncelik seçici, motor sürücüsü) her zamanki gibi açılır. Sonra proje klasöründe:

```
./scripts/start_autotrack.sh      # başlat
./scripts/stop_autotrack.sh       # durdur
```

Bu betik `launch/autotrack.launch.py`'yi **laptop bağlantısından bağımsız** açar (NFR-05). MobaXterm/SSH koparsa araç sürmeye devam eder; kayıt `~/autotrack_logs/launch_latest.log`'da. Açılanlar: hız sınırlayıcı, karar düğümü, telemetri, şerit, engel, tanıyıcı, Driver Station köprüsü (port 5805).

Engel düğümü olmadan denemek için: `configs/autotrack.yaml` → `decision_core` → `REQUIRE_OBSTACLE: false`.

---

## 7. Ayar dosyası (NFR-06)

`configs/autotrack.yaml`. Kodun içine sayı yazılmaz, her şey buradan okunur. Bölümler ve sahipleri:

| Bölüm | Kimin | Ne |
|---|---|---|
| `topics` | Meryem Nur | Kanal adları |
| `pid`, `speed_limiter`, `joystick` | Esma | PID sayıları, en yüksek hız, tuş numaraları |
| `decision`, `decision_core`, `telemetry` | Meryem Nur | Hızlar, eşikler, süreler |
| `lane`, `obstacle` | Şevval | Kendi ayarların (`cfg["lane"]["..."]`) |
| `detector` | Meryem Betül | Model yolu, en düşük skor |

Başkasının bölümünü değiştirmeden önce ona sorulur. `python3 src/common/test_config.py` yazım hatalarını yakalar.

---

## 8. Aracı dosyalar (NFR-07)

Her biri birinin kodunu araca bağlar. Sahibinin yapacağı tek şey dosyanın en üstündeki kutuyu doldurmak.

| Dosya | Kimin | Alır | Kızın fonksiyonu döndürür | Gönderir |
|---|---|---|---|---|
| `src/perception/lane_node.py` | Şevval | Kamera | `(sapma_m, aci_rad, cizgi_sayisi)` | `/lane_error` |
| `src/perception/obstacle_node.py` | Şevval | LiDAR | `(on_mesafe_m, gecerli, yan_serit_bos)` | `/autotrack/obstacle` |
| `src/perception/detector_node.py` | Meryem Betül | Kamera | `[(sinif, skor, cx, cy, w, h), ...]` | `/autotrack/detections` |

Aracı dosya sonucu kontrol eder: bozuk sayı, yanlış birim (ör. piksel gönderilirse uyarır), bilinmeyen sınıf adı. Fonksiyon hata verirse düğüm çökmez, uyarı yazar.
