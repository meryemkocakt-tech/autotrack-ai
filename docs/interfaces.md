# AutoTrack AI – Arayüz Belgesi (v0.3)

**Sorumlu:** Meryem Nur Koçak (WP7, NFR-07)  
**Tarih:** 10 Kasım 2026  
**Durum:** v0.3. Karar düğümü ve telemetri yazıldı (PR #2). "KARAR BEKLİYOR" yazan yerler hâlâ açık.  

Bu belge, araçtaki parçaların birbirine **hangi kanaldan, hangi bilgiyi, hangi birimle** gönderdiğini anlatır. Herkes kodunu bu belgeye göre yazar. Bir kanalın adı veya içeriği değişecekse önce bu belge güncellenir.

## v0.2'den bu yana değişenler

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
| `heading_error_deg` | derece | Aracın şerit yönüne göre açısı |
| `line_count` | 0, 1 veya 2 | O karede bulunan çizgi sayısı |

- **Geçici mesaj türü:** `geometry_msgs/msg/Vector3`. Karar düğümü bunu dinliyor:

| Vector3 alanı | Anlamı |
|---|---|
| `x` | `lateral_error_m` (metre) |
| `y` | `heading_error_deg` (derece) |
| `z` | `line_count` (0, 1, 2) |

  Vector3'te zaman damgası yok; karar düğümü mesajın geldiği anı kullanır. Şevval özel bir mesaj isterse sadece karar düğümündeki tek fonksiyon (`_lane_cb`) değişir.
- **KARAR BEKLİYOR (Şevval):** Bu türü onaylıyor musun? Senin kodunda da artı sapma "şerit ortası sağda" mı?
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
| `bbox.center.x`, `bbox.center.y` | Kutunun merkezi, piksel (görüntü 1280×720) |
| `bbox.size_x`, `bbox.size_y` | Kutunun genişliği ve yüksekliği, piksel |

**Sınıflar (ilk eğitim):**

| ID | Ad |
|---|---|
| 0 | `sign_stop` |
| 1 | `sign_pedestrian_crossing` |
| 2 | `sign_speed_limit` |
| 3 | `light_red` |
| 4 | `light_yellow` |
| 5 | `light_green` |
| 6 | `pedestrian` |

**Sonra eklenecek (adlar kesinleşmedi):** `sign_turn_left`, `sign_turn_right`, `sign_parking`, `sign_road_work`

**Kurallar:**
- Karar düğümü sınıfı **ada** göre kontrol eder, ID'ye göre değil.
- Bir nesne ancak **3 kare üst üste** görülünce yayınlanır. Bu filtre **sadece tanıyıcıda** vardır; karar düğümünde ikinci bir filtre yoktur.
- `sign_speed_limit` tek sınıftır; levhadaki sayı okunmaz.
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
- **KARAR BEKLİYOR (Şevval):** Bu türü onaylıyor musun? LiDAR filtresi senin düğümünde mi olacak?

### 3.4 `/autotrack/state`: aracın modu
- **Gönderen:** Karar düğümü (Meryem Nur)
- **Dinleyen:** Telemetri, debug ekranı
- **Mesaj türü:** `std_msgs/msg/String`
- **İçerik:** `DRIVE`, `SLOW_DOWN`, `STOP`, `AVOID_OBSTACLE`, `MANUAL_OVERRIDE`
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
| Start | 7 | "Başla": araç otonom sürüşe başlar |

- Sıra numaraları tahmini. Araçta `ros2 topic echo /joy` ile kontrol edilecek. Değişirse başlatırken `lb_button:=` ve `start_button:=` ile verilir.
- **KARAR BEKLİYOR (Esma):** "Başla" için Start tuşu uygun mu?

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
- Sütunlar: `t_s, state, reasons, manual, speed_cmd, steering_cmd, speed_out, lateral_error_m, line_count, obstacle_m, obstacle_valid, detections, odom_speed_mps`
- Özet: `python3 src/telemetry/telemetry_summary.py <dosya.csv>` her moddaki süreyi ve her duruşun sebebini yazar.

---

## 4. Ortak kurallar

1. **Birimler:** Mesafe ve şerit sapması metre, hız m/s, direksiyon radyan. İstisnalar: şerit açı hatası derece, tespit kutuları piksel.
2. **Zaman damgası:** Sensörden türeyen her mesaj, ait olduğu ölçümün zamanını taşır.
3. **Adlar:** Kanal, dosya ve klasör adlarında Türkçe karakter yok (ş, ğ, ı, ö, ü, ç).
4. **Değişiklik:** Bir kanal değişecekse önce bu belge güncellenir, sonra kod.
5. **Güvenlik:** Hiçbir otonom komut öncelik seçiciyi atlayıp doğrudan `/ackermann_cmd`'ye yazılmaz. Joystick (öncelik 100) her zaman otonomu (öncelik 10) ezer.

---

## 5. Açık sorular

| Soru | Kime |
|---|---|
| `/lane_error` için geçici Vector3 türü uygun mu? | Şevval |
| Şevval'in kodunda artı sapmanın anlamı | Şevval |
| "Başla" tuşu (Start uygun mu?) | Esma |
| Kavşağa gelindiğini şerit düğümü bildirebilir mi? (FR-18) | Şevval |
| Engel için geçici Vector3 türü uygun mu, LiDAR filtresinin yeri | Şevval |
| Kalan sınıf adları (dönüş, park, yol çalışması) | Meryem Betül |
| Tanıyıcının Jetson'daki gerçek hızı | Meryem Betül |

Not: Park manevrası (FR-21) SRS'te Meryem Nur'un maddesidir. Park levhasının sınıf adı kesinleşince karar düğümüne eklenecek.

---

## 6. Hepsini başlatmak (Jetson'da)

Önce OpenZeka'nın kendi sistemi (kamera, LiDAR, joystick, öncelik seçici, motor sürücüsü) her zamanki gibi açılır. Sonra proje klasöründe:

```
ros2 launch launch/autotrack.launch.py
```

Bu komut hız sınırlayıcıyı (`max_speed:=0.6`), karar düğümünü ve telemetriyi birlikte açar. Şevval'in ve Meryem Betül'ün düğümleri hazır olunca aynı dosyaya eklenecek (dosyada yerleri ayrıldı).

Engel düğümü olmadan denemek için: `ros2 launch launch/autotrack.launch.py require_obstacle:=false`
