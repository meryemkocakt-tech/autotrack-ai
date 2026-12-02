# AutoTrack Driver Station

FRC Driver Station mantığında, Mac ve Windows'ta çalışan masaüstü uygulaması. Laptoptan aracı izler ve Enable/Disable eder.

**Sorumlu:** Meryem Nur Koçak (WP7)

## Neler var

- **Enable / Disable:** Disable her zaman çalışır. Enable, karar motoruna "Başla" demektir.
- **Otonom / Teleop modları:** Mod sadece Disable'dayken değişir (FRC'deki gibi).
- **Canlı kamera:** Görüntünün üstünde aracın modu, duruş sebepleri ve şerit sapma cetveli var. Tanıyıcının kutuları da piksel boylarıyla çizilir; CLOSE_H eşiklerini ayarlarken işe yarar.
- **Sürüş aküsü (3S):** Voltaj, yüzde ve hücre başı voltaj gösterilir, son 2 dakikanın grafiği çizilir.
  - Hücre başı 3,75 V'un altında sarı, 3,6 V'un altında kırmızı ve yanıp söner.
  - Kritik seviyede sesli uyarı verir.
- **Durum barları:**
  - Bağlantı, Robot Kodu (FRC'deki "No Robot Code" gibi) ve Joystick
  - Kamera, LiDAR, şerit, engel ve tanıyıcı (her biri kaç Hz)
  - Ping ve saat
- **Hareket paneli:** komut hızı, çıkış hızı, odom hızı (VESC düşük hızda yanlış ölçüyor, sadece yaklaşık), direksiyon göstergesi, LB/RB/Start tuşları. Otonomda Enable verilmiş ama RB basılı değilse "RB basılı değil: araç gitmez" uyarısı çıkar.
- **Şerit ve engel:** yanal sapma, açı, çizgi sayısı; engel mesafesi 0,5 m ve 1,0 m bölgeleriyle.
- **Olay kaydı:** mod değişimleri, bağlantı ve uyarılar. Tek tuşla .txt olarak kaydedilir.
- **Ön Kontrol sekmesi** (pist günü listesi):
  - Saat ve disk
  - Model dosyası
  - Her kanal geliyor mu
  - `REQUIRE_OBSTACLE`, Start tuşu, hızlar, PID ayarları
- **Kayıt düğmesi:** `scripts/record.sh` ile rosbag kaydını başlatır ve durdurur. Kamera sıkıştırıcı (`scripts/kamera_sikistir.py`) açık değilse kendisi açar, kayıt bitince kapatır; ayrı terminal gerekmez.
- **Kayıtları indir:** Kayıt **Durdur**'dan sonra son 12 saatin telemetri CSV'leri ve launch log'ları kendiliğinden bilgisayara iner. Bag klasörleri (kamera videosu) inmez, çünkü büyük dosyalar hotspot'u dolduruyordu; gerekirse terminalden: `scp -r nvidia@<jetson-ip>:~/bags/<klasör> .` Dosyalar şuraya iner: **Belgeler/AutoTrack Kayitlari/<gün>/**. **İndir** düğmesiyle elle de başlatılır, **Klasör** düğmesi klasörü açar.
  - Araç Enable iken indirme durur, Disable olunca kaldığı yerden devam eder. Wi-Fi gecikmesi görülünce 10 sn bekler. Hız 2 MB/sn ile sınırlı, sürüş bağlantısı yorulmasın.
  - Zaten inmiş dosyalar tekrar inmez. Yarım kalan dosya sonraki indirmede kaldığı yerden devam eder.
  - Jetson şifresi gerekir (Araca Bağlan'da ya da Ayarlar'da bir kez girilir).
- **Sesli uyarılar:** Enable, Disable, bağlantı kopması ve kritik akü için.
- **Saha ayarları:** Ekran uyumaz. Pencere arkadayken de bağlantı sinyali kesilmez.

## Kurulum (terminal gerekmez)

**Kurulum dosyası (önerilen):** GitHub'da **Actions → "Driver Station kurulum dosyalari" → Run workflow**. ~5 dk sonra aynı sayfanın altındaki **Artifacts** bölümünden indir:
- **Windows:** `AutoTrack-Driver-Station-...-win-x64.exe` → çift tıkla, kur. Masaüstünde ve Başlat menüsünde simgesi olur.
  - Mavi **"Windows bilgisayarınızı korudu"** (SmartScreen) penceresi çıkarsa: **Ek bilgi** yazısına tıkla → **Yine de çalıştır**. Dosya imzasız olduğu için çıkıyor, her yeni sürümde bir kez görülür.
  - Kurulum "AutoTrack Driver Station kapatılamaz" derse: 1.2.0'dan itibaren kurulum açık kalan uygulamayı kendisi kapatıyor. Eski kurulum dosyasında çıkarsa Görev Yöneticisi'nde "AutoTrack Driver Station" süreçlerini sonlandırıp **Yeniden Dene**.
- **Mac:** `.dmg` → uygulamayı Applications'a sürükle (eski sürüm açıksa önce kapat, "Değiştir" de).
  - İlk açılışta **"AutoTrack Driver Station" Açılmadı** uyarısı çıkar (uygulama imzasız). **Çöp Sepeti'ne Taşı'ya basma**, **Bitti** de.
    Sonra **Sistem Ayarları → Gizlilik ve Güvenlik**'te aşağı kaydır, "AutoTrack Driver Station engellendi" yanındaki **Yine de Aç**'a bas, şifreni gir.
    Bu her yeni sürümde bir kez gerekir; sonra uygulama Uygulamalar'dan / Dock'tan normal açılır, Terminal gerekmez.
  - İlk aramada "yerel ağdaki aygıtları bulma" izni sorulur: **İzin Ver**.
  - Uygulama "Mac ağa erişime izin vermiyor" ya da "Jetson bulunamadı" der ama Terminal'den açınca bağlanırsa: **Sistem Ayarları → Gizlilik ve Güvenlik → Yerel Ağ**'da AutoTrack Driver Station'ı **kapatıp tekrar aç** (açık görünse de). macOS bu izni bazen yeniden başlatmadan sonra unutuyor.
  - Hâlâ olmazsa `driver_station/AutoTrack-Driver-Station.command` dosyasına çift tıkla: uygulamayı Terminal'in izniyle açar. Açıldıktan sonra Terminal penceresi kapatılabilir, uygulama kapanmaz.
Kod güncellenince workflow tekrar çalıştırılır, yeni sürüm eskisinin üstüne kurulur.

**Kurulum dosyası olmadan (Windows):** `driver_station/AutoTrack-Driver-Station.bat` dosyasına çift tıkla. Masaüstüne kısayol için: sağ tık → Gönder → Masaüstü (kısayol oluştur). Node.js kurulu olmalı.

## Araca Bağlan (tek tık, Wi-Fi)

Sağ üstteki **ARACA BAĞLAN** düğmesi, sürüş başındaki bütün komutların yerini alır:

| Adım | Ne yapar |
|---|---|
| Jetson'ı bul | Önce son kullanılan adres, sonra `ubuntu.local`, sonra laptopun bağlı olduğu ağın taraması. Hotspot'ta IP değişse de bulur |
| SSH | `nvidia` kullanıcısıyla bağlanır. Şifre bir kez sorulur, işletim sisteminin anahtarlığıyla şifrelenip **sadece o bilgisayarda** saklanır |
| Saat | Jetson'ın saatini laptopun saatine eşitler (Jetson'da saat pili yok) |
| OpenZeka sistemi | Esma'nın açılış sırası: `ros2 launch f1tenth_stack bringup_launch.py` (`tmux` oturumu: `bringup`), 30 sn bekler, `ros2 daemon`'u yeniden başlatır, `/scan` ve `/sensors/core`'dan veri geliyor mu bakar. Gelmiyorsa ne yapılacağını yazar (LiDAR USB'si ya da 4S soketi) |
| AutoTrack düğümleri | `./scripts/start_autotrack.sh` (karar, şerit, engel, tanıyıcı, telemetri, köprü) |
| Köprü | Cevap verince arayüz kendisi bağlanır |

- Zaten açık olan adımlar atlanır. Her şey zaten çalışıyorsa düğme SSH'a hiç girmeden doğrudan bağlanır.
- LiDAR veri göndermiyorsa durur ve ne yapılacağını yazar (USB'yi çıkar tak). Motor sürücüsü veri göndermiyorsa sadece uyarır ve devam eder: araç hareket edemez ama uygulama, kamera ve LiDAR motorsuz da denenebilir.
- AutoTrack düğümleri **hiçbir zaman yeniden başlatılmaz**: durdurup açmak düğümleri birbirinden koparıyor. Sorun çıkarsa ⚙ → **Jetson'ı yeniden başlat**, 2 dakika sonra tekrar **Araca Bağlan**.
- Kd artık yaml'da 0,1; açılışta `ros2 param set` gerekmez.
- Her bağlanışta Jetson'ın **Wi-Fi güç tasarrufunu kapatır**, bağlı olunan ağda kalıcı olarak da. Wi-Fi kartı uyuyunca Driver Station mesajları gecikip bağlantı saniyede bir kopuyordu.
- Araç **hiçbir zaman kendiliğinden Enable olmaz.** Bağlandıktan sonra Disable'da bekler.
- Hangi adımda sorun çıktıysa o satır kırmızı olur ve sebebi yazar. Kayıtlar Jetson'da `~/autotrack_logs/bringup_latest.log` ve `launch_latest.log`.
- Ayarlar (⚙) altında: **Jetson'ı yeniden başlat**, **Jetson'ı kapat** (önce düğümleri durdurur), **Şifreyi unut**.
- Sadece masaüstü uygulamasında var; tarayıcıdan açılan arayüzde bu düğme görünmez.
- **Adres değişirse:** Bağlantı 8 sn yoksa uygulama köprüyü ağda kendisi arar (sadece arar, hiçbir şey başlatmaz). Jetson yeni bir adres almışsa oraya bağlanır ve adresi kaydeder. Wi-Fi kısa süre kopup geri gelince de kendisi bağlanır; araç bu sırada Disable olur, Enable'ı tekrar siz verirsiniz.
- **Düğümler birbirini görmüyorsa:** Bağlandıktan 10 sn sonra köprüye LiDAR, kamera ve karar düğümü geliyor mu bakılır. Gelmiyorsa Olaylar'a "ROS düğümleri birbirini görmüyor: Jetson'ı yeniden başlat" yazar.
- Ayarlar'da Jetson şifresi girilebilir/değiştirilebilir ve uygulama sürümü görünür.

**Ön koşul:** Önce 3S ve 4S takılı olmalı (4S'in sarı soketi sonuna kadar), Jetson açılıp 2 dakika beklenmeli. Jetson ve laptop aynı Wi-Fi'da (ya da aynı telefon hotspot'unda) olmalı. Jetson o ağa bir kez bağlandıysa her açılışta kendisi bağlanır. **Mac:** ilk taramada "yerel ağdaki aygıtları bulma" izni sorulur, **İzin Ver** deyin; yoksa Jetson bulunamaz.

## Güvenlik kuralları

1. Uygulama açılınca araç **Disable**'dadır.
2. **Space** ya da **Enter** = Disable. Pencere seçiliyken her an çalışır. Enter, yazı kutusundayken bile çalışır.
3. Enable için ekrandaki ENABLE düğmesine basın ya da **[ ] \\** tuşlarına aynı anda basın.
4. Uygulama saniyede 10 kez Jetson'a "buradayım" der. **1 sn ses gelmezse araç Disable olur.** Sinyal uygulamanın arka plan sürecinden gider, kamera akışıyla yarışmaz. Ekran donar ya da çökerse sinyal de kesilir. Laptop kapanırsa, kablo çıkarsa ya da uygulama donarsa da aynısı olur. Bağlantı geri gelince tekrar Enable'a basmak gerekir.
5. Köprü düğümü çökerse karar düğümü 1 sn sonra kendisi durur (`DS_TIMEOUT`).
6. Ekran çökerse ya da 4 sn donarsa uygulama kendini yeniden yükler, sebebi Olaylar'a ve `cokme-kaydi.txt`'ye (uygulama veri klasörü) yazılır. Araç bu arada Disable olur.
7. **Joystick LB her şeyden önce gelir.** Uygulama ne derse desin LB basılıyken araç manueldedir.
8. Uygulama motora doğrudan komut göndermez. Komut zinciri değişmedi: karar düğümü → hız sınırlayıcı (0,6 m/s tavan) → öncelik seçici → motor.

> **Bilinen kısıt:** OpenZeka'nın öncelik seçicisi otonom komutları ancak joystick'te Start **basılı tutulurken** geçiriyor (16 Kasım'da görüldü). Bu ayar değişmedikçe laptoptan Enable tek başına aracı hareket ettirmez, Start'ı da basılı tutmak gerekir. Disable ise her zaman durdurur.

## Nasıl çalışır

```
Laptop (Electron uygulaması)            Jetson
  arayüz  ── HTTP / SSE / MJPEG ──>  ds_bridge_node.py ── /autotrack/ds_control ──> karar düğümü
                                        │  (kamera, durum, batarya, kanalları dinler)
```

Laptopta ROS yok, o yüzden Jetson'da küçük bir **köprü düğümü** var: `src/bridge/ds_bridge_node.py`. Sadece Python'un kendi kütüphanesini kullanıyor, ek kurulum gerektirmiyor. Köprünün sunduğu adresler:

| Adres | Ne |
|---|---|
| `GET /api/events` | Saniyede 10 durum mesajı (Server-Sent Events) |
| `GET /stream.mjpg` | Canlı kamera (MJPEG, 15 FPS, düşük gecikme) |
| `GET /api/health` | Ön kontrol listesi |
| `POST /api/heartbeat` | "Buradayım" sinyali (saniyede 10) |
| `POST /api/command` | `enable`, `disable`, `mode` |
| `POST /api/record` | Kayıt başlat/durdur |
| `GET /` | Aynı arayüz tarayıcıda (telefon/tablet dahil) |

Karar düğümüne giden değerler `docs/interfaces.md` 3.11'de anlatılıyor.

### Kod düzeni (`renderer/js`)

| Dosya | Görevi |
|---|---|
| `store.js` | Tek durum kaynağı. Görünümler sadece okur |
| `connection.js` | Köprüyle konuşma: SSE, heartbeat, komutlar, yeniden bağlanma |
| `views/*.js` | Ekranın her bölümü ayrı dosyada: durum barları, kontrol, kamera, batarya, telemetri, olaylar, ön kontrol |
| `app.js` | Butonlar, klavye, ayarlar → komutlar |
| `settings.js` | IP/port ayarları (her bilgisayarda kendi) |
| `views/connect.js` + `../jetson.js` | Araca Bağlan: arama, SSH, saat, OpenZeka, AutoTrack, köprü |
| `sound.js` | Uyarı sesleri (dosya gerektirmez) |

## Kurulum ve çalıştırma

### 1. Jetson'da köprü
`./scripts/start_autotrack.sh` köprüyü diğer düğümlerle birlikte açar (port 5805). Tek başına açmak için:
```
python3 src/bridge/ds_bridge_node.py
```
Ayarlar `configs/autotrack.yaml` → `driver_station` bölümünde: port, kamera FPS/kalite/genişlik, batarya kanalı.

### 2. Laptopta uygulama
[Node.js LTS](https://nodejs.org) kurulu olmalı. Sonra:
```
cd driver_station
npm install
npm start
```
Sağ üstteki ⚙ menüsünden araç adresini girin: Jetson için `192.168.137.48`, port `5805`.

### Araç olmadan deneme (demo)
Laptopta, proje klasöründe ayrı bir terminalde:
```
python3 src/bridge/ds_bridge_node.py --demo
```
Uygulamada ⚙ → **Demo (bu bilgisayar)** seçin. Sahte araç verisi gelir: şeritte sürüş, dur tabelası, engel, LB ve azalan akü. Kamera görüntüsü için `pip install opencv-python numpy` gerekir.

Uygulamayı kurmadan da bakılabilir: köprü çalışırken tarayıcıda `http://<adres>:5805` açılır.

### Kurulum dosyası üretmek
```
npm run dist:mac    # Mac: dist/*.dmg (Apple Silicon + Intel)
npm run dist:win    # Windows: dist/*.exe
```
Mac kurulum dosyası Mac'te, Windows kurulum dosyası Windows'ta üretilir.

## Araçta doğrulanacaklar
- [ ] Batarya kanalı: `ros2 topic list | grep sensors`. VESC `/sensors/core` yayınlıyor mu, `vesc_msgs` kurulu mu? Değilse batarya paneli "VESC verisi yok" der, gerisi çalışır.
- [ ] Jetson'da 5805 portu açık mı? Laptoptan `http://192.168.137.48:5805/api/status` tarayıcıda açılmalı.
- [ ] Bağlantı kopma testi: tekerlekler havadayken Enable → Ethernet kablosunu çıkar → araç 1 sn içinde durmalı.
- [ ] Kamera gecikmesi: kameranın önünde el sallayıp ekranla karşılaştırın. Gecikme fazlaysa `camera_width: 640` ya da `camera_quality: 50` yapın.
