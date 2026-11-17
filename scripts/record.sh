#!/bin/bash
# AutoTrack AI - test surusu kayit betigi (WP8)
# Kullanim:  ./scripts/record.sh [isim]   ornek: ./scripts/record.sh pid_kp15
# Once:      python3 scripts/kamera_sikistir.py   (ayri terminalde, kamera kaydi icin)
# Durdurma:  pkill -INT -f "ros2 bag record"
# SSH koparsa kayit devam eder (nohup).

source /opt/ros/foxy/setup.bash
[ -f ~/marc-ros2-updated/install/setup.bash ] && source ~/marc-ros2-updated/install/setup.bash

ISIM=${1:-test}
ZAMAN=$(date +%Y-%m-%d_%H%M)
KLASOR=~/bags/${ZAMAN}_${ISIM}
mkdir -p ~/bags

# Disk kontrolu: %85'ten doluysa baslama (16 dk ham kayit diski doldurmustu)
DOLU=$(df --output=pcent ~ | tail -1 | tr -dc '0-9')
if [ "$DOLU" -ge 85 ]; then
  echo "HATA: Disk %$DOLU dolu. Eski bag'leri bilgisayara alip silin."
  exit 1
fi

# Kamera: ZED surucusu sikistirilmis konu yayinlamiyor (16 Kasim'da goruldu).
# Bunun yerine scripts/kamera_sikistir.py -> /autotrack/camera/compressed kullanilir.
KONU_LISTESI=$(ros2 topic list)
KAMERA=""
if echo "$KONU_LISTESI" | grep -qx "/autotrack/camera/compressed"; then
  KAMERA="/autotrack/camera/compressed"
elif echo "$KONU_LISTESI" | grep -qx "/zed2/zed_node/rgb/image_rect_color/compressed"; then
  KAMERA="/zed2/zed_node/rgb/image_rect_color/compressed"
else
  echo "UYARI: Sikistirilmis kamera konusu yok, kamera KAYDEDILMEYECEK."
  echo "       Once baska bir terminalde calistirin: python3 scripts/kamera_sikistir.py"
  read -r -p "Kamerasiz devam edilsin mi? (e/h) " CEVAP
  [ "$CEVAP" = "e" ] || exit 1
fi

# Karar dugumunun durum ve sebep kanallari da kaydedilsin (neden durdu sorusu icin)
EK="/autotrack/state /autotrack/reasons /autotrack/obstacle /autotrack/detections"

KONULAR="/scan /joy /odom /tf /tf_static /ackermann_cmd /drive_raw /drive /teleop /lane_error $EK $KAMERA"

nohup ros2 bag record -o "$KLASOR" $KONULAR > ~/bags/son_kayit.log 2>&1 &

sleep 2
echo "Kayit basladi: $KLASOR"
echo "Log: tail -f ~/bags/son_kayit.log"
echo "Durdurmak icin: pkill -INT -f \"ros2 bag record\""
