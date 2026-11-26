#!/bin/bash
# Driver Station'ı Mac'te Terminal üzerinden açar (çift tıkla).
# Sorumlu: Meryem Nur Kocak (WP7)
#
# Ne zaman: Uygulama "Jetson bulunamadı" diyor ama Terminal'den açınca bağlanıyorsa.
# macOS'un Yerel Ağ izni bazen uygulamaya geçmiyor; Terminal'den açılınca Terminal'in izni kullanılır.
# Uygulama açıldıktan sonra bu Terminal penceresi kapatılabilir, uygulama kapanmaz.
APP="/Applications/AutoTrack Driver Station.app/Contents/MacOS/AutoTrack Driver Station"
if [ ! -x "$APP" ]; then
  # Kurulum yoksa repodan çalıştır (npm install bir kez yapılmış olmalı)
  cd "$(dirname "$0")" || exit 1
  [ -d node_modules/electron ] || npm install
  APP="$(pwd)/node_modules/.bin/electron"
  ARGS="."
fi
# nohup + disown: Terminal kapanınca uygulama da kapanmasın (26 Kasım'da kapanıyordu)
nohup "$APP" $ARGS > /tmp/autotrack-ds.log 2>&1 < /dev/null &
disown
echo "Driver Station açıldı. Bu pencereyi kapatabilirsiniz."
exit 0
