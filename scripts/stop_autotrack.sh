#!/usr/bin/env bash
# AutoTrack AI - start_autotrack.sh ile acilan programlari kapatir (NFR-05)
# Sorumlu: Meryem Nur Kocak
#
# Kapanirken karar dugumu son komut olarak "hiz 0" gonderir.
# Acil durumda her zaman: joystick LB'yi birakin ya da aracin gucunu kesin.

PID_FILE="$HOME/autotrack_logs/autotrack.pid"
if [ ! -f "$PID_FILE" ]; then
  echo "Calisan bir AutoTrack bulunamadi."
  exit 0
fi
PID="$(cat "$PID_FILE")"
# Butun grubu (launch + dugumler) kapat
kill -INT -- "-$PID" 2>/dev/null || kill -INT "$PID" 2>/dev/null
for i in 1 2 3 4 5; do
  kill -0 "$PID" 2>/dev/null || break
  sleep 1
done
kill -0 "$PID" 2>/dev/null && kill -TERM -- "-$PID" 2>/dev/null
rm -f "$PID_FILE"
echo "AutoTrack durduruldu."
