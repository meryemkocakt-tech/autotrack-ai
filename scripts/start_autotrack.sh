#!/usr/bin/env bash
# AutoTrack AI - Baglanti koparsa bile calismaya devam eden baslatma (NFR-05)
# Sorumlu: Meryem Nur Kocak
#
# Neden: Laptoptan SSH/MobaXterm ile baglanip "ros2 launch ..." yazarsaniz, baglanti
# koptugunda o pencereden acilan butun programlar da kapanir. Bu betik programlari
# baglantidan bagimsiz acar; baglanti kopsa da arac otonom surmeye devam eder.
#
# Kullanim (Jetson'da, proje klasorunde):
#   ./scripts/start_autotrack.sh        # baslat
#   ./scripts/stop_autotrack.sh         # durdur
#   tail -f ~/autotrack_logs/launch_latest.log   # ne oldugunu izle

set -e
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
LOG_DIR="$HOME/autotrack_logs"
mkdir -p "$LOG_DIR"

if [ -f "$LOG_DIR/autotrack.pid" ] && kill -0 "$(cat "$LOG_DIR/autotrack.pid")" 2>/dev/null; then
  echo "Zaten calisiyor (PID $(cat "$LOG_DIR/autotrack.pid")). Once ./scripts/stop_autotrack.sh"
  exit 1
fi

# ROS ortami
source /opt/ros/foxy/setup.bash
# OpenZeka calisma alani varsa onu da yukle (yol aracta kontrol edilecek)
if [ -n "$AUTOTRACK_WS" ] && [ -f "$AUTOTRACK_WS/install/setup.bash" ]; then
  source "$AUTOTRACK_WS/install/setup.bash"
fi

LOG="$LOG_DIR/launch_$(date +%Y-%m-%d_%H%M%S).log"
cd "$ROOT"
# setsid + nohup: baglanti kopunca gelen kapanma sinyali bu programlara ulasmaz
setsid nohup ros2 launch launch/autotrack.launch.py > "$LOG" 2>&1 < /dev/null &
echo $! > "$LOG_DIR/autotrack.pid"
ln -sf "$LOG" "$LOG_DIR/launch_latest.log"

echo "AutoTrack basladi (PID $(cat "$LOG_DIR/autotrack.pid"))."
echo "Kayit: $LOG"
echo "Durdurmak icin: ./scripts/stop_autotrack.sh"
