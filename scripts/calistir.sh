#!/bin/bash
# Gazebo + ArduPlane SITL + görev. Ctrl+C hepsini kapatır.
#   ./scripts/calistir.sh                    3D pencere ile tam görev
#   ./scripts/calistir.sh --gorev kalkis     yalnız sudan kalkış
#   ./scripts/calistir.sh --elle             görevi başlatma (QGroundControl/MAVProxy ile kendin uç)
#   ./scripts/calistir.sh --ekransiz         pencere yok, Gazebo sunucusu
#   ./scripts/calistir.sh --video            takip kamerasını kayit/son/dipper.mp4 olarak kaydet
#   ./scripts/calistir.sh --ros              simülasyonu aç, görevi ROS 2'ye bırak (ros2 launch bunu kendisi çağırır)
#   ./scripts/calistir.sh --hizli            Gazebo yok, yalnız fizik; ~20 kat hızlı
# Kalan seçenekler scripts/gorev.py'ye gider (--derinlik, --yuzme, --gps-kes, --param ...).
source "$(dirname "$0")/ortak.sh"
MOD=3d; ELLE=0; ROS=0; VIDEO=0; ARG=()
for a in "$@"; do case "$a" in
  --elle) ELLE=1;; --ros) ELLE=1; ROS=1;; --gps-kes) GPS_KES=1; ARG+=("$a");; --video) VIDEO=1;; --ekransiz) MOD=sunucu;; --hizli) MOD=hizli;; -h|--help) sed -n '2,10p' "$0"; exit 0;; *) ARG+=("$a");;
esac; done
AP="$(arduplane_bul)" && [ -x "$KOK/build/dipper_headless" ] || { echo "Önce: ./scripts/kur.sh"; exit 1; }

# Ortam: DIPPER_KAYIT kayıt klasörü; DIPPER_SIRA aynı anda birden çok --hizli simülasyon için sıra no; DIPPER_MODEL --hizli model klasörü
CIKTI="${DIPPER_KAYIT:-$KOK/kayit/$(date +%Y%m%d_%H%M%S)}"; mkdir -p "$CIKTI/scripts"; N="${DIPPER_SIRA:-0}"
cp "$KOK"/ardupilot/scripts/*.lua "$CIKTI/scripts/"
[ $ROS = 1 ] && [ "${GPS_KES:-0}" = 1 ] && sed -i 's/"GPS_KES", 0/"GPS_KES", 1/' "$CIKTI/scripts/dipper_su.lua"
mkdir -p "$KOK/kayit"; [ "$N" = 0 ] && ln -sfn "$CIKTI" "$KOK/kayit/son"
if [ -x /usr/bin/gz ]; then  # Jazzy'nin kendi gz paketleri yolda öne geçer, "gz sim" onlarda yoktur: sistemdekini kullan
  ayikla() { tr ':' '\n' <<<"$1" | grep -v '/opt/ros/.*/opt/gz_' | paste -sd:; }
  PATH="$(ayikla "$PATH")"
  for d in LD_LIBRARY_PATH GZ_CONFIG_PATH; do
    [ -n "${!d:-}" ] && { t="$(ayikla "${!d}")"; if [ -n "$t" ]; then export "$d=$t"; else unset "$d"; fi; }
  done
fi
export DIPPER_LOG="$CIKTI/ucus.csv"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$KOK/build${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
export GZ_SIM_RESOURCE_PATH="$KOK/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"

PID=()
video() { gz service -s /dipper/video --reqtype gz.msgs.VideoRecord --reptype gz.msgs.Boolean --timeout 20000 --req "$1" >/dev/null 2>&1; }
temizle() { trap - EXIT; trap '' INT TERM; set +m  # ikinci Ctrl+C temizliği yarıda kesmesin
  if [ $VIDEO = 1 ]; then video "stop: true"; sleep 3
    [ $ROS = 1 ] && python3 "$KOK/tools/video_kurgu.py" "$CIKTI"; fi
  for p in "${PID[@]}"; do kill -INT -- "-$p" 2>/dev/null || kill "$p" 2>/dev/null; done; sleep 1
  for p in "${PID[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done; echo "Kayıt: $CIKTI"; }
trap temizle EXIT; trap 'exit 130' INT TERM
set -m  # her arka plan işi kendi süreç grubunda
case $MOD in
  3d)     cd "$CIKTI"; gz sim -r --gui-config "$KOK/worlds/arayuz.config" "$KOK/worlds/dipper_deniz.sdf" >"$CIKTI/gazebo.log" 2>&1 & ;;
  sunucu) cd "$CIKTI"; gz sim -s -r "$KOK/worlds/dipper_deniz.sdf" >"$CIKTI/gazebo.log" 2>&1 & ;;
  hizli)  "$KOK/build/dipper_headless" --model "${DIPPER_MODEL:-$KOK/models/dipper}" --log "$DIPPER_LOG" --port $((9002 + 10 * N)) >"$CIKTI/gazebo.log" 2>&1 & ;;
esac
SIM=$!; PID+=($SIM)
HIZ=1; [ $MOD = hizli ] && [ $ROS = 0 ] && HIZ=20  # ROS 2 kontrolü gerçek zamanlıdır
( cd "$CIKTI" && exec "$AP" --model JSON:127.0.0.1 -I "$N" --speedup $HIZ --defaults "$KOK/ardupilot/dipper.param" \
    --home 36.95,28.10,0,0 -w ) >"$CIKTI/arduplane.log" 2>&1 &
PID+=($!)
echo "Kayıt klasörü: $CIKTI"
if [ $MOD = 3d ]; then  # ana görünüm aracı izlesin
  ( for _ in $(seq 60); do
      timeout 5 gz service -l 2>/dev/null | grep -q '^/gui/follow$' && break; sleep 1
    done
    b() { gz service -s "$1" --reqtype "gz.msgs.$2" --reptype gz.msgs.Boolean --timeout 5000 --req "$3" >/dev/null 2>&1; }
    b /gui/follow/offset Vector3d 'x: -4.5, y: -2.5, z: 1.6'
    b /gui/follow StringMsg 'data: "dipper"'
    # Asıl izleme: sıkı takip et ve hep araca bak. Yukarıdakiler /gui/track bilmeyen eski gz-gui için.
    for _ in 1 2 3; do
      gz topic -t /gui/track -m gz.msgs.CameraTrack -p 'track_mode: FOLLOW_LOOK_AT, follow_target: {name: "dipper"}, track_target: {name: "dipper"}, follow_offset: {x: -4.5, y: -2.5, z: 1.6}, follow_pgain: 0.25, track_pgain: 0.5' >/dev/null 2>&1
      sleep 1
    done ) &
  PID+=($!)
fi
if [ $VIDEO = 1 ] && [ $MOD != hizli ]; then
  for _ in $(seq 30); do video "start: true, format: \"mp4\", save_filename: \"$CIKTI/dipper.mp4\"" && break; sleep 1; done
  # video_kurgu.py yazıları bununla hizalar: kaydın başladığı simülasyon zamanı
  tail -n 1 "$DIPPER_LOG" 2>/dev/null | cut -d, -f1 | grep -E '^[0-9.]+$' > "$CIKTI/video_baslangic.txt"
fi
if [ $ELLE = 1 ]; then
  for _ in $(seq 60); do grep -q "SERIAL0 on TCP" "$CIKTI/arduplane.log" && break; sleep 0.5; done
  [ $ROS = 1 ] && echo "Simülasyon hazır, ROS 2 bekleniyor (tcp:127.0.0.1:$((5760 + 10 * N)))" \
    || echo "SITL hazır: tcp:127.0.0.1:5760. Örnek: mavproxy.py --master tcp:127.0.0.1:5760 --console --map"
  wait $SIM
else
  python3 "$KOK/scripts/gorev.py" "${ARG[@]}" 2>&1 | tee "$CIKTI/gorev.log"; S=${PIPESTATUS[0]}
  if [ $VIDEO = 1 ]; then sleep 2; video "stop: true"; VIDEO=0; sleep 4
    python3 "$KOK/tools/video_kurgu.py" "$CIKTI" || echo "Kurgu yapılamadı (ffmpeg ve numpy gerekli); ham video duruyor."; fi
  [ $MOD = 3d ] && { echo "Gazebo açık kalıyor; kapatmak için Ctrl+C."; wait $SIM; }
  exit "$S"
fi
