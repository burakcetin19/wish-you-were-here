#!/bin/bash
# Bağımlılıkları denetler, eklentiyi derler, testleri koşar. sudo istemez; eksik paketi söyler.
set -e
source "$(dirname "$0")/ortak.sh"
cd "$KOK"
eksik=()
for p in cmake g++ curl python3; do command -v $p >/dev/null || eksik+=($p); done
[ -e /usr/include/eigen3/Eigen/Dense ] || eksik+=(libeigen3-dev)
if [ ${#eksik[@]} -gt 0 ]; then echo "Eksik: ${eksik[*]}"; echo "  sudo apt install cmake g++ curl python3-pip libeigen3-dev"; exit 1; fi
if ! command -v gz >/dev/null || ! ls /usr/lib/*/cmake/gz-sim8 >/dev/null 2>&1; then
  echo "Gazebo Harmonic (geliştirme paketleriyle) gerekli: https://gazebosim.org/docs/harmonic/install_ubuntu"
  echo "  sudo apt install gz-harmonic"; exit 1
fi
python3 -c "import pymavlink" 2>/dev/null || python3 -m pip install --user pymavlink || {
  echo "pymavlink kurulamadı: python3 -m pip install pymavlink"; exit 1; }
if ! arduplane_bul >/dev/null; then
  echo "ArduPlane bulunamadı, $ARDUPILOT_SURUM SITL ikilisi indiriliyor..."
  mkdir -p .indirilen
  curl -fL --retry 3 -o .indirilen/arduplane.tmp "https://firmware.ardupilot.org/Plane/stable-$ARDUPILOT_SURUM/SITL_x86_64_linux_gnu/arduplane"
  chmod +x .indirilen/arduplane.tmp && mv .indirilen/arduplane.tmp .indirilen/arduplane
fi
echo "ArduPlane: $(arduplane_bul)"
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"
[ -e build/libDipperPlugin.so ] || { echo "Gazebo eklentisi derlenmedi (gz-sim8 geliştirme paketi yok mu?)"; exit 1; }
ctest --test-dir build --output-on-failure
echo; echo "Hazır. Başlatmak için: ./scripts/calistir.sh"
