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
if ! python3 -c "import pymavlink" 2>/dev/null && ! python3 -m pip install --user pymavlink 2>/dev/null; then
  echo "UYARI: pymavlink kurulamadı. ROS 2 ile çalışmak için gerekmez; ROS 2'siz mod (calistir.sh) için:"
  echo "  python3 -m pip install --user --break-system-packages pymavlink"
fi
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

# ROS 2 varsa node'ları da derle
ros=""; for d in ${ROS_DISTRO:-} humble jazzy; do [ -e "/opt/ros/$d/setup.bash" ] && { ros=$d; break; }; done
if [ -z "$ros" ]; then
  echo; echo "ROS 2 bulunamadı; node'lar derlenmedi. ROS 2'siz deneme: ./scripts/calistir.sh"; exit 0
fi
. "/opt/ros/$ros/setup.bash"
eksik=()
for p in mavros mavros_extras ros_gz_bridge; do [ -e "/opt/ros/$ros/share/$p" ] || eksik+=("$p"); done
command -v colcon >/dev/null || eksik+=(colcon)
if [ ${#eksik[@]} -gt 0 ]; then
  kopru=ros-$ros-ros-gz-bridge; [ "$ros" = humble ] && kopru=ros-humble-ros-gzharmonic
  echo; echo "ROS 2 $ros var ama eksik: ${eksik[*]}"
  echo "  sudo apt install ros-$ros-mavros ros-$ros-mavros-extras $kopru python3-colcon-common-extensions"
  echo "  sudo bash /opt/ros/$ros/lib/mavros/install_geographiclib_datasets.sh"
  exit 1
fi
(cd ros2 && colcon build)
echo; echo "Hazır. Başlatmak için:"
echo "  source $KOK/ros2/install/setup.bash"
echo "  ros2 launch dipper_ros dipper.launch.py"
