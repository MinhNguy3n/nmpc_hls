#!/bin/bash
# Read-only check of the KV260 for building the C++ vehicle node (go-cpp-node 2.4; docs/x500/cpp_node_plan.md
# section 5). Installs nothing, changes nothing, needs no sudo. Run by the user on the board:
#   bash ~/x500_hil/hilk/app/kria-pynq/board_px4cl/cpp_board_check.sh | tee ~/x500_hil/cpp_board_check.txt
# Reports for ROS 2 Humble: rclcpp's headers and library, ament_cmake, px4_msgs with C++ type support (the px4_ws the
# Python node uses), geometry_msgs and nav_msgs C++ headers, the compiler, cmake, colcon, glibc, Python and numpy (the
# identity reference on the board), the free disk and memory. Each line: OK / MISSING / INFO.
set -u
ROS=${ROS:-/opt/ros/humble}
WS=${PX4_WS:-$HOME/px4_ws}
ok() { echo "OK      $*"; }
miss() { echo "MISSING $*"; }
info() { echo "INFO    $*"; }
chk() { if [ -e "$2" ]; then ok "$1 ($2)"; else miss "$1 ($2)"; fi; }

echo "== system"
info "$(uname -srm); $(nproc) CPUs"
info "$(grep -m1 MemTotal /proc/meminfo) / $(grep -m1 MemAvailable /proc/meminfo)"
info "free disk in \$HOME: $(df -h "$HOME" | awk 'NR==2 {print $4 " of " $2}')"
info "glibc $(ldd --version 2>/dev/null | head -1 | awk '{print $NF}')"
echo "== compiler and build tools"
for t in g++ cmake make; do
  if command -v "$t" >/dev/null; then ok "$t: $("$t" --version 2>/dev/null | head -1)"; else miss "$t"; fi
done
if command -v colcon >/dev/null; then ok "colcon: $(command -v colcon)"; else info "colcon not found (plain cmake works too)"; fi
echo "== ROS 2 ($ROS)"
chk "setup.bash" "$ROS/setup.bash"
chk "rclcpp headers" "$ROS/include/rclcpp/rclcpp/rclcpp.hpp"
chk "rclcpp library" "$ROS/lib/librclcpp.so"
chk "rclcpp cmake config" "$ROS/share/rclcpp/cmake/rclcppConfig.cmake"
chk "ament_cmake" "$ROS/share/ament_cmake/cmake/ament_cmakeConfig.cmake"
chk "geometry_msgs C++ (PoseStamped)" "$ROS/include/geometry_msgs/geometry_msgs/msg/pose_stamped.hpp"
chk "nav_msgs C++ (Odometry)" "$ROS/include/nav_msgs/nav_msgs/msg/odometry.hpp"
chk "rosidl_typesupport_cpp" "$ROS/share/rosidl_typesupport_cpp"
[ -f "$ROS/share/rclcpp/package.xml" ] && info "rclcpp $(grep -m1 '<version>' "$ROS/share/rclcpp/package.xml" | sed 's/[^0-9.]//g')"
echo "== px4_msgs ($WS)"
P=$WS/install/px4_msgs
chk "px4_msgs install" "$P"
for m in vehicle_odometry vehicle_local_position vehicle_status vehicle_land_detected failsafe_flags timesync_status \
         offboard_control_mode trajectory_setpoint vehicle_command; do
  f=$(ls "$P"/include/px4_msgs/px4_msgs/msg/"$m".hpp "$P"/include/px4_msgs/msg/"$m".hpp 2>/dev/null | head -1)
  if [ -n "$f" ]; then ok "px4_msgs C++ header $m"; else miss "px4_msgs C++ header $m"; fi
done
f=$(ls "$P"/lib/libpx4_msgs__rosidl_typesupport_cpp.so "$P"/lib/libpx4_msgs__rosidl_typesupport_fastrtps_cpp.so 2>/dev/null | head -2 | tr '\n' ' ')
if [ -n "$f" ]; then ok "px4_msgs C++ type support: $f"; else miss "px4_msgs C++ type support libraries in $P/lib"; fi
chk "px4_msgs cmake config" "$P/share/px4_msgs/cmake/px4_msgsConfig.cmake"
f=$(ls "$P"/include/px4_msgs/px4_msgs/msg/detail/vehicle_status__struct.hpp 2>/dev/null | head -1)
[ -n "$f" ] && info "VehicleStatus MESSAGE_VERSION: $(grep -A1 'MESSAGE_VERSION =' "$f" | head -2 | tr -d '\n' | sed 's/  */ /g')"
[ -f "$WS/src/px4_msgs/package.xml" ] && info "px4_msgs source $(grep -m1 '<version>' "$WS/src/px4_msgs/package.xml" | sed 's/[^0-9.]//g'); $(ls "$WS/src/px4_msgs/msg" | wc -l) msg files"
echo "== Python (the identity reference on the board)"
info "$(python3 -c 'import sys, numpy; print("Python", sys.version.split()[0], "numpy", numpy.__version__, numpy.__file__)' 2>&1)"
info "BLAS: $(python3 -c 'import numpy; numpy.show_config()' 2>/dev/null | grep -iE 'libraries|openblas|blas_opt' | head -3 | tr -s ' ' | tr '\n' ';')"
echo "== done (read-only; nothing was installed or changed)"
