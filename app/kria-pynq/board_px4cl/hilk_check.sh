#!/bin/bash
# HIL-K board image check (2026-12-06), ON THE KV260, run by the user WITHOUT sudo; changes nothing:
#   bash ~/x500_hil/hilk/app/kria-pynq/board_px4cl/hilk_check.sh | tee ~/x500_hil/hilk_check.txt
# Prints what the board-side node needs (Python, numpy, ROS 2 Humble, px4_msgs and the message types arena_node.py
# uses), the CPU and memory, and times the N2b propagation on the A53 (pure Python + numpy, no ROS, no PL).
# ROS's setup scripts read unset variables: no nounset here (2026-12-06 fix: set -u made the sourcing exit silently)
[ -f /opt/ros/humble/setup.bash ] && source /opt/ros/humble/setup.bash || echo "MISSING /opt/ros/humble"
[ -f ~/px4_ws/install/setup.bash ] && source ~/px4_ws/install/setup.bash || echo "MISSING ~/px4_ws/install"
echo "== system"; uname -a; nproc; free -m | head -2; python3 --version
echo "== receive buffers (HIL-K needs >= 26214400; hilk_start.sh refuses below)"
for k in net.core.rmem_max net.core.rmem_default; do v=$(sysctl -n $k); [ "$v" -ge 26214400 ] && echo "OK   $k $v" || echo "FAIL $k $v"; done
echo "== CPU frequency and idle states (read-only; go-fixed-charge-hilk 1, option (b))"
for c in /sys/devices/system/cpu/cpu[0-9]*; do
  f=$c/cpufreq
  echo "$(basename $c): governor $(cat $f/scaling_governor 2>/dev/null || echo n/a) cur $(cat $f/scaling_cur_freq 2>/dev/null || echo n/a) kHz min $(cat $f/scaling_min_freq 2>/dev/null || echo n/a) max $(cat $f/scaling_max_freq 2>/dev/null || echo n/a) available: $(cat $f/scaling_available_frequencies 2>/dev/null || echo n/a)"
  for st in $c/cpuidle/state*; do
    [ -d "$st" ] && echo "  idle $(basename $st): $(cat $st/name) latency $(cat $st/latency) us residency $(cat $st/residency) us disabled $(cat $st/disable) usage $(cat $st/usage)"
  done
done
echo "cpuidle driver: $(cat /sys/devices/system/cpu/cpuidle/current_driver 2>/dev/null || echo n/a), governor: $(cat /sys/devices/system/cpu/cpuidle/current_governor_ro 2>/dev/null || cat /sys/devices/system/cpu/cpuidle/current_governor 2>/dev/null || echo n/a)"
echo "== rmw_dds_common Gid (Humble/Jazzy discovery metadata; Jazzy has char[16])"
grep -v '^#' /opt/ros/humble/share/rmw_dds_common/msg/Gid.msg 2>/dev/null || echo "no Gid.msg found"
echo "== px4_msgs source"; (cd ~/px4_ws/src/px4_msgs 2>/dev/null && git log -1 --format='%H %d %s') || echo "no git repo at ~/px4_ws/src/px4_msgs"
python3 - <<'PY'
import importlib, sys, time
ok = True
for mod, names in (("numpy", []), ("rclpy", []), ("rosgraph_msgs.msg", ["Clock"]), ("std_msgs.msg", ["String", "UInt8MultiArray", "Float64MultiArray"]),
                   ("geometry_msgs.msg", ["PoseStamped"]), ("nav_msgs.msg", ["Odometry"]),
                   ("px4_msgs.msg", ["VehicleOdometry", "VehicleLocalPosition", "VehicleStatus", "VehicleLandDetected", "FailsafeFlags",
                                     "OffboardControlMode", "TrajectorySetpoint", "VehicleCommand", "TimesyncStatus"])):
    try:
        m = importlib.import_module(mod)
        miss = [n for n in names if not hasattr(m, n)]
        v = getattr(m, "__version__", "")
        print(f"OK   {mod} {v}" + (f"  MISSING: {miss}" if miss else ""))
        ok &= not miss
    except Exception as e:
        print(f"FAIL {mod}: {e}")
        ok = False
try:
    from px4_msgs.msg import VehicleLocalPosition, VehicleStatus
    print("message versions: VehicleLocalPosition", getattr(VehicleLocalPosition, "MESSAGE_VERSION", 0),
          "VehicleStatus", getattr(VehicleStatus, "MESSAGE_VERSION", 0))
except Exception:
    pass
sys.path.insert(0, __import__("os").path.expanduser("~/x500_hil/hilk/app/x500"))
try:
    import numpy as np, state_est as SE, px4cl_model as M
    M.use_point("x500_est_h0")
    x0 = np.r_[0, 0, 1.5, 0.5, 0.2, 0, 0.3, -0.1, 0, 0, 0, 1.5]
    sp = lambda t: (np.array([0.0, 0.0, 1.5]), np.array([0.5, 0.2, 0.0]))
    ts = []
    for _ in range(300):
        t0 = time.perf_counter()
        SE.propagate(x0, 0.0, 0.050, sp)                 # 50 ms: N2b's horizon under the real chain
        ts.append(time.perf_counter() - t0)
    ts.sort()
    print(f"N2b propagation (50 ms, A53): median {1e3*ts[150]:.2f} ms, p99 {1e3*ts[296]:.2f} ms, max {1e3*ts[-1]:.2f} ms")
except Exception as e:
    print(f"FAIL N2b timing: {e}")
    ok = False
print("ALL OK" if ok else "SOMETHING MISSING (see above)")
PY
