#!/bin/bash
# PC dry run of the C++ vehicle node at vehicle rates (go-cpp-node 2.3 preparation; label: bench, PC, replayed inputs
# at vehicle rates, no plant, no Gazebo, no board). Everything in one nmpc-jazzy-px4 container on an isolated ROS
# domain (77, localhost discovery): the PC-side link server (px4cl_server.py --backend cmodel, W8 at x500_est_h0),
# bench_mocap.py, bench_pub.py (one bench input, RTF 1) and x500_node (system time, the C3N-F2 flags); then
# cpp_arena.py and analyze_bench.py on the run. Exercises the shell (subscriptions, timers, the solver thread, the
# link, the logs, the adapter); its timings are the PC's, not the board's.
#   bash app/x500/sitl/cpp_bench_dry.sh [REF] [SEED]       (default R1 6; output ~/nmpc_sim/logs/x500_sitl/cpp_bench_dry/)
set -euo pipefail
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
REPO=$(cd "$HERE/../../.." && pwd)
REF=${1:-R1}
SEED=${2:-6}
IMAGE=${IMAGE:-nmpc-jazzy-px4:2026-11}
T=dry_$(date +%Y%m%d_%H%M%S)
OUTH=$HOME/nmpc_sim/logs/x500_sitl/cpp_bench_dry/$T
mkdir -p "$OUTH"
[ -x "$HOME/nmpc_sim/x500_cpp/build_jazzy/x500_node" ] || { echo "build x500_node for Jazzy first (docs/x500/cpp_node_plan.md)"; exit 1; }
docker run --rm --pull never --name x500-cpp-dry --network host --memory 3g --memory-swap 3g \
  -e ROS_DOMAIN_ID=77 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  -v "$REPO":/home/ubuntu/nmpc_hls:ro -v "$HOME/nmpc_sim/x500_cpp":/home/ubuntu/x500_cpp:ro -v "$OUTH":/out \
  -e REF="$REF" -e SEED="$SEED" "$IMAGE" bash -c '
source /opt/ros/jazzy/setup.bash && source ~/px4_ws/install/setup.bash
set -u
A=~/nmpc_hls/app/x500
D=/out/c3n_${REF}_seed${SEED}
mkdir -p $D /out/mocap
SBIN=$(python3 -B -c "import sys; sys.path.insert(0, \"$A\"); import planner_cl as PC; PC.use_point(\"x500_est_h0\"); print(PC.solver_binary(8))")
python3 -u -B ~/nmpc_hls/app/kria-pynq/px4cl_server.py --backend cmodel --binary "$SBIN" --bind 127.0.0.1 --port 5770 \
  --log /out/server_solves.csv > /out/server.log 2>&1 &
SRV=$!
python3 -u -B $A/sitl/bench_mocap.py --inputs $A/params/bench --out /out/mocap > /out/mocap.log 2>&1 &
MOC=$!
sleep 3
python3 -u -B $A/sitl/bench_pub.py $A/params/bench/bench_hilw8_c3n_${REF}_seed${SEED}.npz --out $D --ready-file $D/.ready \
  > $D/bench_pub.log 2>&1 &
PUB=$!
for _ in $(seq 600); do [ -f $D/.ready ] && break; kill -0 $PUB 2>/dev/null || break; sleep 0.1; done
[ -f $D/.ready ] || { tail -5 $D/bench_pub.log; echo "bench_pub did not get ready"; kill $SRV $MOC; exit 1; }
~/x500_cpp/build_jazzy/x500_node --mode px4cl --ref $REF --yaw-mode tangent --seed $SEED --solver float \
  --charge-mode board_distribution --duration 60 --stall-at 0 --stall-s 1.0 --lead 0.0 --weights 8 \
  --px4cl-point x500_est_h0 --gt-topic /model/x500_est_mocap_0/odometry_gt --gt-off --remote 127.0.0.1:5770 \
  --ref-start --state-est n2b --charge-fixed 0.042 --gc-pause-active --lean-callbacks --system-time --out $D \
  > $D/arena.log 2>&1
echo "x500_node exit $?"
kill -INT $PUB 2>/dev/null; wait $PUB
kill -INT $MOC $SRV 2>/dev/null; sleep 1
python3 -B $A/sitl/cpp_arena.py $D | tail -1
grep -E "phase|done|HIL|ERROR" $D/arena.log | cut -c1-160 | tail -12
'
echo "output: $OUTH"
