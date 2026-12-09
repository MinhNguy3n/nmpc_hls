#!/bin/bash
# Node profiling replay on the KV260 (2026-12-06, go-node-speed-hilk section 3.1), run by the user ON THE BOARD:
#   bash ~/x500_hil/hilk/app/kria-pynq/board_px4cl/replay_board.sh [profile|final|session3|session4] [SERVER]
#   (default: profile, SERVER 10.42.0.29:5760)
# No Gazebo, no DDS, no ROS: the node (arena_node.py) runs on fake_ros.py with the recorded HIL W8 inputs
# (params/replay/hilw8_R{1,2}_seed6.npz), paced at RTF 1 (a 50 ms tick in wall time). Per reference:
#   stub         the server replaced by the recorded replies (the node's own work)
#   stub_nolog   the same with the per-tick solves/ticks/tickx rows off
#   live         the W8 server on this board (serve_px4cl.sh overlay-px4cl-w8 must be running), real RTT
# plus R1 stub under cProfile. About 6 min. Results: ~/x500_hil/replay_runs/<time>/ and <time>.tar.gz next to it.
# final (board session 2, the sped-up node, 3.3): per reference stub, live, and live with the switch interval at
# 0.5 ms (live_si); the live ready times (d_node + RTT) of R1 + R2 are pooled into the charge-sample files
# params/hilk_charge_board_si0.csv and _si0005.csv (for HIL-K if ready p99 > 30.4 ms; copies in the results). ~5 min.
# session3 (go-fixed-charge-hilk 3.4): R1 + R2 live with the HIL-K node options (--charge-fixed 0.037
# --gc-pause-active); prints d_node (median/p99/max), ready p99, the late fraction against 37 ms, the RTT overhead,
# and the GC log (collections, full ones, the longest). ~2 min.
# session4 (go-gc-freeze-hilk-rerun 3.1, rule as clarified in go-replay-rule-hilk 1): the same runs, plus the RSS
# points and the stall report; prints "STOP" if a full (gen 2) collection starts at or after the node's first
# callback and before the run's end (the after-run RSS collection excluded), if the markers are missing, or if the
# max d_node exceeds 12 ms; otherwise "PASS".
# identity "NODE_ARGS" (go-rtt-diagnostic-session 3.2, before runs B and C): the 60-tick slice in lockstep with the
# recorded replies (no server needed) under the given node options, against the staged reference
# (params/replay/slice_R1_seed6_60_identity_ref.npz); prints "IDENTITY PASS" or "IDENTITY FAIL". Run it in the
# board state of the run that follows (e.g. with cpu-sleep-0 disabled for C). ~1 min. Since 2026-12-07 it also runs
# sitl/lean_check.py (the lean callbacks' conversions against the originals, bit for bit, on this board's numpy).
# Refuses if a uXRCE-DDS agent runs (the 6C must be off or TELEM2 unplugged) or the server is not answering.
set -uo pipefail
MODE=${1:-profile}
SERVER=${2:-10.42.0.29:5760}
case "$MODE" in profile|final|session3|session4|identity) ;; *) echo "usage: replay_board.sh [profile|final|session3|session4|identity] [SERVER | NODE_ARGS]"; exit 1 ;; esac
APP=~/x500_hil/hilk/app/x500
[ -f "$APP/sitl/node_replay.py" ] || { echo "missing $APP/sitl/node_replay.py: stage first (stage_hilk.sh)"; exit 1; }
if [ "$MODE" = identity ]; then
  NA=${2:-}
  O=~/x500_hil/replay_runs/identity_$(date +%Y%m%d_%H%M%S)
  mkdir -p "$O"
  echo "identity replay: node options '$NA' (stub replies, lockstep, 60 ticks)"
  python3 -u "$APP/sitl/node_replay.py" "$APP/params/replay/slice_R1_seed6_60.npz" "$O/rep" --clock lockstep \
    --node-args="$NA" > "$O/replay.log" 2>&1 || { tail -5 "$O/replay.log"; echo "IDENTITY FAIL (the replay failed)"; exit 1; }
  cd "$APP/sitl" && python3 - "$APP/params/replay/slice_R1_seed6_60_identity_ref.npz" "$O/rep/identity.npz" <<'PY'
import sys
import node_replay as NR
r = NR.compare_identity(sys.argv[1], sys.argv[2])
print({k: r[k] for k in r if k != "detail"})
print("IDENTITY PASS" if r["pass"] and r["ticks"] == 60 else "IDENTITY FAIL")
sys.exit(0 if r["pass"] and r["ticks"] == 60 else 1)
PY
  rc=$?
  # (2026-12-07) the lean callbacks' building blocks against the originals on this board's numpy
  python3 "$APP/sitl/lean_check.py" --inputs "$APP/params/bench" || rc=1
  exit $rc
fi
if pgrep -af '[M]icroXRCEAgent|[m]icro-xrce-dds-agent|[m]icroxrce' >/dev/null; then
  echo "REFUSED: a uXRCE-DDS agent runs on the board (the 6C must be off or TELEM2 unplugged)"; exit 1
fi
if pgrep -af '[g]z sim|[a]rena_node.py|[h]ilk_runner.py' >/dev/null; then
  echo "REFUSED: a Gazebo, arena_node or hilk_runner process runs; stop it first"; exit 1
fi
python3 - "$SERVER" <<'EOF' || { echo "REFUSED: no solve server on $SERVER (start serve_px4cl.sh overlay-px4cl-w8)"; exit 1; }
import socket, sys
h, p = sys.argv[1].rsplit(":", 1)
s = socket.create_connection((h, int(p)), timeout=3); l = s.makefile().readline(); s.close()
print("server:", l.strip()); sys.exit(0 if "model=px4cl_x500_est_h0_W8_axis" in l else 1)
EOF
T=${MODE}_$(date +%Y%m%d_%H%M%S)
OUT=~/x500_hil/replay_runs/$T
mkdir -p "$OUT"
{ uname -a; nproc; python3 -c "import numpy, sys; print(sys.version); print('numpy', numpy.__version__)"; } > "$OUT/env.txt" 2>&1
run() {   # name inputs args...
  local n=$1 inp=$2; shift 2
  echo "=== $(date +%H:%M:%S) $n"
  python3 -u "$APP/sitl/node_replay.py" "$APP/params/replay/$inp" "$OUT/$n" "$@" > "$OUT/$n.log" 2>&1
  local rc=$?
  echo "    exit $rc ($(grep -o '"ticks": [0-9]*' "$OUT/$n/replay_summary.json" 2>/dev/null | head -1))"
  if [ $rc -ne 0 ] || [ ! -f "$OUT/$n/replay_summary.json" ]; then   # stop at the first failure (no charge files)
    tail -5 "$OUT/$n.log"
    tar -C ~/x500_hil/replay_runs -czf ~/x500_hil/replay_runs/$T.tar.gz "$T"
    echo "STOPPED: $n failed; log above; results so far: ~/x500_hil/replay_runs/$T.tar.gz"
    exit 1
  fi
}
LIVE=(--clock paced --solver "$SERVER" --remote-model px4cl_x500_est_h0_W8_axis)
if [ "$MODE" = profile ]; then
  for R in R1 R2; do
    I=hilw8_${R}_seed6.npz
    run "${R}_stub" "$I" --clock paced
    run "${R}_stub_nolog" "$I" --clock paced --no-tick-logs
    run "${R}_live" "$I" "${LIVE[@]}"
  done
  run R1_stub_profile hilw8_R1_seed6.npz --clock paced --profile
elif [ "$MODE" = session3 ] || [ "$MODE" = session4 ]; then
  for R in R1 R2; do
    run "${R}_live_f" "hilw8_${R}_seed6.npz" "${LIVE[@]}" --gc-log --node-args="--charge-fixed 0.037 --gc-pause-active"
  done
  python3 - "$OUT" <<'PY'
import json, sys, numpy as np
stops = []
for r in ("R1", "R2"):
    st = np.load(f"{sys.argv[1]}/{r}_live_f/stages.npz")["a"]
    dn = 1e3 * ((st[:, 5] - st[:, 1]) + (st[:, 7] - st[:, 6])); rdy = 1e3 * (st[:, 7] - st[:, 1])
    ov = 1e3 * (st[:, 6] - st[:, 5] - st[:, 9])
    print(f"{r}: ticks {len(st)}  d_node {np.median(dn):.1f}/{np.percentile(dn, 99):.1f}/{dn.max():.1f} ms  "
          f"ready p99 {np.percentile(rdy, 99):.1f} ms  late (>37 ms) {int((rdy > 37).sum())}  "
          f"RTT overhead p99 {np.percentile(ov, 99):.1f} ms")
    s = json.load(open(f"{sys.argv[1]}/{r}_live_f/replay_summary.json"))
    g, rs, sl = s.get("gc") or {}, s.get("rss") or {}, s.get("stalls") or {}
    print(f"    GC in the run: {g.get('collections')} collections, full (gen 2) {g.get('gen2')}, longest "
          f"{g.get('longest_ms', 0):.1f} ms; after the run: {g.get('after_run_full_collect_ms')} ms")
    gw = s.get("gc_where") or {}
    print(f"    full collections during the driver's message build: {gw.get('gen2_during_build')}, after the "
          f"node's first callback: {gw.get('gen2_after_first_callback')}")
    if rs:
        e = rs["end"]
        print(f"    RSS kB: enter active {rs.get('enter_active', {}).get('rss_kb')}, leave active "
              f"{rs.get('leave_active', {}).get('rss_kb')}, end {e.get('rss_kb')}; after-run collection frees "
              f"{(e.get('after_full_collect') or {}).get('collected')} objects")
    for k in ("callback_gap", "stream_gap"):
        m = sl.get(k) or {}
        print(f"    largest {k}: {m.get('gap_ms', float('nan')):.1f} ms at t_sim {m.get('t_sim', float('nan')):.2f} "
              f"({m.get('phase')})")
    # 3.1's stop rule (go-replay-rule-hilk 1): a generation-2 collection starting at or after the node's first
    # callback and before the end of the run (the after-run RSS collection excluded); markers missing -> stop
    fcb, b = gw.get("first_callback_wall"), gw.get("build_wall")
    try:
        gl = np.load(f"{sys.argv[1]}/{r}_live_f/gc_log.npz")["a"]
        aft = rs["end"]["after_full_collect"]["wall_start"]
        ev = sorted((e["wall"], e["event"][6:]) for e in json.load(open(f"{sys.argv[1]}/{r}_live_f/arena.json"))["events"]
                    if e["event"].startswith("phase "))
    except (OSError, KeyError, TypeError) as ex:
        gl = aft = None; ev = []
        print(f"    marker data missing: {ex!r}")
    if fcb is None or b is None or gl is None or aft is None:
        stops.append(f"{r}: the markers are missing (first callback {fcb}, build {b}); don't infer")
        continue
    late = gl[(gl[:, 2] == 2) & (gl[:, 0] >= fcb) & (gl[:, 0] < aft)]
    for g0, g1, _, _ in late:
        ph = ([n for w, n in ev if w <= g0] or ["preflight"])[-1]
        stops.append(f"{r}: a full collection after the first callback at {g0:.3f} s ({g0 - fcb:.2f} s after it), "
                     f"phase {ph}, {1e3 * (g1 - g0):.1f} ms")
    if dn.max() > 12:
        stops.append(f"{r}: max d_node {dn.max():.1f} ms > 12 ms")
print()
if stops:
    print("STOP: no plumbing run (don't start hilk_start.sh); report:")
    for x in stops:
        print("  " + x)
else:
    print("PASS (3.1): 0 full collections after the node's first callback in R1 and R2, max d_node <= 12 ms; "
          "start hilk_start.sh")
PY
else
  for R in R1 R2; do
    I=hilw8_${R}_seed6.npz
    run "${R}_stub" "$I" --clock paced
    run "${R}_live" "$I" "${LIVE[@]}" --write-ready-csv "$OUT/${R}_live_ready.csv"
    run "${R}_live_si" "$I" "${LIVE[@]}" --node-args="--switch-interval 0.0005" --write-ready-csv "$OUT/${R}_live_si_ready.csv"
  done
  for v in "live:si0" "live_si:si0005"; do                  # pooled R1 + R2 charge samples (one header)
    n=${v%%:*}; tag=${v##*:}
    { grep '^#' "$OUT/R1_${n}_ready.csv"; grep '^#' "$OUT/R2_${n}_ready.csv"; echo solve_call_seconds;
      grep -h '^[0-9]' "$OUT/R1_${n}_ready.csv" "$OUT/R2_${n}_ready.csv"; } > "$OUT/hilk_charge_board_${tag}.csv"
    cp "$OUT/hilk_charge_board_${tag}.csv" "$APP/params/hilk_charge_board_${tag}.csv"
  done
fi
tar -C ~/x500_hil/replay_runs -czf ~/x500_hil/replay_runs/$T.tar.gz "$T"
echo "done: ~/x500_hil/replay_runs/$T.tar.gz"
