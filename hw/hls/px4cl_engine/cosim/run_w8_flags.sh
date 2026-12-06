#!/usr/bin/env bash
# Consistency rule v2, the last flag (2026-12-06, go-k2-hilk-delay-stress section 2): one evaluator cosim (engine, W8
# headers) on 6 HIL W8 seed-6 ticks with the board's own Q17.15 inputs and plans (records_flags.txt, written by
# app/x500/v2_floor.py flag-records): R1 k 786, k 237; R2 k 400, 567, 600, 700. Compared by v2_floor.py flag-evaluate
# (RTL particle 0 vs the board's J_pl). One xsim in an 8 GB-capped scope; refuses while another heavy job runs.
set -uo pipefail
here="$(cd "$(dirname "$0")" && pwd)"; eng="$(cd "$here/.." && pwd)"
pgrep -af '[v]ivado|[v]itis-run|[x]sim|[a]iesim|[g]z sim' > /dev/null && { echo "refusing: a heavy job runs"; exit 1; }
src="source /tools/Xilinx/2025.2/Vitis/settings64.sh >/dev/null 2>&1"
run="$here/run_new_w8_flags"; rm -rf "$run"; mkdir -p "$run"; cd "$run"
systemd-run --user --scope -q -p MemoryMax=8G -p MemorySwapMax=0 bash -c "$src; PX4CL_GEN=$eng/gen_w8 PX4CL_W=8 EVAL_DUT=new PX4CL_NREC=6 PX4CL_RECORDS=$here/records_flags.txt nice -n 5 vitis-run --mode hls --tcl $eng/hls_cosim_px4cl.tcl > run.log 2>&1; echo exit \$? >> run.log"
echo "engine (W8) on records_flags.txt: $(grep -c 'co-simulation finished: PASS' run.log) PASS; latency $(grep -h Verilog proj_*/sol/sim/report/*cosim.rpt | awk -F'|' '{print $4"/"$5"/"$6}' | tr -d ' ')" | tee "$here/w8_flags.summary"
