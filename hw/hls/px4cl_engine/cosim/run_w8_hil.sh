#!/usr/bin/env bash
# Consistency rule v2 (2026-12-06, go-rule-v2-real-link section 2.1): one extra evaluator cosim (engine, W8 headers)
# on 4 HIL tick inputs with J < 0.01 (records_hil.txt, written by app/x500/v2_floor.py records), so that the LSB floor
# k is measured where the HIL flags occurred. One xsim in an 8 GB-capped scope; refuses while another heavy job runs.
# Compared afterwards by app/x500/v2_floor.py evaluate (RTL vs C and vs the bench half C model, per valid word).
set -uo pipefail
here="$(cd "$(dirname "$0")" && pwd)"; eng="$(cd "$here/.." && pwd)"
pgrep -af '[v]ivado|[v]itis-run|[x]sim|[a]iesim|[g]z sim' > /dev/null && { echo "refusing: a heavy job runs"; exit 1; }
src="source /tools/Xilinx/2025.2/Vitis/settings64.sh >/dev/null 2>&1"
run="$here/run_new_w8_hil"; rm -rf "$run"; mkdir -p "$run"; cd "$run"
systemd-run --user --scope -q -p MemoryMax=8G -p MemorySwapMax=0 bash -c "$src; PX4CL_GEN=$eng/gen_w8 PX4CL_W=8 EVAL_DUT=new PX4CL_NREC=4 PX4CL_RECORDS=$here/records_hil.txt nice -n 5 vitis-run --mode hls --tcl $eng/hls_cosim_px4cl.tcl > run.log 2>&1; echo exit \$? >> run.log"
echo "engine (W8) on records_hil.txt: $(grep -c 'co-simulation finished: PASS' run.log) PASS; latency $(grep -h Verilog proj_*/sol/sim/report/*cosim.rpt | awk -F'|' '{print $4"/"$5"/"$6}' | tr -d ' ')" | tee "$here/w8_hil.summary"
