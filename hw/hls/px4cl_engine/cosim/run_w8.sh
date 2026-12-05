#!/usr/bin/env bash
# W8 board rebuild (2026-12-05): the evaluator cosim gate as H1, on the H1 records, with the W8 headers (gen_w8,
# PX4CL_W 8): the engine evaluator (all 4 records, one run) and the deployed evaluator (one record per run: its xsim
# grows by > 1 GB per call). Gate: RTL(engine) vs RTL(deployed) on call 0 (inputs independent of any C run). Sequential,
# each run in an 8 GB-capped scope; refuses while another heavy job runs.
set -uo pipefail
here="$(cd "$(dirname "$0")" && pwd)"; eng="$(cd "$here/.." && pwd)"
busy() { pgrep -af '[v]ivado|[v]itis-run|[x]sim|[a]iesim|[g]z sim' > /dev/null && { echo "refusing: a heavy job runs"; exit 1; }; return 0; }
src="source /tools/Xilinx/2025.2/Vitis/settings64.sh >/dev/null 2>&1"
busy
new="$here/run_new_w8"; rm -rf "$new"; mkdir -p "$new"; cd "$new"
systemd-run --user --scope -q -p MemoryMax=8G -p MemorySwapMax=0 bash -c "$src; PX4CL_GEN=$eng/gen_w8 PX4CL_W=8 EVAL_DUT=new PX4CL_NREC=4 PX4CL_RECORDS=$here/records.txt nice -n 5 vitis-run --mode hls --tcl $eng/hls_cosim_px4cl.tcl > run.log 2>&1; echo exit \$? >> run.log"
echo "engine (W8): $(grep -c 'co-simulation finished: PASS' run.log) PASS; latency $(grep -h Verilog proj_*/sol/sim/report/*cosim.rpt | awk -F'|' '{print $4"/"$5"/"$6}' | tr -d ' ')" | tee "$here/w8.summary"
for i in 0 1 2 3; do
    busy
    run="$here/run_ref_w8_r$i"; rm -rf "$run"; mkdir -p "$run"; cd "$run"
    systemd-run --user --scope -q -p MemoryMax=8G -p MemorySwapMax=0 bash -c "$src; PX4CL_GEN=$eng/gen_w8 PX4CL_W=8 EVAL_DUT=ref PX4CL_NREC=1 PX4CL_RECORDS=$here/records_r$i.txt nice -n 5 vitis-run --mode hls --tcl $eng/hls_cosim_px4cl.tcl > run.log 2>&1; echo exit \$? >> run.log"
    if grep -q "co-simulation finished: PASS" run.log; then
        if cmp -s <(grep '^r0 c0 ' rtl_out.txt | sed 's/^r0 /R /') <(grep "^r$i c0 " "$new/rtl_out.txt" | sed "s/^r$i /R /"); then
            v="IDENTICAL on call 0 ($(grep -c '^r0 c0 ' rtl_out.txt) words)"; else v="DIFFERENT on call 0"; fi
    else v="INCOMPLETE (cosim did not pass)"; fi
    echo "record $i: RTL(engine) vs RTL(deployed), W8: $v; deployed latency $(grep -h Verilog proj_*/sol/sim/report/*cosim.rpt | awk -F'|' '{print $4"/"$5"/"$6}' | tr -d ' ')" | tee -a "$here/w8.summary"
done
