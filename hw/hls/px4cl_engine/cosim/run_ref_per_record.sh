#!/usr/bin/env bash
# The deployed evaluator's RTL, one record (2 calls) per cosim: its xsim grows by > 1 GB per call, and one run of all
# four records was killed at call 5 of 8 under the 8 GB cap (failed_ref_all4_*). Sequential, memory-capped.
set -uo pipefail
here="$(cd "$(dirname "$0")" && pwd)"; eng="$(cd "$here/.." && pwd)"
new=$(ls -d "$here"/run_new_* | tail -1)
for i in 0 1 2 3; do
    run="$here/run_ref_r$i"; rm -rf "$run"; mkdir -p "$run"; cd "$run"
    systemd-run --user --scope -q -p MemoryMax=8G -p MemorySwapMax=0 bash -c "source /tools/Xilinx/2025.2/Vitis/settings64.sh >/dev/null 2>&1; EVAL_DUT=ref PX4CL_NREC=1 PX4CL_RECORDS=$here/records_r$i.txt nice -n 5 vitis-run --mode hls --tcl $eng/hls_cosim_px4cl.tcl > run.log 2>&1; echo exit \$? >> run.log"
    ok=$(grep -c "co-simulation finished: PASS" run.log)
    if [ "$ok" = 1 ] && [ "$(stat -c %Y rtl_out.txt)" -gt "$(stat -c %Y "$run/proj_px4cl_eval_ref/sol/syn/report/csynth.rpt" 2>/dev/null || echo 0)" ]; then
        if cmp -s <(sed 's/^r0 /R /' rtl_out.txt) <(grep "^r$i " "$new/rtl_out.txt" | sed "s/^r$i /R /"); then v="IDENTICAL ($(wc -l < rtl_out.txt) words)"; else v=DIFFERENT; fi
    else v="INCOMPLETE (cosim did not pass)"; fi
    echo "record $i: RTL(new) vs RTL(deployed): $v; latency $(grep -h Verilog proj_*/sol/sim/report/*cosim.rpt | awk -F'|' '{print $4"/"$5"/"$6}' | tr -d ' ')"
done
