#!/usr/bin/env bash
# G3a: the three particle-IP cosims, one at a time, each in a MemoryMax-capped scope (8 GB); bit-exact csim vs RTL dump
# per IP is the pass. Refuses while another Vivado/Vitis/xsim/aiesim/Gazebo job runs.
#   hw/hls/px4cl_engine/g3a/run_g3a.sh [1 2 3]          -> run_ip<N>_<time>/, SUMMARY.txt
set -uo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
IPS=("${@:-1 2 3}"); IPS=(${IPS[@]})
set +u; source /tools/Xilinx/2025.2/Vitis/settings64.sh >/dev/null 2>&1; set -u
for ip in "${IPS[@]}"; do
    if pgrep -af '[v]ivado|[v]itis-run|[x]sim|[a]iesim|[g]z sim' > /dev/null; then
        echo "refusing: another heavy job runs"; pgrep -af '[v]ivado|[v]itis-run|[x]sim|[a]iesim|[g]z sim' | cut -c1-120; exit 1
    fi
    d="$here/run_ip${ip}_$(date +%Y%m%d_%H%M%S)"; mkdir -p "$d"
    echo "[$(date +%H:%M:%S)] IP $ip -> $d"
    ( cd "$d" && G3A_IP=$ip systemd-run --user --scope -q -p MemoryMax=8G -p MemorySwapMax=0 \
        vitis-run --mode hls --tcl "$here/hls_cosim_g3a.tcl" > "$d/hls.log" 2>&1 )
    rc=$?
    if [ -s "$d/csim_out.txt" ] && [ -s "$d/rtl_out.txt" ]; then
        if cmp -s "$d/csim_out.txt" "$d/rtl_out.txt"; then res="BIT-EXACT ($(wc -l < "$d/csim_out.txt") lines)"
        else res="DIFFERENT: $(diff "$d/csim_out.txt" "$d/rtl_out.txt" | grep -c '^<') lines; first: $(diff "$d/csim_out.txt" "$d/rtl_out.txt" | grep -m1 '^<')"; fi
    else res="NO DUMP (rc $rc, see $d/hls.log)"; fi
    lat=$(grep -oE 'Verilog\|\s+Pass\|[^|]*\|[^|]*\|[^|]*' "$d/hls.log" | head -1)
    echo "IP $ip: $res; cosim: ${lat:-n/a}" | tee -a "$here/SUMMARY.txt"
done
