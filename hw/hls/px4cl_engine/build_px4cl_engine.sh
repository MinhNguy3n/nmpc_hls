#!/usr/bin/env bash
# The PX4CL engine (X500 HIL, H1, 2026-12-04): the five solver IPs at S x K with the PX4 closed-loop model, and a
# self-contained Slurm bundle of the same ILA debug platform as engine_3x24 / engine_10x40 (ARC worktree), with only
# the five HLS IPs replaced. Stages (in order):
#   headers   app/x500/build_px4cl.py --engine-headers: gen/cfg (four deployed IPs) and gen/eval (eval_multi.cpp):
#             source/include + model point POINT + the per-axis clamp + _n_S/_maxiter. hw/hls/source is never edited.
#   hls       Vitis HLS 2025.2 (this PC): the five IPs -> ip_repo/ (zips, unpacked); costF must be the interleaved
#             evaluator (particle_loop). About 5 min, a few GB.
#   bundle    hw/build/slurm_<NAME>/: build.tcl, vivado_synth_pre.tcl, hdl/, .fpgaignore and pseudorand_stream copied
#             byte-for-byte from the ARC worktree's hw/build/slurm_engine_3x24/ (read-only), the five IPs from
#             ip_repo/, README.md, MANIFEST.sha256.
#   validate  Vivado 2025.2 dry run of the bundle on this PC (build.tcl ... validate: validate_bd_design +
#             generate_target, about 5 min), in a scratch copy, so the bundle itself stays clean.
# Usage: build_px4cl_engine.sh [headers|hls|bundle|validate|all] ; environment: S (10), K (40), II (8), W (3),
#        POINT (x500_est_h0), NAME (px4cl_10x40)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
repo="$(cd "$here/../../.." && pwd)"
S="${S:-10}"; K="${K:-40}"; II="${II:-8}"; W="${W:-3}"; POINT="${POINT:-x500_est_h0}"; NAME="${NAME:-px4cl_10x40}"
# Per-build folders (W8 rebuild, 2026-12-05): the W3 build keeps gen/, ip_repo/, hls_build/; other W get their own.
SUF=$([ "$W" = 3 ] && echo "" || echo "_w$W")
GEN="${GEN:-$here/gen$SUF}"; IPR="${IPR:-$here/ip_repo$SUF}"; WORK="${WORK:-$here/hls_build$SUF}"
STAGE="${1:-all}"
ref="$repo/../arc-shared-rollout/hw/build/slurm_engine_3x24"
bundle="$repo/hw/build/slurm_$NAME"
IPS=(nmpc_solver_fsm nmpc_solver_init_s nmpc_solver_update_s nmpc_solver_costF nmpc_solver_global_minimum)
log() { echo "[$(date +%H:%M:%S)] $*"; }
busy() {
    if pgrep -af '[v]ivado|[v]itis|[x]sim|[a]iesim|[g]z sim' > /dev/null; then
        echo "refusing: another Vivado/Vitis/xsim/aiesim/Gazebo job runs (one heavy job at a time):" >&2
        pgrep -af '[v]ivado|[v]itis|[x]sim|[a]iesim|[g]z sim' | cut -c1-120 >&2; exit 1
    fi
}

stage_headers() {
    [ "$S" = 10 ] && [ "$K" = 40 ] || { echo "engine_headers writes 10 x 40 (the H0 SIL size)" >&2; exit 1; }
    /usr/bin/python3 -s "$repo/app/x500/build_px4cl.py" --w "$W" --point "$POINT" --engine-headers "$GEN"
}

stage_hls() {
    busy
    [ -f "$GEN/eval/include/models/model_pipe.hpp" ] || { echo "run the headers stage first" >&2; exit 1; }
    local ipr="$IPR" work="$WORK"
    rm -rf "$ipr" "$work"; mkdir -p "$ipr" "$work"
    log "HLS: five PX4CL IPs, ${S}x${K}, W$W, point $POINT, evaluator II $II -> $ipr"
    set +u; source /tools/Xilinx/2025.2/Vitis/settings64.sh >/dev/null 2>&1; set -u
    ( cd "$work" && ENGINE_CFG_INC="$GEN/cfg/include" ENGINE_EVAL_INC="$GEN/eval/include" ENGINE_II="$II" \
        ENGINE_IP_REPO="$ipr" PX4CL_W="$W" vitis-run --mode hls --tcl "$here/hls_script_px4cl_ips.tcl" > "$work/hls.log" 2>&1 ) \
        || { echo "HLS failed, see $work/hls.log" >&2; exit 1; }
    for ip in "${IPS[@]}"; do
        [ -s "$ipr/$ip.zip" ] || { echo "missing $ipr/$ip.zip" >&2; exit 1; }
        mkdir -p "$ipr/$ip"; unzip -q -o "$ipr/$ip.zip" -d "$ipr/$ip"
    done
    grep -rq "particle_loop" "$ipr/nmpc_solver_costF/hdl/verilog/" || { echo "costF IP is not the interleaved evaluator" >&2; exit 1; }
    for ip in "${IPS[@]}"; do
        local x="$work/$ip/solution_system/syn/report/csynth.xml"
        echo "  $ip: latency $(grep -oE '<(Best|Worst)-caseLatency>[0-9]+' "$x" | head -2 | sed 's/.*>//' | paste -sd-) cycles," \
             "BRAM $(grep -oE '<BRAM_18K>[0-9]+' "$x" | head -1 | sed 's/.*>//') DSP $(grep -oE '<DSP>[0-9]+' "$x" | head -1 | sed 's/.*>//')" \
             "FF $(grep -oE '<FF>[0-9]+' "$x" | head -1 | sed 's/.*>//') LUT $(grep -oE '<LUT>[0-9]+' "$x" | head -1 | sed 's/.*>//')"
    done | tee "$IPR/csynth_summary.txt"
    log "HLS done"
}

stage_bundle() {
    [ -s "$IPR/nmpc_solver_costF.zip" ] || { echo "run the hls stage first" >&2; exit 1; }
    ( cd "$ref" && sha256sum -c --quiet MANIFEST.sha256 ) || { echo "the reference bundle fails its own MANIFEST" >&2; exit 1; }
    rm -rf "$bundle"; mkdir -p "$bundle/hls/vitis_ip_repo"
    cp -r "$ref/build.tcl" "$ref/vivado_synth_pre.tcl" "$ref/hdl" "$ref/.fpgaignore" "$bundle/"
    cp -r "$ref/hls/vitis_ip_repo/pseudorand_stream" "$bundle/hls/vitis_ip_repo/"
    [ -f "$ref/hls/vitis_ip_repo/pseudorand_stream.zip" ] && cp "$ref/hls/vitis_ip_repo/pseudorand_stream.zip" "$bundle/hls/vitis_ip_repo/"
    for ip in "${IPS[@]}"; do cp -r "$IPR/$ip" "$IPR/$ip.zip" "$bundle/hls/vitis_ip_repo/"; done
    cat > "$bundle/README.md" <<EOF
# $NAME platform build, self-contained (Slurm station) — X500 HIL H1, $(date -I)

The engine_3x24 bundle (ARC worktree \`hw/build/slurm_engine_3x24/\`: same ILA debug block design, interleaved
evaluator, \`build.tcl\`, \`vivado_synth_pre.tcl\`, \`hdl/\` and \`pseudorand_stream\` copied byte-for-byte) with the
five HLS IPs replaced by the PX4CL engine: PX4CL_CONFIG (n_U = 3), weights W$W, model point $POINT with the per-axis
acceleration clamp, S = $S particles, K = $K iterations, evaluator II $II (Vitis HLS 2025.2,
\`hw/hls/px4cl_engine/build_px4cl_engine.sh\` in worktree agent-a7f53c7be12d59b73).

Submit (from this folder, on the PC):
    fpga-submit submit -c 8 --mem=12G -- build.tcl $NAME 1
    fpga-submit log            # ends with the build summary
    fpga-submit fetch          # out/$NAME/: nmpc_solver_v2.xsa, timing_summary.rpt, utilization.rpt, ...
Check the files first: \`sha256sum -c --quiet MANIFEST.sha256\`.
EOF
    ( cd "$bundle" && find . -type f ! -name MANIFEST.sha256 ! -path './proj/*' ! -path './out/*' -print0 | sort -z \
        | xargs -0 sha256sum > MANIFEST.sha256 )
    # Everything but the five IPs and the README must equal the reference bundle.
    ( cd "$bundle" && for f in build.tcl vivado_synth_pre.tcl; do cmp -s "$f" "$ref/$f" || { echo "$f differs" >&2; exit 1; }; done
      diff -rq hdl "$ref/hdl" > /dev/null && diff -rq hls/vitis_ip_repo/pseudorand_stream "$ref/hls/vitis_ip_repo/pseudorand_stream" > /dev/null ) \
        || { echo "bundle copy differs from the reference" >&2; exit 1; }
    log "bundle: $bundle ($(du -sh "$bundle" | cut -f1)); MANIFEST $(wc -l < "$bundle/MANIFEST.sha256") files"
}

stage_validate() {
    busy
    [ -f "$bundle/build.tcl" ] || { echo "run the bundle stage first" >&2; exit 1; }
    local scratch="$repo/hw/build/validate_$NAME"
    rm -rf "$scratch"; cp -r "$bundle" "$scratch"
    log "Vivado 2025.2 validate dry run in $scratch (about 5 min)"
    set +u; source /tools/Xilinx/2025.2/Vivado/settings64.sh >/dev/null 2>&1; set -u
    ( cd "$scratch" && systemd-run --user --scope -q -p MemoryMax=8G -p MemorySwapMax=0 \
        vivado -mode batch -nojournal -log "$scratch/vivado_validate.log" -source build.tcl -tclargs "$NAME" 1 validate > /dev/null ) \
        || { echo "validate failed, see $scratch/vivado_validate.log" >&2; exit 1; }
    grep -E "^==> " "$scratch/vivado_validate.log" | sed 's/^/  /'
    log "validate done: $scratch/out/$NAME/"
}

case "$STAGE" in
    headers) stage_headers ;; hls) stage_hls ;; bundle) stage_bundle ;; validate) stage_validate ;;
    all) stage_headers; stage_hls; stage_bundle; stage_validate ;;
    *) echo "unknown stage $STAGE" >&2; exit 2 ;;
esac
