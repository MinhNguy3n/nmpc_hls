############################################################
# The five solver IPs of the PX4CL engine (X500 HIL, H1, 2026-12-04). A copy of
# proto_arc/hls_script_engine_ips.tcl (sha256 in UPSTREAM.sha256: same part, clocks, vendors, version 1.0,
# m_axi_addr64=0, reset state, ip_catalog export, the same five tops), with three changes only:
#   - PX4CL_CONFIG and PX4CL_W (default 3) instead of SNIFFBOT_CONFIG: n_U = 3, the PX4 closed-loop model;
#   - the header sets of app/x500/build_px4cl.py --engine-headers (model point, per-axis clamp, _n_S, _maxiter);
#   - eval_multi.cpp is this folder's frozen copy; the four other IPs are this worktree's source/src/hls_pso.cpp
#     (identical to arc-shared-rollout's).
# Driven by build_px4cl_engine.sh; environment:
#   ENGINE_CFG_INC, ENGINE_EVAL_INC, ENGINE_II, ENGINE_IP_REPO as in the original; PX4CL_W (default 3).
############################################################
set here     [file normalize [file dirname [info script]]]
set src_path [file normalize $here/../source/src]
set cfg_inc  $::env(ENGINE_CFG_INC)
set eval_inc $::env(ENGINE_EVAL_INC)
set ii       $::env(ENGINE_II)
set ip_path  $::env(ENGINE_IP_REPO)
set w        [expr {[info exists ::env(PX4CL_W)] ? $::env(PX4CL_W) : 3}]
set only     [expr {[info exists ::env(ENGINE_ONLY)] ? $::env(ENGINE_ONLY) : ""}]
set model_defs "-DPX4CL_CONFIG -DPX4CL_W=${w}"

proc createVitisPrj {prj_name prj_top} {
    global here src_path cfg_inc eval_inc ii ip_path model_defs
    open_project -reset $prj_name
    if {$prj_name eq "nmpc_solver_costF"} {
        set c_flags "-D__VITIS__ -DPSO_CONFIG -DUSE_FAST_SIN_COS ${model_defs} -DPROTO_II=${ii} -I${here} -I${eval_inc} -I${eval_inc}/models -std=c++11 -Wno-unknown-pragmas"
        add_files ${here}/eval_multi.cpp -cflags $c_flags
    } else {
        set c_flags "-D__VITIS__ -DPSO_CONFIG -DUSE_FAST_SIN_COS -I${cfg_inc} -I${cfg_inc}/models -std=c++11 -Wno-unknown-pragmas ${model_defs}"
        add_files ${src_path}/hls_pso.cpp -cflags $c_flags
    }
    set_top $prj_top
    open_solution "solution_system" -flow_target vivado
    set_part {xck26-sfvc784-2LV-c}
    set clock_period 10.0
    set ip_vendor "tu-dresden_turun-yliopisto"
    if {$prj_name eq "nmpc_solver_costF"} { set clock_period 8.0; set ip_vendor "tu-dresden" }
    if {$prj_name eq "nmpc_solver_fsm"}   { set ip_vendor "tu-dresden" }
    create_clock -period $clock_period -name default
    config_interface -m_axi_addr64=0
    config_rtl -reset state
    config_export -display_name $prj_name -format ip_catalog -output $ip_path/$prj_name.zip -rtl verilog -vendor $ip_vendor -version 1.0
    csynth_design
    export_design -format ip_catalog
    close_project
}

foreach {prj_name prj_top} {
    nmpc_solver_fsm             pso_fsm
    nmpc_solver_init_s          initializeParticles_set
    nmpc_solver_update_s        updateParticlesWithDuConstrains
    nmpc_solver_costF           evaluateFitnessAndDetectLocalBest
    nmpc_solver_global_minimum  detectGlobalMinimum
} {
    if {$only ne "" && $only ne $prj_name} { continue }
    createVitisPrj $prj_name $prj_top
}
