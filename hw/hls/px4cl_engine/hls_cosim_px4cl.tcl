############################################################
# H1 (X500 HIL, 2026-12-04): csim + csynth + C/RTL cosim of the PX4CL engine's evaluator (eval_multi.cpp, the
# nmpc_solver_costF IP's source) with tb_px4cl_eval.cpp on recorded H0 inputs (cosim/records.txt). Settings as
# proto_arc/hls_eval.tcl (xck26, 8 ns, m_axi_addr64=0, reset state, II 8), with the PX4CL configuration, and the
# testbench/csim side in the hardware's arithmetic: -DHW_ARITH_CSIM -DHW_MODEL_HALF_CSIM (ap_fixed<32,17> PSO, half
# model). Dumps: csim_out.txt (C) and rtl_out.txt (RTL), compared with cmp by the caller.
#   cd <run dir> && PX4CL_NREC=4 [EVAL_DUT=new|ref] vitis-run --mode hls --tcl hls_cosim_px4cl.tcl
# EVAL_DUT=ref: the deployed evaluator (source/src/hls_pso.cpp) with gen/cfg/include (volatile kept), as
# proto_arc/hls_eval.tcl's ref, with -disable_deadlock_detection (the deployed xsim grows by > 1 GB per call). The
# C-vs-RTL dumps are not expected to be identical (known for both designs: ARC notes, 2026-11-19); the gate is
# RTL(new) vs RTL(ref), compared by the caller.
############################################################
set here [file normalize [file dirname [info script]]]
set dut  [expr {[info exists ::env(EVAL_DUT)] ? $::env(EVAL_DUT) : "new"}]
set gen  [expr {[info exists ::env(PX4CL_GEN)] ? [file normalize $::env(PX4CL_GEN)] : "$here/gen"}]
set inc  [expr {$dut eq "new" ? "$gen/eval/include" : "$gen/cfg/include"}]
set w    [expr {[info exists ::env(PX4CL_W)] ? $::env(PX4CL_W) : 3}]
set src  [file normalize $here/../source/src]
set rec  [expr {[info exists ::env(PX4CL_RECORDS)] ? [file normalize $::env(PX4CL_RECORDS)] : "$here/cosim/records.txt"}]
set nrec [expr {[info exists ::env(PX4CL_NREC)] ? $::env(PX4CL_NREC) : 4}]
set c_flags "-D__VITIS__ -DPSO_CONFIG -DUSE_FAST_SIN_COS -DPX4CL_CONFIG -DPX4CL_W=${w} -DPROTO_II=8 -I${here} -I${inc} -I${inc}/models -std=c++11 -Wno-unknown-pragmas"
# The deployed set keeps `volatile`, which the C++ half emulation cannot assign: its C side runs the model in float
# (as proto_arc/hls_eval.tcl, -DHW_ARITH_CSIM only) and only its RTL dump is used.
set tb_flags "${c_flags} -DHW_ARITH_CSIM[expr {$dut eq "new" ? " -DHW_MODEL_HALF_CSIM" : ""}]"

open_project -reset proj_px4cl_eval_${dut}
set_top evaluateFitnessAndDetectLocalBest
if {$dut eq "new"} {
    add_files ${here}/eval_multi.cpp -cflags $c_flags -csimflags $tb_flags
    set cosim_opts ""
} else {
    add_files ${src}/hls_pso.cpp -cflags $c_flags -csimflags $tb_flags
    add_files -tb ${src}/hls_nonlinear_solver.cpp -cflags $tb_flags -csimflags $tb_flags
    set cosim_opts "-disable_deadlock_detection"
}
add_files -tb ${here}/tb_px4cl_eval.cpp -cflags $tb_flags -csimflags $tb_flags
add_files -tb ${src}/aux_functions.cpp -cflags $tb_flags -csimflags $tb_flags
open_solution -reset "sol" -flow_target vivado
set_part {xck26-sfvc784-2LV-c}
create_clock -period 8.0 -name default
config_interface -m_axi_addr64=0
config_rtl -reset state

if {$dut eq "new"} { csim_design -argv "${rec} [pwd]/csim_out.txt ${nrec}" }
csynth_design
cosim_design -rtl verilog -trace_level none {*}$cosim_opts -argv "${rec} [pwd]/rtl_out.txt ${nrec}"
close_project
