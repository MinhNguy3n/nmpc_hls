############################################################
# G3a (X500 HIL, 2026-12-05): csim + csynth + C/RTL cosim of one particle IP of the PX4CL engine against its own C,
# with a fixed recorded PL stream (data.txt, app/x500/g3a_data.py). Synthesis settings as hls_script_px4cl_ips.tcl
# (xck26, 10 ns, m_axi_addr64=0, reset state; gen/cfg/include headers, PX4CL W3) on g3a/src/hls_pso.cpp, a copy whose
# synthesis view is identical to the original (preprocessed_diff.txt). The C side runs in the hardware's arithmetic
# (-DHW_ARITH_CSIM) with -DG3A_PORTS (initializeParticles_set's synthesized signature).
#   cd <run dir> && G3A_IP=1|2|3 vitis-run --mode hls --tcl ../hls_cosim_g3a.tcl     -> csim_out.txt, rtl_out.txt
############################################################
set here [file normalize [file dirname [info script]]]
set ip   $::env(G3A_IP)
set tops {1 initializeParticles_set 2 updateParticlesWithDuConstrains 3 detectGlobalMinimum}
set top  [dict get $tops $ip]
set src  [file normalize $here/../../source/src]
set c_flags "-D__VITIS__ -DPSO_CONFIG -DUSE_FAST_SIN_COS -DPX4CL_CONFIG -DPX4CL_W=3 -I${here}/include -I${here}/include/models -std=c++11 -Wno-unknown-pragmas"
set sim_flags "${c_flags} -DHW_ARITH_CSIM -DG3A_PORTS -DG3A_IP=${ip}"

open_project -reset proj_g3a_ip${ip}
set_top $top
add_files ${here}/src/hls_pso.cpp -cflags $c_flags -csimflags $sim_flags
add_files -tb ${here}/tb_g3a.cpp -cflags $sim_flags -csimflags $sim_flags
add_files -tb ${src}/aux_functions.cpp -cflags $sim_flags -csimflags $sim_flags
open_solution -reset "sol" -flow_target vivado
set_part {xck26-sfvc784-2LV-c}
create_clock -period 10.0 -name default
config_interface -m_axi_addr64=0
config_rtl -reset state
csim_design -argv "${here}/data.txt [pwd]/csim_out.txt"
csynth_design
cosim_design -rtl verilog -trace_level none -argv "${here}/data.txt [pwd]/rtl_out.txt"
close_project
