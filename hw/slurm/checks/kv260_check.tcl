# Does this Vivado have what the KV260 engine platform (hw/hdl/nmpc_solver_v2_debug.tcl) pins?
#   sbatch --mem=4G /opt/fpga-slurm/vivado_job.sbatch kv260_check.tcl
# Prints one CHECK line per item; no project is written to disk.
puts "CHECK vivado [version -short]"
foreach bp {xilinx.com:kv260_som:part0:1.4 xilinx.com:kv260_som:*} {
    puts "CHECK board_part $bp -> [lsort [get_board_parts -quiet $bp]]"
}
puts "CHECK board_repo_paths [get_param board.repoPaths]"
create_project -in_memory -part xck26-sfvc784-2LV-c
foreach v {zynq_ultra_ps_e:3.5 smartconnect:1.0 axi_bram_ctrl:4.1 blk_mem_gen:8.4 proc_sys_reset:5.0 ila:6.2} {
    lassign [split $v :] name ver
    set want [get_ipdefs -quiet -all xilinx.com:ip:$name:$ver]
    set have [lsort [get_ipdefs -quiet -all xilinx.com:ip:$name:*]]
    puts "CHECK ip $name pinned=$ver [expr {[llength $want] ? "FOUND" : "MISSING"}] available=$have"
}
# The project script creates its runs with the 2025 flows; try exactly that.
set tmp [expr {[info exists ::env(TMPDIR)] ? $::env(TMPDIR) : [pwd]}]/kv260_check_proj
close_project
create_project -force kv260_check $tmp -part xck26-sfvc784-2LV-c
foreach {run flow parent} {s25 {Vivado Synthesis 2025} {} i25 {Vivado Implementation 2025} s25} {
    set args [list -name $run -part xck26-sfvc784-2LV-c -flow $flow -constrset constrs_1]
    if {$parent ne ""} { lappend args -parent_run $parent }
    if {[catch {create_run {*}$args} err]} { puts "CHECK flow {$flow} FAILED: $err" } else { puts "CHECK flow {$flow} OK" }
}
close_project
file delete -force $tmp
puts "CHECK done"
