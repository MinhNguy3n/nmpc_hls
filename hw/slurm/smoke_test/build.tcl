# Non-project Vivado flow: synthesis, implementation, reports, bitstream.
# Copy this file into a project as build.tcl and edit the four settings below.
# The job script sets general.maxThreads from --cpus-per-task before sourcing it.
# The default part is the Kria K26, which the free licence covers.
set part   xck26-sfvc784-2LV-c
set top    blinky
set srcdir src
set outdir out

set here [file dirname [file normalize [info script]]]
cd $here
file mkdir $outdir

set hdl [concat [glob -nocomplain $srcdir/*.v] [glob -nocomplain $srcdir/*.sv]]
set vhd [glob -nocomplain $srcdir/*.vhd]
set xdc [glob -nocomplain $srcdir/*.xdc]
if {[llength $hdl]} { read_verilog -sv $hdl }
if {[llength $vhd]} { read_vhdl $vhd }
if {[llength $xdc]} { read_xdc $xdc }

synth_design -top $top -part $part
write_checkpoint -force $outdir/post_synth.dcp
report_utilization -file $outdir/util_synth.rpt

opt_design
place_design
phys_opt_design
route_design
write_checkpoint -force $outdir/post_route.dcp
report_timing_summary -max_paths 10 -file $outdir/timing.rpt
report_utilization -file $outdir/util.rpt
report_power -file $outdir/power.rpt

# The smoke test has no pin constraints; let it make a bitstream anyway.
# Remove these two lines in a real design.
set_property SEVERITY {Warning} [get_drc_checks NSTD-1]
set_property SEVERITY {Warning} [get_drc_checks UCIO-1]

if {[string match -nocase "versal*" [get_property ARCHITECTURE [get_parts $part]]]} {
    write_device_image -force $outdir/$top.pdi
} else {
    write_bitstream -force $outdir/$top.bit
}
puts "BUILD_OK [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]] ns worst setup slack"
