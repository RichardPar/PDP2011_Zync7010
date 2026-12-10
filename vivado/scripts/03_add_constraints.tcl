# 03_add_constraints.tcl - add the physical pin XDC and the cpuclk timing XDC

set script_dir [file dirname [info script]]
set proj_dir   [file normalize "$script_dir/../pdp2011_zynq"]

open_project [file join $proj_dir "pdp2011_zynq.xpr"]

add_files -fileset constrs_1 -norecurse [file join $script_dir "pdp2011_zynq.xdc"]

# cpuclk timing - implementation only: it names cells inside zynq_top, which
# is synthesised out of context and so is a black box in top-level synthesis
set timing_xdc [file join $script_dir "pdp2011_timing.xdc"]
add_files -fileset constrs_1 -norecurse $timing_xdc
set_property USED_IN_SYNTHESIS false [get_files $timing_xdc]
set_property USED_IN_IMPLEMENTATION true [get_files $timing_xdc]

puts "03_add_constraints.tcl: done"
