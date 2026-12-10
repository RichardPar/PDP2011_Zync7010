# pdp2011_timing.xdc - timing constraints for the PDP-11 CPU clock (cpuclk).
#
# cpuclk is not a PS clock: ddr_mem.vhd makes it in fabric, from a flip-flop
# (mem/cpuclk_i_reg) clocked by FCLK2 (clk_fpga_2, 142.857 MHz), and pauses it
# for as long as each AXI memory access takes. Without these constraints the
# whole CPU, MMU and every device (~3400 flops) is untimed: Vivado reports
# them as "no clock", and the placer has no reason to keep their paths short.
#
# The clock is modelled at its FASTEST shape - a bus cycle with no memory
# access. Memory cycles only stretch the low phase, which can only add slack.
#
#   high phase = HIGH aclk cycles           (st_rise .. st_high)
#   low phase  = LOW + 2 aclk cycles        (st_idle, st_sample, st_rise)
#
# HIGH and LOW are ddr_mem's generics min_high_cycles / min_low_cycles, set
# in zynq_top.vhd, and TCK is the period of FCLK2 (ps7_config_dict.tcl).
# KEEP ALL THREE IN STEP: change one, check the others.
#
# The core uses BOTH edges: the CPU on the rising edge, the MMU and devices
# on the falling one (unibus.vhd: nclk <= not clk). So the high phase budgets
# CPU -> MMU/device paths, and the low phase budgets the paths back.

set TCK  7.0
set HIGH 4
set LOW  2
set PER  [expr {$HIGH + $LOW + 2}]

create_generated_clock -name cpuclk \
   -source [get_pins system_i/zynq_top_0/inst/mem/cpuclk_i_reg/C] \
   -edges [list 1 [expr {1 + 2*$HIGH}] [expr {1 + 2*$PER}]] \
   [get_pins system_i/zynq_top_0/inst/mem/cpuclk_i_reg/Q]

# --- Crossings between cpuclk and the free-running clocks ------------------
# The AXI register bridges (sddisk, rh11 bridge, mscp, xusoft, xu) and the
# uart16550 links (FCLK0), and the diag block (FCLK2) all cross with 2-FF
# synchronisers and handshakes, so they only need a bound on skew between bits.
set_max_delay -datapath_only 10.0 -from [get_clocks cpuclk]     -to [get_clocks clk_fpga_0]
set_max_delay -datapath_only 10.0 -from [get_clocks clk_fpga_0] -to [get_clocks cpuclk]
set_max_delay -datapath_only $TCK -from [get_clocks cpuclk]     -to [get_clocks clk_fpga_2]
set_max_delay -datapath_only $TCK -from [get_clocks clk_fpga_2] -to [get_clocks cpuclk]
set_max_delay -datapath_only 20.0 -from [get_clocks cpuclk]     -to [get_clocks clk_fpga_1]
set_max_delay -datapath_only 20.0 -from [get_clocks clk_fpga_1] -to [get_clocks cpuclk]

# FCLK1 <-> FCLK2: bringup_diag syncs (clk50mhz-domain heartbeat into aclk)
set_max_delay -datapath_only $TCK  -from [get_clocks clk_fpga_1] -to [get_clocks clk_fpga_2]
set_max_delay -datapath_only 20.0  -from [get_clocks clk_fpga_2] -to [get_clocks clk_fpga_1]

# FCLK0 <-> FCLK2: zynq_top's aresetn synchroniser (aresetn_meta/_s, ASYNC_REG)
# and the dbg_status bits into axi_gpio_dbg (whose input is double-registered).
set_max_delay -datapath_only $TCK  -from [get_clocks clk_fpga_0] -to [get_clocks clk_fpga_2]
set_max_delay -datapath_only 10.0  -from [get_clocks clk_fpga_2] -to [get_clocks clk_fpga_0]

# The front panel samples the CPU address/data bus with single flops, for
# display only - a torn sample is a flicker, not a fault.
set_false_path -from [get_clocks cpuclk] \
   -to [get_cells -hier -filter {IS_SEQUENTIAL && NAME =~ system_i/zynq_top_0/inst/panel0/*}]

# --- ddr_mem: synchronous to cpuclk by construction ------------------------
# These override the generic crossing bounds above (a cell-level max delay
# is more specific than a clock-level one). Unlike those, these keep the
# clock skew in the analysis, which matters: cpuclk's own clock tree adds
# several ns on top of FCLK0's.
#
# CPU/MMU -> ddr_mem: st_sample registers the address and data
#   HIGH+LOW+1 aclk cycles after cpuclk rises (CPU-launched),
#   LOW+1      aclk cycles after it falls     (MMU/device-launched).
set_max_delay [expr {$TCK * ($HIGH + $LOW + 1)}] -rise_from [get_clocks cpuclk] \
   -to [get_cells -hier -filter {IS_SEQUENTIAL && NAME =~ system_i/zynq_top_0/inst/mem/*}]
set_max_delay [expr {$TCK * ($LOW + 1)}] -fall_from [get_clocks cpuclk] \
   -to [get_cells -hier -filter {IS_SEQUENTIAL && NAME =~ system_i/zynq_top_0/inst/mem/*}]

# ddr_mem -> CPU/devices: dati is registered in st_rdata and cpureset in
# st_idle, both at least 2 aclk cycles before cpuclk next rises (st_read_settle
# exists for exactly this), and neither changes again until 2+ cycles after
# the edge that samples it - so the default same-edge hold check is
# pessimistic and is relaxed.
set_max_delay [expr {$TCK * 2}] -from [get_cells -hier -filter {IS_SEQUENTIAL && NAME =~ system_i/zynq_top_0/inst/mem/*}] \
   -to [get_clocks cpuclk]
set_min_delay [expr {-$TCK * 2}] -from [get_cells -hier -filter {IS_SEQUENTIAL && NAME =~ system_i/zynq_top_0/inst/mem/*}] \
   -to [get_clocks cpuclk]
