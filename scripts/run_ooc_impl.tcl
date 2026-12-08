# =============================================================================
# File       : run_ooc_impl.tcl
# Description: 400 MHz Out-of-Context (OOC) Synthesis + Place + Route Flow for
#              fft2d_hbm_subsystem on Versal HBM (xcvh1582 VHK158 & xcv80 V80).
# Usage      : vivado -mode batch -nojournal -log <log> -source scripts/run_ooc_impl.tcl \
#                -tclargs <part> <num_lanes> <run_name> [do_route: 1|0]
# =============================================================================
set_param general.maxThreads 4

set part_name "xcvh1582-vsva3697-2MP-e-S"
set num_lanes 1
set run_name  "vhk158_1lane"
set do_route  1

if {[llength $argv] >= 1} { set part_name [lindex $argv 0] }
if {[llength $argv] >= 2} { set num_lanes [lindex $argv 1] }
if {[llength $argv] >= 3} { set run_name  [lindex $argv 2] }
if {[llength $argv] >= 4} { set do_route  [lindex $argv 3] }

# リポジトリのルート（このスクリプトの1つ上）
set root_dir [file normalize [file join [file dirname [info script]] ..]]
set run_dir  "$root_dir/build/ooc_fft2d/$run_name"
set ip_dir   "$run_dir/ip"
file mkdir $run_dir
file mkdir $ip_dir
file delete -force "$ip_dir/xfft_1024_fixed"

puts "=================================================================="
puts "Running OOC Flow: run_name=$run_name part=$part_name NUM_LANES=$num_lanes do_route=$do_route"
puts "=================================================================="

create_project -in_memory -part $part_name

# 1. Generate AMD xfft_v9_1 IP (xfft_1024_fixed) for exact target part
create_ip -name xfft -vendor xilinx.com -library ip -version 9.1 \
  -module_name xfft_1024_fixed -dir $ip_dir

set ip [get_ips xfft_1024_fixed]
set_property -dict [list \
  CONFIG.transform_length {1024} \
  CONFIG.implementation_options {pipelined_streaming_io} \
  CONFIG.data_format {fixed_point} \
  CONFIG.input_width {16} \
  CONFIG.phase_factor_width {16} \
  CONFIG.scaling_options {scaled} \
  CONFIG.rounding_modes {convergent_rounding} \
  CONFIG.output_ordering {natural_order} \
  CONFIG.xk_index {false} \
  CONFIG.aresetn {true} \
  CONFIG.aclken {true} \
  CONFIG.throttle_scheme {nonrealtime} \
  CONFIG.target_clock_frequency {400} \
  CONFIG.memory_options_data {block_ram} \
  CONFIG.memory_options_reorder {block_ram} \
  CONFIG.number_of_stages_using_block_ram_for_data_and_phase_factors {1} \
] $ip

set_property GENERATE_SYNTH_CHECKPOINT 0 [get_files "$ip_dir/xfft_1024_fixed/xfft_1024_fixed.xci"]
generate_target synthesis $ip

# 2. Read SystemVerilog RTL Sources + Enable XPM Memories
auto_detect_xpm
set_property XPM_LIBRARIES {XPM_MEMORY} [current_project]

read_verilog -sv [list \
  "$root_dir/rtl/pkg/fft2d_pkg.sv" \
  "$root_dir/rtl/transpose/uram_strip_buf.sv" \
  "$root_dir/rtl/transpose/tile_transpose_fifo.sv" \
  "$root_dir/rtl/transpose/tile_prefetch_fifo.sv" \
  "$root_dir/rtl/dma/axi_tile_wr_master.sv" \
  "$root_dir/rtl/dma/axi_tile_rd_master.sv" \
  "$root_dir/rtl/dma/frame_pingpong_ctrl.sv" \
  "$root_dir/rtl/dma/axi_tile_arbiter.sv" \
  "$root_dir/rtl/core/fft2d_csr.sv" \
  "$root_dir/rtl/core/fft2d_lane.sv" \
  "$root_dir/rtl/top/fft2d_hbm_subsystem.sv" \
]

# 3. Create OOC XDC Clock Constraint (400 MHz = 2.500 ns + HD.CLK_SRC BUFGCE_X0Y0)
set xdc_file "$run_dir/ooc_400mhz.xdc"
set fp [open $xdc_file "w"]
puts $fp "create_clock -period 2.500 -name aclk \[get_ports aclk\]"
puts $fp "set_property HD.CLK_SRC BUFGCE_X0Y0 \[get_ports aclk\]"
close $fp
read_xdc -mode out_of_context $xdc_file

# 4. Out-of-Context Synthesis
synth_design -top fft2d_hbm_subsystem \
  -part $part_name \
  -mode out_of_context \
  -generic "NUM_LANES=$num_lanes" \
  -generic "N=1024" \
  -generic "TILE=32"

puts "Verified OOC HD.CLK_SRC = [get_property HD.CLK_SRC [get_ports aclk]]"

report_utilization -file "$run_dir/synth_utilization.rpt"
report_utilization -hierarchical -hierarchical_depth 4 -file "$run_dir/synth_utilization_hier.rpt"
report_timing_summary -max_paths 10 -file "$run_dir/synth_timing_summary.rpt"

# 5. Out-of-Context Implementation: opt_design -> place_design -> phys_opt_design -> route_design
if {$do_route} {
  opt_design
  place_design -clock_vtree_type intraSLR
  phys_opt_design
  route_design -directive AdvancedSkewModeling
  if {[get_property SLACK [get_timing_paths -max_paths 1 -setup]] < 0.0} {
    phys_opt_design -directive AggressiveExplore
    route_design -directive AdvancedSkewModeling
  }
  if {[get_property SLACK [get_timing_paths -max_paths 1 -hold]] < 0.0} {
    phys_opt_design -hold_fix
  }

  report_utilization -file "$run_dir/post_route_utilization.rpt"
  report_utilization -hierarchical -hierarchical_depth 4 -file "$run_dir/post_route_utilization_hier.rpt"
  report_timing_summary -max_paths 10 -file "$run_dir/post_route_timing_summary.rpt"
  report_timing -setup -max_paths 5 -file "$run_dir/post_route_critical_setup.rpt"
  report_timing -hold  -max_paths 5 -file "$run_dir/post_route_critical_hold.rpt"
  write_checkpoint -force "$run_dir/post_route_ooc.dcp"

  set wns [get_property SLACK [get_timing_paths -max_paths 1 -setup]]
  set whs [get_property SLACK [get_timing_paths -max_paths 1 -hold]]
  puts "=================================================================="
  puts "POST-ROUTE RESULT ($run_name, $part_name, NUM_LANES=$num_lanes): WNS = $wns ns, WHS = $whs ns"
  puts "=================================================================="
}

exit
