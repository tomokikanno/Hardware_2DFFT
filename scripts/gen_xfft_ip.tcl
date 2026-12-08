# =============================================================================
# File       : gen_xfft_ip.tcl
# Description: Generate AMD xfft_v9_1 (xfft_1024_fixed) IP for Versal HBM
#              (xcvh1582-vsva3697-2MP-e-S or xcv80-lsva4737-2MHP-e-S)
# =============================================================================
set_param general.maxThreads 4

set part_name "xcvh1582-vsva3697-2MP-e-S"
set out_dir   [file normalize [file join [file dirname [info script]] .. build ooc_fft2d ip]]

if {[llength $argv] >= 1} {
  set part_name [lindex $argv 0]
}
if {[llength $argv] >= 2} {
  set out_dir [lindex $argv 1]
}

file mkdir $out_dir
file delete -force "$out_dir/xfft_1024_fixed"

create_project -in_memory -part $part_name

create_ip -name xfft -vendor xilinx.com -library ip -version 9.1 \
  -module_name xfft_1024_fixed -dir $out_dir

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

generate_target {instantiation_template simulation synthesis} $ip
puts "Generated xfft_1024_fixed for $part_name in $out_dir/xfft_1024_fixed"
exit
