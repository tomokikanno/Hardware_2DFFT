# ==============================================================================
# VHK158 Single-PDI Multi-MC HBM2e Benchmark Platform Build Script (Vivado 2025.2)
# Target Board : xilinx.com:vhk158:part0:1.2 (xcvh1582-vsva3697-2MP-e-S)
# Clock Domain : pl_clk_400m = 400 MHz (via CIPS pl0_ref_clk -> clk_wizard)
#
# Usage:
#    Synthesis + Post-Synth/Post-Opt Timing & Util Reports (default):
#     vivado -mode batch -source build_vhk158_bench.tcl
#    Full PDI + XSA Hardware Image Build:
#     vivado -mode batch -source build_vhk158_bench.tcl -tclargs --pdi
# ==============================================================================

set_param general.maxThreads 4

set script_dir [file dirname [file normalize [info script]]]
set repo_root  [file normalize "$script_dir/../.."]
set proj_name  "vhk158_hbm_bench"
set proj_dir   "$script_dir/vivado_proj"
set rpt_dir    "$script_dir/reports"
set bd_name    "vhk158_hbm_bench_bd"

set build_pdi 0
foreach arg $argv {
    if {$arg eq "--pdi"} {
        set build_pdi 1
    }
}

file mkdir $rpt_dir

puts "======================================================================"
puts " Creating Project: $proj_name"
puts " Part  : xcvh1582-vsva3697-2MP-e-S"
puts " Board : xilinx.com:vhk158:part0:1.2"
puts "======================================================================"

create_project $proj_name $proj_dir -part xcvh1582-vsva3697-2MP-e-S -force
set_property board_part xilinx.com:vhk158:part0:1.2 [current_project]

# Add Benchmark RTL Sources (SV core + Verilog-2001 BD Module Reference wrapper)
add_files -norecurse [list \
    "$repo_root/rtl/bench/hbm_bench_tg.sv" \
    "$repo_root/rtl/bench/hbm_bench_top.sv" \
    "$repo_root/rtl/bench/hbm_bench_top_wrapper.v" \
]
update_compile_order -fileset sources_1

# ==============================================================================
# Construct Block Design: vhk158_hbm_bench_bd
# ==============================================================================
create_bd_design $bd_name

# 1. Versal CIPS (VHK158 Board Preset, PMC + PS, JTAG Debug, PL0 RefClk, M_AXI_FPD)
set cips [create_bd_cell -type ip -vlnv xilinx.com:ip:versal_cips:* cips_0]
apply_bd_automation -rule xilinx.com:bd_rule:cips -config { \
    board_preset  {Yes} \
    boot_config   {Custom} \
    configure_noc {Add new AXI NoC} \
    debug_config  {JTAG} \
    design_flow   {Full System} \
    mc_type       {HBM} \
    num_mc_ddr    {None} \
    num_mc_hbm    {6} \
    pl_clocks     {1} \
    pl_resets     {1} \
} $cips

set ps_cfg [get_property CONFIG.PS_PMC_CONFIG $cips]
dict set ps_cfg PS_USE_M_AXI_FPD 1
dict set ps_cfg PMC_CRP_PL0_REF_CTRL_FREQMHZ 100
set_property CONFIG.PS_PMC_CONFIG $ps_cfg $cips

# 2. Clocking Wizard: 100 MHz pl0_ref_clk -> 400 MHz pl_clk_400m (BUFG)
set clkwiz [create_bd_cell -type ip -vlnv xilinx.com:ip:clk_wizard:* clk_wiz_400m]
set_property -dict [list \
    CONFIG.PRIM_SOURCE                     {No_buffer} \
    CONFIG.CLKOUT_DRIVES                   {BUFG,BUFG,BUFG,BUFG,BUFG,BUFG,BUFG} \
    CONFIG.CLKOUT_DYN_PS                   {None,None,None,None,None,None,None} \
    CONFIG.CLKOUT_MATCHED_ROUTING          {false,false,false,false,false,false,false} \
    CONFIG.CLKOUT_PORT                     {pl_clk_400m,clk_out2,clk_out3,clk_out4,clk_out5,clk_out6,clk_out7} \
    CONFIG.CLKOUT_REQUESTED_DUTY_CYCLE     {50.000,50.000,50.000,50.000,50.000,50.000,50.000} \
    CONFIG.CLKOUT_REQUESTED_OUT_FREQUENCY  {400.000,100.000,100.000,100.000,100.000,100.000,100.000} \
    CONFIG.CLKOUT_REQUESTED_PHASE          {0.000,0.000,0.000,0.000,0.000,0.000,0.000} \
    CONFIG.CLKOUT_USED                     {true,false,false,false,false,false,false} \
    CONFIG.USE_LOCKED                      {true} \
    CONFIG.USE_RESET                       {true} \
    CONFIG.RESET_TYPE                      {ACTIVE_LOW} \
] $clkwiz

connect_bd_net [get_bd_pins $cips/pl0_ref_clk] [get_bd_pins $clkwiz/clk_in1]
connect_bd_net [get_bd_pins $cips/pl0_resetn]  [get_bd_pins $clkwiz/resetn]

# 3. Processor System Resets:
#    - rst_fpd_100m : 100 MHz domain for CIPS M_AXI_FPD (PS9 MAXIGP0ACLK Fmax = 350 MHz on -2MP)
#    - rst_pl_400m  : 400 MHz domain for hbm_bench_0 & AXI NoC HBM_NMUs
set psr_100m [create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset:* rst_fpd_100m]
connect_bd_net [get_bd_pins $cips/pl0_ref_clk] [get_bd_pins $psr_100m/slowest_sync_clk]
connect_bd_net [get_bd_pins $cips/pl0_resetn]  [get_bd_pins $psr_100m/ext_reset_in]

set psr [create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset:* rst_pl_400m]
connect_bd_net [get_bd_pins $clkwiz/pl_clk_400m] [get_bd_pins $psr/slowest_sync_clk]
connect_bd_net [get_bd_pins $cips/pl0_resetn]    [get_bd_pins $psr/ext_reset_in]
connect_bd_net [get_bd_pins $clkwiz/locked]      [get_bd_pins $psr/dcm_locked]

# 4. Dual-Clock SmartConnect: CIPS M_AXI_FPD (100 MHz) -> s_axi_ctrl (400 MHz, 0xA400_0000, 64 KiB)
set smc [create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect:* smartconnect_ctrl]
set_property -dict [list \
    CONFIG.NUM_SI   {1} \
    CONFIG.NUM_MI   {1} \
    CONFIG.NUM_CLKS {2} \
] $smc

connect_bd_net [get_bd_pins $cips/pl0_ref_clk]              [get_bd_pins $cips/m_axi_fpd_aclk]
connect_bd_net [get_bd_pins $cips/pl0_ref_clk]              [get_bd_pins $smc/aclk]
connect_bd_net [get_bd_pins $clkwiz/pl_clk_400m]            [get_bd_pins $smc/aclk1]
connect_bd_net [get_bd_pins $psr_100m/interconnect_aresetn] [get_bd_pins $smc/aresetn]
connect_bd_intf_net [get_bd_intf_pins $cips/M_AXI_FPD]      [get_bd_intf_pins $smc/S00_AXI]

# 5. Instantiate hbm_bench_top_wrapper via Vivado BD Module Reference
set bench [create_bd_cell -type module -reference hbm_bench_top_wrapper hbm_bench_0]
connect_bd_net [get_bd_pins $clkwiz/pl_clk_400m]      [get_bd_pins $bench/aclk]
connect_bd_net [get_bd_pins $psr/peripheral_aresetn]  [get_bd_pins $bench/aresetn]
connect_bd_intf_net [get_bd_intf_pins $smc/M00_AXI]   [get_bd_intf_pins $bench/s_axi_ctrl]

# ==============================================================================
# 6. Configure AXI NoC: Single-PDI Multi-MC HBM2e Matrix (MC0..MC5 = 12 PCs)
#    - MC0 (HBM00/01): ROW_BANK_COLUMN_BGO, REORDER=FALSE, ALL_BANK_REFRESH
#    - MC1 (HBM02/03): ROW_BANK_COLUMN_BGO, REORDER=TRUE,  MAINTAIN_COHERENCY=TRUE
#    - MC2 (HBM04/05): ROW_BANK_COLUMN_BGO, REORDER=FALSE, SINGLE_BANK_REFRESH
#    - MC3 (HBM06/07): ROW_BANK_COLUMN,     REORDER=FALSE, ALL_BANK_REFRESH
#    - MC4 (HBM08/09): ROW_BANK_COLUMN_BA2, REORDER=FALSE, ALL_BANK_REFRESH
#    - MC5 (HBM10/11): USER_DEFINED_ADDRESS_MAP (10RA-1SID-2BA-5RA-1BG-5CA-1BG,
#                      placing {SID,BA1,BA0} at Bit[19:17] for +128KiB stride!)
# ==============================================================================
proc make_hbm_mc_cfg {addr_map_mode user_map_str full_bit_map reorder_en maintain_coh refresh_mode} {
    return [list \
        HBM_REORDER_EN                      $reorder_en \
        HBM_MAINTAIN_COHERENCY              $maintain_coh \
        HBM_Q_AGE_LIMIT                     0x7f \
        HBM_CLOSE_PAGE_REORDER              FALSE \
        HBM_LOOKAHEAD_PCH                   TRUE \
        HBM_COMMAND_PARITY                  FALSE \
        HBM_DQ_WR_PARITY                    FALSE \
        HBM_DQ_RD_PARITY                    FALSE \
        HBM_RD_DBI                          TRUE \
        HBM_WR_DBI                          TRUE \
        HBM_REFRESH_MODE                    $refresh_mode \
        HBM_PC0_PRE_DEFINED_ADDRESS_MAP     $addr_map_mode \
        HBM_PC1_PRE_DEFINED_ADDRESS_MAP     $addr_map_mode \
        HBM_PC0_USER_DEFINED_ADDRESS_MAP    $user_map_str \
        HBM_PC1_USER_DEFINED_ADDRESS_MAP    $user_map_str \
        HBM_PC0_ADDRESS_MAP                 $full_bit_map \
        HBM_PC1_ADDRESS_MAP                 $full_bit_map \
        HBM_PWR_DWN_IDLE_TIMEOUT_ENTRY      FALSE \
        HBM_SELF_REF_IDLE_TIMEOUT_ENTRY     FALSE \
        HBM_IDLE_TIME_TO_ENTER_PWR_DWN_MODE 0x0001000 \
        HBM_IDLE_TIME_TO_ENTER_SELF_REF_MODE 1X \
        HBM_ECC_CORRECTION_EN               FALSE \
        HBM_WRITE_BACK_CORRECTED_DATA       TRUE \
        HBM_ECC_SCRUBBING                   FALSE \
        HBM_ECC_INITIALIZE_EN               FALSE \
        HBM_ECC_SCRUB_SIZE                  1092 \
        HBM_WRITE_DATA_MASK                 TRUE \
        HBM_REF_PERIOD_TEMP_COMP            FALSE \
        HBM_PARITY_LATENCY                  3 \
        HBM_PC0_PAGE_HIT                    100.000 \
        HBM_PC1_PAGE_HIT                    100.000 \
        HBM_PC0_READ_RATE                   25.000 \
        HBM_PC1_READ_RATE                   25.000 \
        HBM_PC0_WRITE_RATE                  25.000 \
        HBM_PC1_WRITE_RATE                  25.000 \
        HBM_PC0_PHY_ACTIVE                  ENABLED \
        HBM_PC1_PHY_ACTIVE                  ENABLED \
        HBM_PC0_SCRUB_START_ADDRESS         0x0000000 \
        HBM_PC0_SCRUB_END_ADDRESS           0x3FFFBFF \
        HBM_PC0_SCRUB_INTERVAL              24.000 \
        HBM_PC1_SCRUB_START_ADDRESS         0x0000000 \
        HBM_PC1_SCRUB_END_ADDRESS           0x3FFFBFF \
        HBM_PC1_SCRUB_INTERVAL              24.000 \
    ]
}

set bgo_map  "RA14,RA13,RA12,RA11,RA10,RA9,RA8,RA7,RA6,RA5,RA4,RA3,RA2,RA1,RA0,SID,BA1,BA0,BA3,CA5,CA4,CA3,CA2,CA1,BA2,NC,NA,NA,NA,NA"
set rbc_map  "SID,RA14,RA13,RA12,RA11,RA10,RA9,RA8,RA7,RA6,RA5,RA4,RA3,RA2,RA1,RA0,BA3,BA2,BA1,BA0,CA5,CA4,CA3,CA2,CA1,NC,NA,NA,NA,NA"
set ba2_map  "SID,RA14,RA13,RA12,RA11,RA10,RA9,RA8,RA7,RA6,RA5,RA4,RA3,RA2,RA1,RA0,BA3,BA1,BA0,CA5,CA4,CA3,CA2,CA1,BA2,NC,NA,NA,NA,NA"
set udef_str "10RA-1SID-2BA-5RA-1BG-5CA-1BG"
set udef_map "RA14,RA13,RA12,RA11,RA10,RA9,RA8,RA7,RA6,RA5,SID,BA1,BA0,RA4,RA3,RA2,RA1,RA0,BA3,CA5,CA4,CA3,CA2,CA1,BA2,NC,NA,NA,NA,NA"

set noc [get_bd_cells axi_noc_0]
set_property -dict [list \
    CONFIG.HBM_NUM_CHNL     {6} \
    CONFIG.HBM_START_CHNL   {0} \
    CONFIG.NUM_HBM_BLI      {6} \
    CONFIG.HBM_AUTO_POPULATE {no} \
    CONFIG.NUM_CLKS         {7} \
    CONFIG.HBM_CHNL0_CONFIG [make_hbm_mc_cfg ROW_BANK_COLUMN_BGO      NONE      $bgo_map  FALSE TRUE ALL_BANK_REFRESH] \
    CONFIG.HBM_CHNL1_CONFIG [make_hbm_mc_cfg ROW_BANK_COLUMN_BGO      NONE      $bgo_map  TRUE  TRUE ALL_BANK_REFRESH] \
    CONFIG.HBM_CHNL2_CONFIG [make_hbm_mc_cfg ROW_BANK_COLUMN_BGO      NONE      $bgo_map  FALSE TRUE SINGLE_BANK_REFRESH] \
    CONFIG.HBM_CHNL3_CONFIG [make_hbm_mc_cfg ROW_BANK_COLUMN          NONE      $rbc_map  FALSE TRUE ALL_BANK_REFRESH] \
    CONFIG.HBM_CHNL4_CONFIG [make_hbm_mc_cfg ROW_BANK_COLUMN_BA2      NONE      $ba2_map  FALSE TRUE ALL_BANK_REFRESH] \
    CONFIG.HBM_CHNL5_CONFIG [make_hbm_mc_cfg USER_DEFINED_ADDRESS_MAP $udef_str $udef_map FALSE TRUE ALL_BANK_REFRESH] \
] $noc

connect_bd_net [get_bd_pins $clkwiz/pl_clk_400m] [get_bd_pins $noc/aclk6]
set_property CONFIG.ASSOCIATED_BUSIF {HBM00_AXI:HBM01_AXI:HBM02_AXI:HBM03_AXI:HBM04_AXI:HBM05_AXI} [get_bd_pins $noc/aclk6]

# Connect m0_axi..m5_axi -> HBM00_AXI..HBM05_AXI (mapped to both PC0 & PC1 of MC_i)
for {set i 0} {$i < 6} {incr i} {
    set hbm_si [format "HBM%02d_AXI" $i]
    connect_bd_intf_net [get_bd_intf_pins $bench/m${i}_axi] [get_bd_intf_pins $noc/$hbm_si]
    set_property CONFIG.CONNECTIONS [list \
        HBM${i}_PORT0 {read_bw {5000} write_bw {5000} read_avg_burst {64} write_avg_burst {64}} \
        HBM${i}_PORT2 {read_bw {5000} write_bw {5000} read_avg_burst {64} write_avg_burst {64}} \
    ] [get_bd_intf_pins $noc/$hbm_si]
}

# Connect PS / PMC / LPD NoC slave ports (S00..S05) to all 12 PCs for direct JTAG/PS R/W
set ps_conns [dict create]
for {set i 0} {$i < 6} {incr i} {
    dict set ps_conns HBM${i}_PORT1 {read_bw {200} write_bw {200} read_avg_burst {4} write_avg_burst {4}}
    dict set ps_conns HBM${i}_PORT3 {read_bw {200} write_bw {200} read_avg_burst {4} write_avg_burst {4}}
}
foreach s {S00_AXI S01_AXI S02_AXI S03_AXI S04_AXI S05_AXI} {
    set_property CONFIG.CONNECTIONS $ps_conns [get_bd_intf_pins $noc/$s]
}

# Assign Addresses
assign_bd_address -offset 0xA4000000 -range 0x00010000 \
    -target_address_space [get_bd_addr_spaces $cips/M_AXI_FPD] \
    [get_bd_addr_segs $bench/s_axi_ctrl/reg0] -force

assign_bd_address

# Validate & Save Block Design
validate_bd_design
save_bd_design

# Dump Verified Per-MC Configurations & Address Map Reports
set fp_mc [open "$rpt_dir/axi_noc_hbm_mc_configs.rpt" w]
puts $fp_mc "VHK158 AXI NoC HBM2e Per-Channel Configuration Report"
puts $fp_mc "====================================================="
for {set i 0} {$i < 6} {incr i} {
    set cfg [get_property CONFIG.HBM_CHNL${i}_CONFIG $noc]
    puts $fp_mc "Channel MC${i} (PC[expr {$i*2}]/PC[expr {$i*2+1}]):"
    puts $fp_mc "  HBM_PC0_PRE_DEFINED_ADDRESS_MAP  = [dict get $cfg HBM_PC0_PRE_DEFINED_ADDRESS_MAP]"
    puts $fp_mc "  HBM_PC0_USER_DEFINED_ADDRESS_MAP = [dict get $cfg HBM_PC0_USER_DEFINED_ADDRESS_MAP]"
    puts $fp_mc "  HBM_PC0_ADDRESS_MAP              = [dict get $cfg HBM_PC0_ADDRESS_MAP]"
    puts $fp_mc "  HBM_REORDER_EN                   = [dict get $cfg HBM_REORDER_EN]"
    puts $fp_mc "  HBM_MAINTAIN_COHERENCY           = [dict get $cfg HBM_MAINTAIN_COHERENCY]"
    puts $fp_mc "  HBM_REFRESH_MODE                 = [dict get $cfg HBM_REFRESH_MODE]"
    puts $fp_mc ""
}
close $fp_mc

set fp_addr [open "$rpt_dir/bd_address_map.rpt" w]
puts $fp_addr "VHK158 Block Design Address Map Report"
puts $fp_addr "======================================"
foreach as [lsort [get_bd_addr_spaces]] {
    puts $fp_addr "\nAddress Space: $as"
    foreach seg [lsort [get_bd_addr_segs -of_objects $as]] {
        puts $fp_addr [format "  %-55s offset=%-20s range=%s" \
            $seg [get_property OFFSET $seg] [get_property RANGE $seg]]
    }
}
close $fp_addr

# ==============================================================================
# Generate BD Targets, Top Wrapper, and Launch Synthesis (-jobs 4)
# ==============================================================================
set bd_file [get_files ${bd_name}.bd]
generate_target all $bd_file

set wrapper_file [make_wrapper -files $bd_file -top]
add_files -norecurse $wrapper_file
set_property top ${bd_name}_wrapper [current_fileset]
update_compile_order -fileset sources_1

puts "======================================================================"
puts " Launching Vivado Synthesis (synth_1 -jobs 4)..."
puts "======================================================================"
launch_runs synth_1 -jobs 4
wait_on_run synth_1

set synth_status [get_property STATUS [get_runs synth_1]]
puts "Synthesis Run Status: $synth_status"
if {![string match "*synth_design Complete*" $synth_status]} {
    error "ERROR: synth_1 failed with status: $synth_status"
}

open_run synth_1 -name synth_1
report_utilization -file "$rpt_dir/post_synth_utilization.rpt"
report_utilization -hierarchical -hierarchical_depth 4 -file "$rpt_dir/post_synth_hierarchical_util.rpt"
report_timing_summary -delay_type max -report_unconstrained -check_timing_verbose \
    -max_paths 10 -input_pins -routable_nets -file "$rpt_dir/post_synth_timing_summary.rpt"
report_clock_interaction -file "$rpt_dir/post_synth_clock_interaction.rpt"

# Run opt_design (incorporates Versal NoC physical timing constraints @ 400 MHz!)
puts "======================================================================"
puts " Running opt_design & Post-Opt Timing Verification @ 400 MHz..."
puts "======================================================================"
opt_design
report_utilization -file "$rpt_dir/post_opt_utilization.rpt"
report_timing_summary -delay_type max -report_unconstrained -check_timing_verbose \
    -max_paths 10 -input_pins -routable_nets -file "$rpt_dir/post_opt_timing_summary.rpt"
write_checkpoint -force "$rpt_dir/post_opt.dcp"

if {$build_pdi} {
    puts "======================================================================"
    puts " Running Place, PhysOpt, Route, and Write Device Image (PDI)..."
    puts "======================================================================"
    place_design
    phys_opt_design
    route_design
    report_timing_summary -file "$rpt_dir/post_route_timing_summary.rpt"
    report_utilization    -file "$rpt_dir/post_route_utilization.rpt"
    write_device_image -force "$script_dir/vhk158_hbm_bench.pdi"
    write_hw_platform -fixed -include_bit -force "$script_dir/vhk158_hbm_bench.xsa"
}

puts "======================================================================"
puts " BUILD COMPLETED SUCCESSFULLY!"
puts "======================================================================"
exit
