# ==============================================================================
# VHK158 Hardware Execution & Automated CSV Sweep Script (XSDB / Vivado 2025.2)
# Sweeps Phase 0 Sanity + Phase 1 Experiments 1-4 across MC0..MC5 (12 PCs)
#
# Usage (once VHK158 USB-JTAG is connected and powered on in JTAG boot mode SW1):
#   /tools/Xilinx/2025.2/Vivado/bin/xsdb run_hbm_bench_xsdb.tcl [pdi_file] [csv_out]
# ==============================================================================

set script_dir [file dirname [file normalize [info script]]]
set pdi_file   [expr {$argc >= 1 ? [lindex $argv 0] : "$script_dir/vhk158_hbm_bench.pdi"}]
set csv_file   [expr {$argc >= 2 ? [lindex $argv 1] : "$script_dir/hbm_bench_results.csv"}]

set CSR_BASE   0xA4000000
set FCLK_GHZ   0.400

set MC_LABELS [dict create \
    0 "MC0_BGO_NoReord_AllRef" \
    1 "MC1_BGO_Reorder_AllRef" \
    2 "MC2_BGO_NoReord_SingleRef" \
    3 "MC3_RBC_NonBGO_AllRef" \
    4 "MC4_RBC_BA2_AllRef" \
    5 "MC5_UDEF_Bit19_17_Bank" \
]

# ------------------------------------------------------------------------------
# Low-level Memory Access Wrappers (32-bit & 64-bit over Versal DAP / DPC)
# ------------------------------------------------------------------------------
proc reg_wr32 {addr val} {
    mwr -force -size w $addr $val
}

proc reg_rd32 {addr} {
    set raw [mrd -force -value -size w $addr]
    return [expr {[lindex $raw 0] & 0xFFFFFFFF}]
}

proc reg_wr64 {addr_lo val64} {
    set lo [expr {$val64 & 0xFFFFFFFF}]
    set hi [expr {($val64 >> 32) & 0xFFFFFFFF}]
    reg_wr32 $addr_lo $lo
    reg_wr32 [expr {$addr_lo + 4}] $hi
}

proc reg_rd64 {addr_lo} {
    set lo [reg_rd32 $addr_lo]
    set hi [reg_rd32 [expr {$addr_lo + 4}]]
    return [expr {(wide($hi) << 32) | wide($lo)}]
}

proc port_csr {port ofs} {
    global CSR_BASE
    return [expr {$CSR_BASE + (($port + 1) * 0x1000) + $ofs}]
}

proc pack_tg_cfg {burst_len rw_mode addr_mode prbs_chk xor_rd_trans max_os lane_ofs} {
    return [expr { \
        (($lane_ofs     & 0x1F) << 24) | \
        (($max_os       & 0x3F) << 16) | \
        (($xor_rd_trans & 0x01) << 13) | \
        (($prbs_chk     & 0x01) << 12) | \
        (($addr_mode    & 0x03) << 10) | \
        (($rw_mode      & 0x03) <<  8) | \
        ($burst_len     & 0xFF)          \
    }]
}

proc mc_pc_base {mc pc} {
    return [expr {wide(0x0000004000000000) + (wide($mc) << 31) + (wide($pc) << 30)}]
}

# ------------------------------------------------------------------------------
# Connect to VHK158 Hardware Target & Optional PDI Programming
# ------------------------------------------------------------------------------
puts "======================================================================"
puts " Connecting to VHK158 Hardware Server..."
puts "======================================================================"
connect
targets -set -nocase -filter {name =~ "*xcvh1582*" || name =~ "*Versal*"}

if {[file exists $pdi_file]} {
    puts "Programming PDI: $pdi_file"
    device program $pdi_file
    after 500
} else {
    puts "NOTE: PDI file '$pdi_file' not found; assuming VHK158 is already programmed."
}

# Select DPC / APU memory access target
if {[catch {targets -set -nocase -filter {name =~ "*DPC*"}}]} {
    targets -set -nocase -filter {name =~ "*Versal*"}
}

# ------------------------------------------------------------------------------
# Phase 0: Golden Sanity Check (CSR Magic ID + Direct 12-PC HBM2e R/W)
# ------------------------------------------------------------------------------
set id_ver    [reg_rd32 [expr {$CSR_BASE + 0x0000}]]
set port_info [reg_rd32 [expr {$CSR_BASE + 0x0004}]]
puts [format "CSR GBL_ID_VER    = 0x%08X (expect 0x48424D31 'HBM1')" $id_ver]
puts [format "CSR GBL_PORT_INFO = 0x%08X (400 MHz, 6 Ports)" $port_info]
if {$id_ver != 0x48424D31} {
    error [format "CSR ID mismatch: got 0x%08X, expected 0x48424D31" $id_ver]
}

puts "Verifying direct PS/JTAG -> AXI NoC -> HBM2e R/W across all 12 Pseudo-Channels..."
for {set mc 0} {$mc < 6} {incr mc} {
    for {set pc 0} {$pc < 2} {incr pc} {
        set hbm_addr [mc_pc_base $mc $pc]
        set test_val [expr {(0x5A5A0000 | ($mc << 4) | $pc) & 0xFFFFFFFF}]
        reg_wr32 $hbm_addr $test_val
        set got_val  [reg_rd32 $hbm_addr]
        if {$got_val != $test_val} {
            error [format "HBM Smoke Test FAILED on MC%d PC%d (0x%010lX): wrote 0x%08X got 0x%08X" \
                $mc $pc $hbm_addr $test_val $got_val]
        }
    }
}
puts "\[PASS\] Phase 0: All 12 HBM2e Pseudo-Channels (MC0..MC5, PC0/PC1) R/W verified!"

# ------------------------------------------------------------------------------
# Helper: Configure, Run Single Port, and Append Telemetry Row to CSV
# ------------------------------------------------------------------------------
set csv_fp [open $csv_file w]
puts $csv_fp "experiment,case_name,port,mc_label,rw_mode,addr_mode,burst_bytes,max_os,nx,ny,stride_x,stride_y,period_cyc,total_bursts,elapsed_cyc,wr_beats,rd_beats,wr_bw_gbs,rd_bw_gbs,tot_bw_gbs,aw_stall,w_stall,ar_stall,wr_lat_min,wr_lat_avg,wr_lat_max,rd_lat_min,rd_lat_avg,rd_lat_max,sim_fifo_max_words,prbs_err,resp_err"

proc run_port_case {csv_fp exp_id case_name port rw_mode addr_mode burst_len max_os \
                    wr_base rd_base nx ny stride_x stride_y period stagger total_bursts \
                    prbs_chk xor_rd_trans lane_ofs} {
    global CSR_BASE FCLK_GHZ MC_LABELS

    # Soft reset engine before configuring
    reg_wr32 [port_csr $port 0x000] 0x2
    reg_wr64 [port_csr $port 0x010] $wr_base
    reg_wr64 [port_csr $port 0x018] $rd_base
    reg_wr32 [port_csr $port 0x020] [expr {(($ny & 0xFFFF) << 16) | ($nx & 0xFFFF)}]
    reg_wr32 [port_csr $port 0x024] $stride_x
    reg_wr32 [port_csr $port 0x028] $stride_y
    reg_wr32 [port_csr $port 0x02C] $period
    reg_wr32 [port_csr $port 0x030] $stagger
    reg_wr32 [port_csr $port 0x034] [expr {0xACE10000 | $port}]
    reg_wr32 [port_csr $port 0x00C] $total_bursts
    set cfg [pack_tg_cfg $burst_len $rw_mode $addr_mode $prbs_chk $xor_rd_trans $max_os $lane_ofs]
    reg_wr32 [port_csr $port 0x008] $cfg

    # Trigger start
    reg_wr32 [port_csr $port 0x000] 0x1

    # Poll TG_STATUS.done (bit[1])
    set polls 0
    while {1} {
        set st [reg_rd32 [port_csr $port 0x004]]
        if {($st & 0x2) != 0} { break }
        incr polls
        if {$polls > 500000} {
            error [format "Timeout waiting for port %d (%s), status=0x%08X" $port $case_name $st]
        }
    }

    set elapsed   [reg_rd64 [port_csr $port 0x080]]
    set wr_beats  [reg_rd64 [port_csr $port 0x088]]
    set rd_beats  [reg_rd64 [port_csr $port 0x090]]
    set aw_stall  [reg_rd32 [port_csr $port 0x098]]
    set w_stall   [reg_rd32 [port_csr $port 0x09C]]
    set ar_stall  [reg_rd32 [port_csr $port 0x0A0]]
    set wr_lmin   [reg_rd32 [port_csr $port 0x0A4]]
    set wr_lmax   [reg_rd32 [port_csr $port 0x0A8]]
    set wr_lsum   [reg_rd64 [port_csr $port 0x0AC]]
    set rd_lmin   [reg_rd32 [port_csr $port 0x0B4]]
    set rd_lmax   [reg_rd32 [port_csr $port 0x0B8]]
    set rd_lsum   [reg_rd64 [port_csr $port 0x0BC]]
    set prbs_err  [reg_rd32 [port_csr $port 0x0C4]]
    set fifo_max  [reg_rd32 [port_csr $port 0x0C8]]
    set resp_err  [reg_rd32 [port_csr $port 0x0CC]]

    if {$wr_lmin == 0xFFFFFFFF} { set wr_lmin 0 }
    if {$rd_lmin == 0xFFFFFFFF} { set rd_lmin 0 }

    set wr_bw  [expr {$elapsed > 0 ? (double($wr_beats) * 32.0 * $FCLK_GHZ) / double($elapsed) : 0.0}]
    set rd_bw  [expr {$elapsed > 0 ? (double($rd_beats) * 32.0 * $FCLK_GHZ) / double($elapsed) : 0.0}]
    set tot_bw [expr {$wr_bw + $rd_bw}]
    set wr_avg [expr {($rw_mode & 2) && $total_bursts > 0 ? double($wr_lsum) / double($total_bursts) : 0.0}]
    set rd_avg [expr {($rw_mode & 1) && $total_bursts > 0 ? double($rd_lsum) / double($total_bursts) : 0.0}]
    set bbytes [expr {($burst_len + 1) * 32}]
    set mclbl  [dict get $MC_LABELS $port]

    puts [format "  \[%-6s\] %-28s | %-25s | OS=%2d | BW=(W:%5.2f R:%5.2f T:%5.2f GB/s) | WLat=%5.1f/%4d RLat=%5.1f/%4d | FIFO=%d Err=%d" \
        $exp_id $case_name $mclbl $max_os $wr_bw $rd_bw $tot_bw $wr_avg $wr_lmax $rd_avg $rd_lmax $fifo_max $prbs_err]

    puts $csv_fp [format "%s,%s,%d,%s,%d,%d,%d,%d,%d,%d,0x%X,0x%X,%d,%d,%ld,%ld,%ld,%.4f,%.4f,%.4f,%u,%u,%u,%u,%.2f,%u,%u,%.2f,%u,%u,%u,%u" \
        $exp_id $case_name $port $mclbl $rw_mode $addr_mode $bbytes $max_os \
        $nx $ny $stride_x $stride_y $period $total_bursts \
        $elapsed $wr_beats $rd_beats $wr_bw $rd_bw $tot_bw \
        $aw_stall $w_stall $ar_stall \
        $wr_lmin $wr_avg $wr_lmax $rd_lmin $rd_avg $rd_lmax \
        $fifo_max $prbs_err $resp_err]
    flush $csv_fp
}

# ------------------------------------------------------------------------------
# EXPERIMENT 1: Bank / BG Microbenchmark (Stride x Burst Length x Outstanding)
# ------------------------------------------------------------------------------
puts "\n=== EXPERIMENT 1: Bank / BG / Burst-Length / Outstanding Sweep (MC0) ==="
set pc0 [mc_pc_base 0 0]
foreach {sname amode sx} {
    "Seq_4KiB_AllBanks"     0 0x00001000
    "Conflict_32KiB_1Bank"  0 0x00008000
    "Random_4KiB_256MiB"    2 0x00001000
} {
    foreach blen {1 7 31 127} {
        foreach os {1 2 4 8 16 32} {
            set bbytes [expr {($blen + 1) * 32}]
            run_port_case $csv_fp "EXP1" "${sname}_${bbytes}B_WR" 0 2 $amode $blen $os \
                $pc0 $pc0 4096 1 $sx 0x01000000 0 0 4096 0 0 0
            run_port_case $csv_fp "EXP1" "${sname}_${bbytes}B_RD" 0 1 $amode $blen $os \
                $pc0 $pc0 4096 1 $sx 0x01000000 0 0 4096 0 0 0
        }
    }
}

# ------------------------------------------------------------------------------
# EXPERIMENT 2: 2D-FFT 32x32 Tile Layout (Std +128KiB vs XOR Bank-Swizzled)
# ------------------------------------------------------------------------------
puts "\n=== EXPERIMENT 2: 2D-FFT 32x32 Tile Layout & PRBS Transpose Check (MC0) ==="
foreach period {0 1024} {
    set tag [expr {$period == 0 ? "MaxStress" : "FFT381fps_1024clk"}]
    # Standard 2D-FFT Row-Tile Write: ADDR = BASE + x*128KiB + y*4KiB (32x32 = 1024 tiles)
    run_port_case $csv_fp "EXP2" "StdTile_WR_${tag}" 0 2 0 127 16 \
        $pc0 $pc0 32 32 0x00020000 0x00001000 $period 0 1024 1 0 0
    # Standard 2D-FFT Col-Tile Read: ADDR = BASE + y*4KiB + x*128KiB
    run_port_case $csv_fp "EXP2" "StdTile_RD_${tag}" 0 1 0 127 16 \
        $pc0 $pc0 32 32 0x00001000 0x00020000 $period 0 1024 1 0 0

    # XOR Bank-Swizzled Tile Write: ADDR = BASE + (((x<<5)|(y^x))<<12)
    set xor_base [expr {$pc0 + 0x01000000}]
    run_port_case $csv_fp "EXP2" "XORTile_WR_${tag}" 0 2 1 127 16 \
        $xor_base $xor_base 32 32 0x00020000 0x00001000 $period 0 1024 1 0 0
    # XOR Bank-Swizzled Transposed Col-Order Readback (xor_rd_trans=1, PRBS verified!)
    run_port_case $csv_fp "EXP2" "XORTile_TransRD_${tag}" 0 1 1 127 16 \
        $xor_base $xor_base 32 32 0x00001000 0x00020000 $period 0 1024 1 1 0
}

# ------------------------------------------------------------------------------
# EXPERIMENT 3: Single-PDI Multi-MC Hardware Matrix (MC0 .. MC5)
# ------------------------------------------------------------------------------
puts "\n=== EXPERIMENT 3: Single-PDI Multi-MC Configuration Comparison (MC0..MC5) ==="
for {set mc 0} {$mc < 6} {incr mc} {
    set b0 [mc_pc_base $mc 0]
    set b1 [expr {$b0 + 0x02000000}]
    # 1. Sequential +4 KiB Write & Read (tests BG interleave tCCD_S vs tCCD_L on MC3, Refresh spikes on MC2, UDEF impact on MC5)
    run_port_case $csv_fp "EXP3" "Seq4KiB_WR"    $mc 2 0 127 16 $b0 $b0 32 32 0x00001000 0x00020000 0 0 4096 1 0 0
    run_port_case $csv_fp "EXP3" "Seq4KiB_RD"    $mc 1 0 127 16 $b0 $b0 32 32 0x00001000 0x00020000 0 0 4096 1 0 0
    # 2. Standard +128 KiB Tile Write (tests Reorder rescue on MC1 & hardware Bit[19:17] bank map on MC5!)
    run_port_case $csv_fp "EXP3" "Std128KiB_WR"  $mc 2 0 127 16 $b0 $b0 32 32 0x00020000 0x00001000 0 0 4096 0 0 0
    # 3. XOR Bank-Swizzled Tile Write & Transposed Read
    run_port_case $csv_fp "EXP3" "XORSwizzle_WR" $mc 2 1 127 16 $b1 $b1 32 32 0x00020000 0x00001000 0 0 4096 1 0 0
    run_port_case $csv_fp "EXP3" "XORSwizzle_RD" $mc 1 1 127 16 $b1 $b1 32 32 0x00001000 0x00020000 0 0 4096 1 1 0
}

# ------------------------------------------------------------------------------
# EXPERIMENT 4: Pseudo-Channel R/W Separation (Same-PC vs Split PC0/PC1) & 6-MC Sync
# ------------------------------------------------------------------------------
puts "\n=== EXPERIMENT 4: Pseudo-Channel R/W Split & Synchronized 6-Port start_all ==="
for {set mc 0} {$mc < 6} {incr mc} {
    set m_pc0_a [mc_pc_base $mc 0]
    set m_pc0_b [expr {$m_pc0_a + 0x08000000}]
    set m_pc1_a [mc_pc_base $mc 1]

    # Same Pseudo-Channel (PC0 shared between Read & Write -> half-duplex + tRTW/tWTR turnaround)
    run_port_case $csv_fp "EXP4" "SamePC0_RW_XOR"  $mc 3 1 127 16 $m_pc0_a $m_pc0_b 32 32 0x20000 0x1000 0 0 4096 0 1 0
    # Split Pseudo-Channels (PC0 = Write-only, PC1 = Read-only -> zero DQ turnaround!)
    run_port_case $csv_fp "EXP4" "SplitPC01_RW_XOR" $mc 3 1 127 16 $m_pc0_a $m_pc1_a 32 32 0x20000 0x1000 0 0 4096 0 1 0
}

# Synchronized 6-Port start_all Aggregate Bandwidth Test
for {set mc 0} {$mc < 6} {incr mc} {
    reg_wr32 [port_csr $mc 0x000] 0x2
    reg_wr64 [port_csr $mc 0x010] [mc_pc_base $mc 0]
    reg_wr64 [port_csr $mc 0x018] [mc_pc_base $mc 1]
    reg_wr32 [port_csr $mc 0x02C] 0
    reg_wr32 [port_csr $mc 0x030] [expr {$mc * 8}]
    reg_wr32 [port_csr $mc 0x00C] 8192
    reg_wr32 [port_csr $mc 0x008] [pack_tg_cfg 127 3 1 0 1 16 $mc]
}
reg_wr32 [expr {$CSR_BASE + 0x000C}] 0x3F
reg_wr32 [expr {$CSR_BASE + 0x0008}] 0x01
while {([reg_rd32 [expr {$CSR_BASE + 0x0010}]] & 0x10000) == 0} {}
set gbl_cyc [reg_rd64 [expr {$CSR_BASE + 0x0014}]]
set agg_bw  [expr {(double(6 * 2 * 8192 * 128) * 32.0 * $FCLK_GHZ) / double($gbl_cyc)}]
puts [format "\n\[SYNC 6-PORT ALL_DONE\] Global Elapsed = %ld cycles, Aggregate 6-Port Duplex BW = %.2f GB/s" $gbl_cyc $agg_bw]

close $csv_fp
puts "======================================================================"
puts " Benchmark Sweep Complete! CSV saved to: $csv_file"
puts "======================================================================"
