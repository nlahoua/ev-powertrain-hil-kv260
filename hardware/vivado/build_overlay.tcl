# SPDX-License-Identifier: MIT
# Reproducible Vivado 2026.2 Batch Build for Kria KV260 4-Filter Video Overlay
# Usage: vivado -mode batch -nojournal -log ../build/vivado/vivado.log -source build_overlay.tcl

set viv_dir    [file normalize [file dirname [info script]]]
set ovl_dir    [file normalize "$viv_dir/.."]
set build_dir  [file normalize "$ovl_dir/build/vivado"]
set prj_dir    "$build_dir/p"
set ip_repo    [file normalize "$ovl_dir/build/ip/repo"]
set rtl_file   [file normalize "$ovl_dir/rtl/free_cycle_counter.v"]
set xdc_file   [file normalize "$viv_dir/kv260_overlay.xdc"]

file mkdir $build_dir

# Locate KV260 SOM board store if installed alongside Vivado
set vivado_bin_root [file normalize [file join $::env(XILINX_VIVADO) "data/xhub/boards/XilinxBoardStore/boards"]]
if {[file isdirectory $vivado_bin_root]} {
    set_param board.repoPaths [list $vivado_bin_root]
}

set prj_name "k"
create_project $prj_name $prj_dir -part xck26-sfvc784-2LV-c -force

set kv_board [lindex [get_board_parts -quiet -latest_file_version *kv260_som*] 0]
if {$kv_board ne ""} {
    puts "INFO: Using KV260 SOM board part: $kv_board"
    set_property board_part $kv_board [current_project]
} else {
    puts "INFO: KV260 board part not found in repoPaths; targeting raw part xck26-sfvc784-2LV-c"
}

if {![file isdirectory $ip_repo]} {
    error "Unpacked HLS IP directory not found at: $ip_repo (run HLS export + unzip first)"
}
set_property ip_repo_paths [list $ip_repo] [current_project]
update_ip_catalog -rebuild

add_files -norecurse $rtl_file
add_files -fileset constrs_1 -norecurse $xdc_file
update_compile_order -fileset sources_1

# Build Block Design
set bd_name "bd"
create_bd_design $bd_name

set ps_ip [create_bd_cell -type ip -vlnv xilinx.com:ip:zynq_ultra_ps_e zynq_ultra_ps_e_0]
if {$kv_board ne ""} {
    apply_bd_automation -rule xilinx.com:bd_rule:zynq_ultra_ps_e -config {apply_board_preset "1"} $ps_ip
}

set_property -dict [list \
    CONFIG.PSU__USE__M_AXI_GP0 {1} \
    CONFIG.PSU__MAXIGP0__DATA_WIDTH {32} \
    CONFIG.PSU__USE__M_AXI_GP1 {0} \
    CONFIG.PSU__USE__M_AXI_GP2 {0} \
    CONFIG.PSU__USE__S_AXI_GP2 {1} \
    CONFIG.PSU__SAXIGP2__DATA_WIDTH {128} \
    CONFIG.PSU__USE__S_AXI_GP3 {1} \
    CONFIG.PSU__SAXIGP3__DATA_WIDTH {128} \
    CONFIG.PSU__USE__IRQ0 {1} \
    CONFIG.PSU__FPGA_PL0_ENABLE {1} \
    CONFIG.PSU__CRL_APB__PL0_REF_CTRL__FREQMHZ {150} \
] $ps_ip

set rst_ip [create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset proc_sys_reset_0]
set filt_ip [create_bd_cell -type ip -vlnv oceandrive:hls:ocean_drive_filters:1.0 ocean_drive_filters_0]
set timer_ip [create_bd_cell -type module -reference free_cycle_counter free_cycle_counter_0]

set smc_ctrl [create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect axi_smc_ctrl]
set_property -dict [list CONFIG.NUM_SI {1} CONFIG.NUM_MI {1}] $smc_ctrl

set smc_in [create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect axi_smc_in]
set_property -dict [list CONFIG.NUM_SI {1} CONFIG.NUM_MI {1}] $smc_in

set smc_out [create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect axi_smc_out]
set_property -dict [list CONFIG.NUM_SI {1} CONFIG.NUM_MI {1}] $smc_out

# Clocks (150 MHz PL0) & Resets
connect_bd_net [get_bd_pins zynq_ultra_ps_e_0/pl_clk0] \
    [get_bd_pins proc_sys_reset_0/slowest_sync_clk] \
    [get_bd_pins zynq_ultra_ps_e_0/maxihpm0_fpd_aclk] \
    [get_bd_pins zynq_ultra_ps_e_0/saxihp0_fpd_aclk] \
    [get_bd_pins zynq_ultra_ps_e_0/saxihp1_fpd_aclk] \
    [get_bd_pins axi_smc_ctrl/aclk] \
    [get_bd_pins axi_smc_in/aclk] \
    [get_bd_pins axi_smc_out/aclk] \
    [get_bd_pins ocean_drive_filters_0/ap_clk] \
    [get_bd_pins free_cycle_counter_0/clk]

connect_bd_net [get_bd_pins zynq_ultra_ps_e_0/pl_resetn0] [get_bd_pins proc_sys_reset_0/ext_reset_in]
connect_bd_net [get_bd_pins proc_sys_reset_0/peripheral_aresetn] \
    [get_bd_pins axi_smc_ctrl/aresetn] \
    [get_bd_pins axi_smc_in/aresetn] \
    [get_bd_pins axi_smc_out/aresetn] \
    [get_bd_pins ocean_drive_filters_0/ap_rst_n] \
    [get_bd_pins free_cycle_counter_0/rst_n]

# Hardware cycle timer & IRQ0
connect_bd_net [get_bd_pins free_cycle_counter_0/count_out] [get_bd_pins ocean_drive_filters_0/hw_timer]
connect_bd_net [get_bd_pins ocean_drive_filters_0/interrupt] [get_bd_pins zynq_ultra_ps_e_0/pl_ps_irq0]

# AXI Interfaces
connect_bd_intf_net [get_bd_intf_pins zynq_ultra_ps_e_0/M_AXI_HPM0_FPD] [get_bd_intf_pins axi_smc_ctrl/S00_AXI]
connect_bd_intf_net [get_bd_intf_pins axi_smc_ctrl/M00_AXI] [get_bd_intf_pins ocean_drive_filters_0/s_axi_control]

connect_bd_intf_net [get_bd_intf_pins ocean_drive_filters_0/m_axi_gmem_in] [get_bd_intf_pins axi_smc_in/S00_AXI]
connect_bd_intf_net [get_bd_intf_pins axi_smc_in/M00_AXI] [get_bd_intf_pins zynq_ultra_ps_e_0/S_AXI_HP0_FPD]

connect_bd_intf_net [get_bd_intf_pins ocean_drive_filters_0/m_axi_gmem_out] [get_bd_intf_pins axi_smc_out/S00_AXI]
connect_bd_intf_net [get_bd_intf_pins axi_smc_out/M00_AXI] [get_bd_intf_pins zynq_ultra_ps_e_0/S_AXI_HP1_FPD]

# Deterministic Address Map (0xA0000000 for AXI-Lite, full 4GB DDR on HP0/HP1)
assign_bd_address
set ctrl_seg [get_bd_addr_segs zynq_ultra_ps_e_0/Data/SEG_ocean_drive_filters_0_Reg]
if {$ctrl_seg ne ""} {
    set_property offset 0xA0000000 $ctrl_seg
    set_property range  64K        $ctrl_seg
}

save_bd_design
validate_bd_design

set bd_file [get_files ${bd_name}.bd]
make_wrapper -files $bd_file -top
add_files -norecurse [file normalize "$prj_dir/${prj_name}.gen/sources_1/bd/${bd_name}/hdl/${bd_name}_wrapper.v"]
set_property top ${bd_name}_wrapper [current_fileset]
update_compile_order -fileset sources_1

# Synthesize, Implement, Check Timing & Export Bitstream + XSA
launch_runs synth_1 -jobs 2
wait_on_run synth_1
if {[get_property PROGRESS [get_runs synth_1]] ne "100%"} {
    error "Synthesis failed!"
}

launch_runs impl_1 -to_step write_bitstream -jobs 2
wait_on_run impl_1
if {[get_property PROGRESS [get_runs impl_1]] ne "100%"} {
    error "Implementation or write_bitstream failed!"
}

open_run impl_1
report_timing_summary -delay_type max -report_unconstrained -check_timing_verbose -max_paths 10 -file "$build_dir/timing_summary.rpt"
report_utilization -file "$build_dir/utilization.rpt"

set wns [get_property STATS.WNS [get_runs impl_1]]
puts "INFO: Implementation completed with WNS = $wns ns"
if {$wns < 0.0} {
    error "Timing failed: WNS ($wns ns) < 0.0 ns!"
}

file copy -force "$prj_dir/${prj_name}.runs/impl_1/${bd_name}_wrapper.bit" "$build_dir/ocean_drive_filters.bit"
write_hw_platform -fixed -include_bit -force -file "$build_dir/ocean_drive_filters.xsa"
puts "SUCCESS: Exported $build_dir/ocean_drive_filters.bit and ocean_drive_filters.xsa"
exit
