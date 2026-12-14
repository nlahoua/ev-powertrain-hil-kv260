# SPDX-License-Identifier: MIT
# Reproducible Vivado 2026.2 Batch Build for Ocean Drive E Heterogeneous KV260 Overlay
# Combines:
#   - ocean_drive_filters (0xA0000000, HP0/HP1, SPI 89)  [v1.0.0 / NFR-11 DDR interference]
#   - ode_timebase64      (0xA0010000 FPD, 0x80000000 LPD, SPI 90 -> R5F 20 kHz PWM IRQ)
#   - ode_hil_plant       (0xA0020000 FPD, HP2 128-bit Trace DMA, SPI 91)  [<=0.69 us HIL]
#   - ode_nn_temp         (0xA0030000 FPD, <=749 ns Fixed-Point Temp NN + NN-08 Derating)
#   - ode_ipc_bram        (0xA0040000 FPD, 0x80010000 LPD, 16 KB True Dual-Port BRAM)
#
# Single PL Clock Domain: clk_pl_0 routed at 142.857 MHz (7.000 ns, ARC-02, ARC-05, NFR-06).
# Usage: vivado -mode batch -nojournal -log ../build/vivado_ode/vivado.log -source build_ode_overlay.tcl

set viv_dir    [file normalize [file dirname [info script]]]
set ovl_dir    [file normalize "$viv_dir/.."]
set build_dir  [file normalize "$ovl_dir/build/vivado_ode"]
set prj_dir    "$build_dir/p"
set ip_repo    [file normalize "$ovl_dir/build/ip/repo_ode"]
set rtl_cnt    [file normalize "$ovl_dir/rtl/free_cycle_counter.v"]
set rtl_hist   [file normalize "$ovl_dir/rtl/ode_hist_bram.v"]
set rtl_tb     [file normalize "$ovl_dir/rtl/ode_timebase64.v"]
set xdc_file   [file normalize "$viv_dir/kv260_overlay.xdc"]

file mkdir $build_dir

set vivado_bin_root [file normalize [file join $::env(XILINX_VIVADO) "data/xhub/boards/XilinxBoardStore/boards"]]
if {[file isdirectory $vivado_bin_root]} {
    set_param board.repoPaths [list $vivado_bin_root]
}

set prj_name "ode"
create_project $prj_name $prj_dir -part xck26-sfvc784-2LV-c -force

set kv_board [lindex [get_board_parts -quiet -latest_file_version *kv260_som*] 0]
if {$kv_board ne ""} {
    puts "INFO: Using KV260 SOM board part: $kv_board"
    set_property board_part $kv_board [current_project]
} else {
    puts "INFO: Targeting raw part xck26-sfvc784-2LV-c"
}

if {![file isdirectory $ip_repo]} {
    error "Unpacked Ocean Drive E HLS IP directory not found at: $ip_repo"
}
set_property ip_repo_paths [list $ip_repo] [current_project]
update_ip_catalog -rebuild

add_files -norecurse [list $rtl_cnt $rtl_hist $rtl_tb]
add_files -fileset constrs_1 -norecurse $xdc_file
update_compile_order -fileset sources_1

# Build Block Design
set bd_name "ode_bd"
create_bd_design $bd_name

set ps_ip [create_bd_cell -type ip -vlnv xilinx.com:ip:zynq_ultra_ps_e zynq_ultra_ps_e_0]
if {$kv_board ne ""} {
    apply_bd_automation -rule xilinx.com:bd_rule:zynq_ultra_ps_e -config {apply_board_preset "1"} $ps_ip
}

set_property -dict [list \
    CONFIG.PSU__USE__M_AXI_GP0 {1} \
    CONFIG.PSU__MAXIGP0__DATA_WIDTH {32} \
    CONFIG.PSU__USE__M_AXI_GP1 {0} \
    CONFIG.PSU__USE__M_AXI_GP2 {1} \
    CONFIG.PSU__MAXIGP2__DATA_WIDTH {32} \
    CONFIG.PSU__USE__S_AXI_GP2 {1} \
    CONFIG.PSU__SAXIGP2__DATA_WIDTH {128} \
    CONFIG.PSU__USE__S_AXI_GP3 {1} \
    CONFIG.PSU__SAXIGP3__DATA_WIDTH {128} \
    CONFIG.PSU__USE__S_AXI_GP4 {1} \
    CONFIG.PSU__SAXIGP4__DATA_WIDTH {128} \
    CONFIG.PSU__USE__IRQ0 {1} \
    CONFIG.PSU__FPGA_PL0_ENABLE {1} \
    CONFIG.PSU__CRL_APB__PL0_REF_CTRL__FREQMHZ {150} \
] $ps_ip

set rst_ip   [create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset proc_sys_reset_0]
set filt_ip  [create_bd_cell -type ip -vlnv oceandrive:hls:ocean_drive_filters:1.0 ocean_drive_filters_0]
set hil_ip   [create_bd_cell -type ip -vlnv oceandrive:hls:ode_hil_plant:1.0 ode_hil_plant_0]
set nn_ip    [create_bd_cell -type ip -vlnv oceandrive:hls:ode_nn_temp:1.0 ode_nn_temp_0]
set timer_ip [create_bd_cell -type module -reference free_cycle_counter free_cycle_counter_0]
set tb_ip    [create_bd_cell -type module -reference ode_timebase64 ode_timebase64_0]

# True Dual-Port 16 KB BRAM for lock-free A53 <-> R5F SPSC IPC (zero DDR contention)
set bram_fpd [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_bram_ctrl axi_bram_ctrl_fpd]
set_property -dict [list CONFIG.PROTOCOL {AXI4LITE} CONFIG.SINGLE_PORT_BRAM {1} CONFIG.DATA_WIDTH {32}] $bram_fpd

set bram_lpd [create_bd_cell -type ip -vlnv xilinx.com:ip:axi_bram_ctrl axi_bram_ctrl_lpd]
set_property -dict [list CONFIG.PROTOCOL {AXI4LITE} CONFIG.SINGLE_PORT_BRAM {1} CONFIG.DATA_WIDTH {32}] $bram_lpd

set ipc_ram  [create_bd_cell -type ip -vlnv xilinx.com:ip:blk_mem_gen blk_mem_gen_ipc]
set_property -dict [list \
    CONFIG.Memory_Type {True_Dual_Port_RAM} \
    CONFIG.Enable_B {Use_ENB_Pin} \
    CONFIG.Use_RSTB_Pin {true} \
    CONFIG.Port_B_Clock {100} \
    CONFIG.Port_B_Write_Rate {50} \
    CONFIG.Port_B_Enable_Rate {100} \
] $ipc_ram

# AXI SmartConnects
set smc_fpd [create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect axi_smc_fpd]
set_property -dict [list CONFIG.NUM_SI {1} CONFIG.NUM_MI {5}] $smc_fpd

set smc_lpd [create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect axi_smc_lpd]
set_property -dict [list CONFIG.NUM_SI {1} CONFIG.NUM_MI {2}] $smc_lpd

set smc_hp0 [create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect axi_smc_hp0]
set_property -dict [list CONFIG.NUM_SI {1} CONFIG.NUM_MI {1}] $smc_hp0

set smc_hp1 [create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect axi_smc_hp1]
set_property -dict [list CONFIG.NUM_SI {1} CONFIG.NUM_MI {1}] $smc_hp1

set smc_hp2 [create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect axi_smc_hp2]
set_property -dict [list CONFIG.NUM_SI {1} CONFIG.NUM_MI {1}] $smc_hp2

# Glue: IRQ concat [0]=filters (SPI 89), [1]=R5F PWM IRQ (SPI 90 / GIC 122), [2]=HIL IRQ (SPI 91)
set irq_cat [create_bd_cell -type ip -vlnv xilinx.com:ip:xlconcat xlconcat_irq]
set_property -dict [list CONFIG.NUM_PORTS {3}] $irq_cat

# Glue: hil_step_valid = hil_step_done_out_ap_vld & hil_step_done_out
set hil_vld_and [create_bd_cell -type ip -vlnv xilinx.com:ip:util_vector_logic and_hil_vld]
set_property -dict [list CONFIG.C_SIZE {1} CONFIG.C_OPERATION {and}] $hil_vld_and

# Constant zeros for unused tie-offs
set c_zero1  [create_bd_cell -type ip -vlnv xilinx.com:ip:xlconstant const_zero_1]
set_property -dict [list CONFIG.CONST_WIDTH {1} CONFIG.CONST_VAL {0}] $c_zero1
set c_zero16 [create_bd_cell -type ip -vlnv xilinx.com:ip:xlconstant const_zero_16]
set_property -dict [list CONFIG.CONST_WIDTH {16} CONFIG.CONST_VAL {0}] $c_zero16
set c_zero32 [create_bd_cell -type ip -vlnv xilinx.com:ip:xlconstant const_zero_32]
set_property -dict [list CONFIG.CONST_WIDTH {32} CONFIG.CONST_VAL {0}] $c_zero32

# Single PL Clock Domain (pl_clk0 = 142.857 MHz, ARC-05)
connect_bd_net [get_bd_pins zynq_ultra_ps_e_0/pl_clk0] \
    [get_bd_pins proc_sys_reset_0/slowest_sync_clk] \
    [get_bd_pins zynq_ultra_ps_e_0/maxihpm0_fpd_aclk] \
    [get_bd_pins zynq_ultra_ps_e_0/maxihpm0_lpd_aclk] \
    [get_bd_pins zynq_ultra_ps_e_0/saxihp0_fpd_aclk] \
    [get_bd_pins zynq_ultra_ps_e_0/saxihp1_fpd_aclk] \
    [get_bd_pins zynq_ultra_ps_e_0/saxihp2_fpd_aclk] \
    [get_bd_pins axi_smc_fpd/aclk] \
    [get_bd_pins axi_smc_lpd/aclk] \
    [get_bd_pins axi_smc_hp0/aclk] \
    [get_bd_pins axi_smc_hp1/aclk] \
    [get_bd_pins axi_smc_hp2/aclk] \
    [get_bd_pins ocean_drive_filters_0/ap_clk] \
    [get_bd_pins ode_hil_plant_0/ap_clk] \
    [get_bd_pins ode_nn_temp_0/ap_clk] \
    [get_bd_pins axi_bram_ctrl_fpd/s_axi_aclk] \
    [get_bd_pins axi_bram_ctrl_lpd/s_axi_aclk] \
    [get_bd_pins free_cycle_counter_0/clk] \
    [get_bd_pins ode_timebase64_0/clk]

# Reset Network
connect_bd_net [get_bd_pins zynq_ultra_ps_e_0/pl_resetn0] [get_bd_pins proc_sys_reset_0/ext_reset_in]
connect_bd_net [get_bd_pins proc_sys_reset_0/peripheral_aresetn] \
    [get_bd_pins axi_smc_fpd/aresetn] \
    [get_bd_pins axi_smc_lpd/aresetn] \
    [get_bd_pins axi_smc_hp0/aresetn] \
    [get_bd_pins axi_smc_hp1/aresetn] \
    [get_bd_pins axi_smc_hp2/aresetn] \
    [get_bd_pins ocean_drive_filters_0/ap_rst_n] \
    [get_bd_pins ode_hil_plant_0/ap_rst_n] \
    [get_bd_pins ode_nn_temp_0/ap_rst_n] \
    [get_bd_pins axi_bram_ctrl_fpd/s_axi_aresetn] \
    [get_bd_pins axi_bram_ctrl_lpd/s_axi_aresetn] \
    [get_bd_pins free_cycle_counter_0/rst_n] \
    [get_bd_pins ode_timebase64_0/rst_n]

# AXI Master/Slave Connections
connect_bd_intf_net [get_bd_intf_pins zynq_ultra_ps_e_0/M_AXI_HPM0_FPD] [get_bd_intf_pins axi_smc_fpd/S00_AXI]
connect_bd_intf_net [get_bd_intf_pins axi_smc_fpd/M00_AXI] [get_bd_intf_pins ocean_drive_filters_0/s_axi_control]
connect_bd_intf_net [get_bd_intf_pins axi_smc_fpd/M01_AXI] [get_bd_intf_pins ode_timebase64_0/s_axi_fpd]
connect_bd_intf_net [get_bd_intf_pins axi_smc_fpd/M02_AXI] [get_bd_intf_pins ode_hil_plant_0/s_axi_control]
connect_bd_intf_net [get_bd_intf_pins axi_smc_fpd/M03_AXI] [get_bd_intf_pins ode_nn_temp_0/s_axi_control]
connect_bd_intf_net [get_bd_intf_pins axi_smc_fpd/M04_AXI] [get_bd_intf_pins axi_bram_ctrl_fpd/S_AXI]

connect_bd_intf_net [get_bd_intf_pins zynq_ultra_ps_e_0/M_AXI_HPM0_LPD] [get_bd_intf_pins axi_smc_lpd/S00_AXI]
connect_bd_intf_net [get_bd_intf_pins axi_smc_lpd/M00_AXI] [get_bd_intf_pins ode_timebase64_0/s_axi_lpd]
connect_bd_intf_net [get_bd_intf_pins axi_smc_lpd/M01_AXI] [get_bd_intf_pins axi_bram_ctrl_lpd/S_AXI]

connect_bd_intf_net [get_bd_intf_pins axi_bram_ctrl_fpd/BRAM_PORTA] [get_bd_intf_pins blk_mem_gen_ipc/BRAM_PORTA]
connect_bd_intf_net [get_bd_intf_pins axi_bram_ctrl_lpd/BRAM_PORTA] [get_bd_intf_pins blk_mem_gen_ipc/BRAM_PORTB]

connect_bd_intf_net [get_bd_intf_pins ocean_drive_filters_0/m_axi_gmem_in]  [get_bd_intf_pins axi_smc_hp0/S00_AXI]
connect_bd_intf_net [get_bd_intf_pins axi_smc_hp0/M00_AXI] [get_bd_intf_pins zynq_ultra_ps_e_0/S_AXI_HP0_FPD]

connect_bd_intf_net [get_bd_intf_pins ocean_drive_filters_0/m_axi_gmem_out] [get_bd_intf_pins axi_smc_hp1/S00_AXI]
connect_bd_intf_net [get_bd_intf_pins axi_smc_hp1/M00_AXI] [get_bd_intf_pins zynq_ultra_ps_e_0/S_AXI_HP1_FPD]

connect_bd_intf_net [get_bd_intf_pins ode_hil_plant_0/m_axi_trace]          [get_bd_intf_pins axi_smc_hp2/S00_AXI]
connect_bd_intf_net [get_bd_intf_pins axi_smc_hp2/M00_AXI] [get_bd_intf_pins zynq_ultra_ps_e_0/S_AXI_HP2_FPD]

# Legacy 32-bit timer for ocean_drive_filters
connect_bd_net [get_bd_pins free_cycle_counter_0/count_out] [get_bd_pins ocean_drive_filters_0/hw_timer]

# Global 64-bit PL Timebase distribution (ARC-02)
connect_bd_net [get_bd_pins ode_timebase64_0/time64_out] \
    [get_bd_pins ode_hil_plant_0/time64_in] \
    [get_bd_pins ode_nn_temp_0/time64_in]

# Direct PL Real-Time Control Loop Wiring: ode_timebase64 <-> ode_hil_plant <-> ode_nn_temp
connect_bd_net [get_bd_pins ode_timebase64_0/pwm_duty_a_out]  [get_bd_pins ode_hil_plant_0/pwm_duty_a_in]
connect_bd_net [get_bd_pins ode_timebase64_0/pwm_duty_b_out]  [get_bd_pins ode_hil_plant_0/pwm_duty_b_in]
connect_bd_net [get_bd_pins ode_timebase64_0/pwm_duty_c_out]  [get_bd_pins ode_hil_plant_0/pwm_duty_c_in]
connect_bd_net [get_bd_pins ode_timebase64_0/pwm_gate_en_out] [get_bd_pins ode_hil_plant_0/pwm_gate_en_in]

connect_bd_net [get_bd_pins ode_hil_plant_0/pwm_irq_out]      [get_bd_pins ode_timebase64_0/pwm_irq_in]
connect_bd_net [get_bd_pins ode_hil_plant_0/pwm_reload_out]   [get_bd_pins ode_timebase64_0/pwm_reload_in]
connect_bd_net [get_bd_pins ode_hil_plant_0/ocp_trip_out]     [get_bd_pins ode_timebase64_0/ocp_trip_in]
connect_bd_net [get_bd_pins ode_hil_plant_0/hil_miss_out]     [get_bd_pins ode_timebase64_0/hil_miss_in]
connect_bd_net [get_bd_pins ode_hil_plant_0/hil_running_out]  [get_bd_pins ode_timebase64_0/hil_running_in]
connect_bd_net [get_bd_pins ode_hil_plant_0/adc_ia_out]       [get_bd_pins ode_timebase64_0/adc_ia_in]
connect_bd_net [get_bd_pins ode_hil_plant_0/adc_ib_out]       [get_bd_pins ode_timebase64_0/adc_ib_in]
connect_bd_net [get_bd_pins ode_hil_plant_0/adc_ic_out]       [get_bd_pins ode_timebase64_0/adc_ic_in]
connect_bd_net [get_bd_pins ode_hil_plant_0/adc_vdc_out]      [get_bd_pins ode_timebase64_0/adc_vdc_in]
connect_bd_net [get_bd_pins ode_hil_plant_0/enc_theta_m_out]  [get_bd_pins ode_timebase64_0/enc_theta_m_in]
connect_bd_net [get_bd_pins ode_hil_plant_0/enc_theta_e_out]  [get_bd_pins ode_timebase64_0/enc_theta_e_in]
connect_bd_net [get_bd_pins ode_hil_plant_0/enc_index_out]    [get_bd_pins ode_timebase64_0/enc_index_in]
connect_bd_net [get_bd_pins ode_hil_plant_0/enc_omega_out] \
    [get_bd_pins ode_timebase64_0/enc_omega_in] \
    [get_bd_pins ode_nn_temp_0/pl_omega_in]
connect_bd_net [get_bd_pins ode_hil_plant_0/pwm_carrier_out]  [get_bd_pins ode_timebase64_0/pwm_carrier_in]
connect_bd_net [get_bd_pins ode_hil_plant_0/pwm_period_out]   [get_bd_pins ode_timebase64_0/pwm_period_in]

# HIL Step Histogram Strobe (100% coverage in PL BRAM, NFR-01)
connect_bd_net [get_bd_pins ode_hil_plant_0/hil_step_done_out_ap_vld] [get_bd_pins and_hil_vld/Op1]
connect_bd_net [get_bd_pins ode_hil_plant_0/hil_step_done_out]        [get_bd_pins and_hil_vld/Op2]
connect_bd_net [get_bd_pins and_hil_vld/Res]                          [get_bd_pins ode_timebase64_0/hil_step_valid]
connect_bd_net [get_bd_pins ode_hil_plant_0/hil_step_cycles_out]      [get_bd_pins ode_timebase64_0/hil_step_cycles]

# NN Virtual Temperature -> Timebase/R5F + HIL Trace
connect_bd_net [get_bd_pins ode_nn_temp_0/nn_t_mag_out] \
    [get_bd_pins ode_timebase64_0/nn_t_mag_in] \
    [get_bd_pins ode_hil_plant_0/nn_t_mag_in]
connect_bd_net [get_bd_pins ode_nn_temp_0/nn_t_wnd_out]          [get_bd_pins ode_timebase64_0/nn_t_wnd_in]
connect_bd_net [get_bd_pins ode_nn_temp_0/nn_derate_scale_out]   [get_bd_pins ode_timebase64_0/nn_derate_scale_in]
connect_bd_net [get_bd_pins ode_nn_temp_0/nn_derate_status_out]  [get_bd_pins ode_timebase64_0/nn_derate_status_in]

# Clean zero tie-offs
connect_bd_net [get_bd_pins const_zero_1/dout] \
    [get_bd_pins ode_timebase64_0/ext_isr_lat_valid] \
    [get_bd_pins ode_timebase64_0/ext_isr_exec_valid]
connect_bd_net [get_bd_pins const_zero_16/dout] [get_bd_pins ode_hil_plant_0/theta_est_in]
connect_bd_net [get_bd_pins const_zero_32/dout] \
    [get_bd_pins ode_timebase64_0/ext_isr_lat_cycles] \
    [get_bd_pins ode_timebase64_0/ext_isr_exec_cycles] \
    [get_bd_pins ode_nn_temp_0/pl_id_in] \
    [get_bd_pins ode_nn_temp_0/pl_iq_in] \
    [get_bd_pins ode_nn_temp_0/pl_ud_in] \
    [get_bd_pins ode_nn_temp_0/pl_uq_in] \
    [get_bd_pins ode_nn_temp_0/pl_vdc_in] \
    [get_bd_pins ode_nn_temp_0/pl_t_amb_in] \
    [get_bd_pins ode_nn_temp_0/pl_t_cool_in]

# Interrupt Concatenation -> pl_ps_irq0[2:0] (GIC SPI 89, 90, 91)
connect_bd_net [get_bd_pins ocean_drive_filters_0/interrupt]   [get_bd_pins xlconcat_irq/In0]
connect_bd_net [get_bd_pins ode_timebase64_0/r5f_pwm_irq_out]  [get_bd_pins xlconcat_irq/In1]
connect_bd_net [get_bd_pins ode_hil_plant_0/interrupt]         [get_bd_pins xlconcat_irq/In2]
connect_bd_net [get_bd_pins xlconcat_irq/dout]                 [get_bd_pins zynq_ultra_ps_e_0/pl_ps_irq0]

# Deterministic Dual-Master Address Map (matching hardware/common/ode_regs.h bit-for-bit)
# Assign FPD & LPD peripheral segments explicitly by slave interface path (immune to auto-naming).
proc map_ps_slave {slave_seg_path offset range} {
    set sseg [get_bd_addr_segs $slave_seg_path]
    if {$sseg eq ""} {
        error "Slave address segment not found: $slave_seg_path"
    }
    assign_bd_address -target_address_space [get_bd_addr_spaces zynq_ultra_ps_e_0/Data] \
        $sseg -offset $offset -range $range
    puts "INFO: Mapped $slave_seg_path -> $offset ($range)"
}

# FPD (Cortex-A53 Linux UIO: 0xA0000000 .. 0xA0043FFF)
map_ps_slave "/ocean_drive_filters_0/s_axi_control/Reg" 0xA0000000 64K
map_ps_slave "/ode_timebase64_0/s_axi_fpd/reg0"         0xA0010000 64K
map_ps_slave "/ode_hil_plant_0/s_axi_control/Reg"       0xA0020000 64K
map_ps_slave "/ode_nn_temp_0/s_axi_control/Reg"         0xA0030000 64K
map_ps_slave "/axi_bram_ctrl_fpd/S_AXI/Mem0"            0xA0040000 16K

# LPD (Cortex-R5F_0 Direct Low-Latency MMIO: 0x80000000 .. 0x80013FFF)
map_ps_slave "/ode_timebase64_0/s_axi_lpd/reg0"         0x80000000 64K
map_ps_slave "/axi_bram_ctrl_lpd/S_AXI/Mem0"            0x80010000 16K

# Assign remaining DMA master segments (HP0, HP1, HP2 -> DDR4)
assign_bd_address

save_bd_design
validate_bd_design

set bd_file [get_files ${bd_name}.bd]
# Global BD synthesis avoids spawning 17 separate OOC Vivado processes (~3.8 GB each),
# cutting peak host RAM from >17 GB to ~5 GB and total build time by ~5x on 16 GB laptops.
set_property synth_checkpoint_mode None $bd_file
make_wrapper -files $bd_file -top
add_files -norecurse [file normalize "$prj_dir/${prj_name}.gen/sources_1/bd/${bd_name}/hdl/${bd_name}_wrapper.v"]
set_property top ${bd_name}_wrapper [current_fileset]
update_compile_order -fileset sources_1

# Synthesize, Implement, Verify WNS >= 0 (NFR-06) & Export Bitstream + XSA
set_param general.maxThreads 4
launch_runs synth_1 -jobs 2
wait_on_run synth_1
if {[get_property PROGRESS [get_runs synth_1]] ne "100%"} {
    error "Ocean Drive E Synthesis failed!"
}

launch_runs impl_1 -to_step write_bitstream -jobs 2
wait_on_run impl_1
if {[get_property PROGRESS [get_runs impl_1]] ne "100%"} {
    error "Ocean Drive E Implementation or write_bitstream failed!"
}

open_run impl_1
report_timing_summary -delay_type max -report_unconstrained -check_timing_verbose -max_paths 10 -file "$build_dir/ode_timing_summary.rpt"
report_utilization -file "$build_dir/ode_utilization.rpt"

set wns [get_property STATS.WNS [get_runs impl_1]]
set whs [get_property STATS.WHS [get_runs impl_1]]
puts "INFO: Ocean Drive E Implementation completed: WNS = $wns ns, WHS = $whs ns"
if {$wns < 0.0} {
    error "Timing failed (NFR-06): WNS ($wns ns) < 0.0 ns!"
}

file copy -force "$prj_dir/${prj_name}.runs/impl_1/${bd_name}_wrapper.bit" "$build_dir/ocean_drive_e.bit"
write_hw_platform -fixed -include_bit -force -file "$build_dir/ocean_drive_e.xsa"
puts "SUCCESS: Exported $build_dir/ocean_drive_e.bit and ocean_drive_e.xsa"
exit
