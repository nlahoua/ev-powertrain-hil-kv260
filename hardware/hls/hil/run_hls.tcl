# SPDX-License-Identifier: MIT
# Vitis HLS 2026.2 reproducible build script for Ocean Drive E HIL Plant IP (ode_hil_plant)
# Target: AMD Kria KV260 (xck26-sfvc784-2LV-c), 142.857 MHz PL clock (HLS target 6.667 ns / 150 MHz)
# Usage:  vitis-run --mode hls --tcl run_hls.tcl

set hil_dir    [file normalize [file dirname [info script]]]
set hw_root    [file normalize "$hil_dir/../.."]
set repo_root  [file normalize "$hw_root/.."]
set build_root [file normalize "$hw_root/build"]
set work_dir   [file normalize "$build_root/hls_hil"]
set gv_dir     [file normalize "$repo_root/sim/reference/golden_vectors"]

file mkdir "$build_root/ip"
file mkdir "$work_dir"
cd "$work_dir"

open_project -reset prj_ode_hil
set_top ode_hil_plant

add_files "$hil_dir/ode_hil_luts.h"
add_files "$hil_dir/ode_hil_plant.h"
add_files "$hil_dir/ode_hil_plant.cpp"

add_files -tb "$hil_dir/tb_ode_hil_plant.cpp" -cflags "-O2"
add_files -tb "$gv_dir/gv01_torque_step.csv"
add_files -tb "$gv_dir/gv02_field_weakening_ramp.csv"
add_files -tb "$gv_dir/gv03_deadtime_distortion.csv"

open_solution -reset "sol_kv260"
set_part {xck26-sfvc784-2LV-c}
create_clock -period 6.667 -name default
config_interface -m_axi_addr64=true -m_axi_alignment_byte_size=16 -m_axi_max_widen_bitwidth=128

# 1. C-Simulation (VAL-01, VAL-02, VAL-03, SIM-05..SIM-13 golden-vector & fault verification)
csim_design -clean -O

# 2. C-Synthesis (verify <= 100 PL cycles latency, < 6.667 ns clock, lean LUT/DSP/BRAM)
csynth_design

# 3. Export Vivado IP Catalog archive (VLNV: oceandrive:hls:ode_hil_plant:1.0)
export_design -rtl verilog -format ip_catalog -vendor oceandrive -library hls -version 1.0 \
    -output "$build_root/ip/ode_hil_plant_ip.zip"

# Preserve synthesis report in build output directory for easy inspection/archival
set rpt_src "$work_dir/prj_ode_hil/sol_kv260/syn/report/ode_hil_plant_csynth.rpt"
if {[file exists $rpt_src]} {
    file copy -force $rpt_src "$work_dir/ode_hil_plant_csynth.rpt"
    puts "INFO: Copied csynth report to $work_dir/ode_hil_plant_csynth.rpt"
}

exit
