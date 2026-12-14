# SPDX-License-Identifier: MIT
# Ocean Drive E — Vitis HLS 2026.2 Synthesis & IP Export Script for ode_nn_temp
# Target: AMD Kria KV260 (xck26-sfvc784-2LV-c) @ 142.857143 MHz (7.000 ns period)
# Output: hardware/build/ip/ode_nn_temp_ip.zip (VLNV oceandrive:hls:ode_nn_temp:1.0)

set nn_dir     [file normalize [file dirname [info script]]]
set repo_root  [file normalize "$nn_dir/../../.."]
set build_root [file normalize "$repo_root/hardware/build"]
set proj_root  "$build_root/hls_nn"

file mkdir "$proj_root"
file mkdir "$build_root/ip"
cd "$proj_root"

open_project -reset prj_ode_nn_temp
set_top ode_nn_temp

add_files "$nn_dir/ode_nn_weights.h"
add_files "$nn_dir/ode_nn_temp.h"
add_files "$nn_dir/ode_nn_temp.cpp"

add_files -tb "$nn_dir/tb_ode_nn_temp.cpp"
add_files -tb "$repo_root/sim/train/test_vectors_nn.csv"

open_solution -reset "sol_kv260"
set_part {xck26-sfvc784-2LV-c}
create_clock -period 7.000 -name default

# 1. C-Simulation (NN-06 0-LSB bit-exact parity + NN-08 derating curve + EWMA smoke)
csim_design -clean

# 2. C-Synthesis (RTL generation, latency & LUT/FF/DSP/BRAM reports)
csynth_design

# 3. Export Vivado IP Catalog archive (VLNV oceandrive:hls:ode_nn_temp:1.0)
export_design -rtl verilog -format ip_catalog -vendor oceandrive -library hls -version 1.0 -output "$build_root/ip/ode_nn_temp_ip.zip"

exit
