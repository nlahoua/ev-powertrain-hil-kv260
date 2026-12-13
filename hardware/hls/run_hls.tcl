# SPDX-License-Identifier: MIT
set hls_dir [file normalize [file dirname [info script]]]
set build_root [file normalize "$hls_dir/../build"]
file mkdir "$build_root/ip"

open_project -reset prj_ocean_drive_filters
set_top ocean_drive_filters
add_files "$hls_dir/ocean_drive_filters.h"
add_files "$hls_dir/ocean_drive_filters.cpp"
add_files -tb "$hls_dir/tb_ocean_drive_filters.cpp"
add_files -tb "$hls_dir/test_frame_1280x720.ppm"

open_solution -reset "sol_kv260"
set_part {xck26-sfvc784-2LV-c}
create_clock -period 6.667 -name default
config_interface -m_axi_addr64=true -m_axi_alignment_byte_size=16 -m_axi_max_widen_bitwidth=128

csim_design -clean
csynth_design
export_design -rtl verilog -format ip_catalog -vendor oceandrive -library hls -version 1.0 -output "$build_root/ip/ocean_drive_filters_ip.zip"

exit
