# SPDX-License-Identifier: MIT
# KV260 Pure PS-PL M2M Overlay Constraints
# DisplayPort (HDMI), USB, Ethernet, and Mali-400 remain completely managed by PS/Linux.
# Uncompressed bitstream is mandatory for Linux fpga_manager (.bit -> .bit.bin).
set_property BITSTREAM.GENERAL.COMPRESS FALSE [current_design]
