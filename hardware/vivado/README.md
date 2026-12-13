# Vivado Block Design & Bitstream Flow (`hardware/vivado`)

> **Tool Version:** Vivado `2026.2` (`xck26-sfvc784-2LV-c`) · **Target Kernel:** `6.8.0-1036-xilinx`

Generates the Zynq UltraScale+ block design via `build_overlay.tcl`, wiring `zynq_ultra_ps_e_0` (`M_AXI_HPM0_FPD`, `S_AXI_HP0/HP1_FPD`, `pl_ps_irq0[0]`, `pl_clk0`) to `ocean_drive_filters_0`, three AXI SmartConnect cores, `proc_sys_reset_0`, and `free_cycle_counter_0`. `kv260_overlay.xdc` keeps bitstream compression off (required by Linux `fpga_manager`) with zero PL I/O pin constraints.

```bash
# Linux (after HLS IP export into ../build/ip/repo; tested Windows flow uses ..\build_all.ps1):
mkdir -p ../build/vivado && vivado -mode batch -nojournal -log ../build/vivado/vivado.log -source build_overlay.tcl
```

- **Routed Evidence:** [`vivado_utilization.rpt`](../../docs/assets/reports/vivado_utilization.rpt) (`8,119` LUTs / `6.93%`, `6.5` BRAM36 / `4.51%`, `48` DSP / `3.85%`, `0` IOBs) and [`vivado_timing_summary.rpt`](../../docs/assets/reports/vivado_timing_summary.rpt) (`142.857 MHz`, `WNS = +1.294 ns`, `TNS = 0.000 ns`).
