# Verilog Hardware Cycle Counter (`hardware/rtl`)

> **Tool Version:** Vivado `2026.2` (`bd_free_cycle_counter_0_0`) · **Clock:** `142.857 MHz` (`clk_pl_0`)

Free-running 32-bit PL clock counter (`free_cycle_counter.v`) wired to `ocean_drive_filters/hw_timer`, latched across each pipeline run into AXI-Lite `CYCLE_COUNT` (`0x80`) for cycle-accurate duration reads over `generic-uio`.

Synthesized inside [`../vivado/build_overlay.tcl`](../vivado/build_overlay.tcl) and verified in [`vivado_utilization.rpt`](../../docs/assets/reports/vivado_utilization.rpt), [`vivado_timing_summary.rpt`](../../docs/assets/reports/vivado_timing_summary.rpt) (`WNS = +1.294 ns`), and [`perf_kv260_fixed_timestep.csv`](../../data/measured/legacy_fixed_timestep_capture/perf_kv260_fixed_timestep.csv) (`~205,266` cycles = `1.437 ms` @ `142.857 MHz`).
