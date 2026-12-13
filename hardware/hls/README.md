# Vitis HLS Video Filter IP (`hardware/hls`)

> **Tool Version:** Vitis HLS `2026.2` (part `xck26-sfvc784-2LV-c`)
> **Target Runtime Kernel:** Ubuntu 24.04 Kria (`6.8.0-1036-xilinx`) via `generic-uio`

---

## Purpose

Implements the `#pragma HLS DATAFLOW` (`II=1`) memory-to-memory filter IP (`ocean_drive_filters`). It reads 128-bit AXI4 pixel bursts from DDR, optionally downscales `1280x720` -> `320x180` (`4x4` box filter), broadcasts the stream to four parallel filter engines (Sobel Neon, Thermal Ironbow LUT, programmable 3x3 Convolution, Night-Vision/Synthwave), and writes a `640x360` 2x2 atlas or `1280x180` 1x4 strip back to DDR.

## Key Artifacts

- **HLS Kernel:** `ocean_drive_filters.h`, `ocean_drive_filters.cpp`
- **Testbench & Host Validation:** `tb_ocean_drive_filters.cpp`, `run_hls.tcl`, and bit-exact pure-C99 reference comparator in [`../cpu_reference/`](../cpu_reference/) (verified via `make -C tests/hls test` against [`tests/hls/golden_sha256.txt`](../../tests/hls/golden_sha256.txt))
- **Synthesized IP Output:** `../build/ip/ocean_drive_filters_ip.zip` (`oceandrive:hls:ocean_drive_filters:1.0`)

## Build Commands

```bash
# Windows (PowerShell): F:\Xilinx\2026.2\Vitis\bin\vitis-run.bat --mode hls --tcl run_hls.tcl
# Linux:
vitis-run --mode hls --tcl run_hls.tcl
```

## Verified HLS Metrics (`ocean_drive_filters_csynth.rpt`)

From [`docs/assets/reports/ocean_drive_filters_csynth.rpt`](../../docs/assets/reports/ocean_drive_filters_csynth.rpt) (synthesized at `6.667 ns` / `150 MHz` HLS target; routed PS clock is `142.857 MHz` in Vivado):

- **Estimated Max Clock:** `4.867 ns` (`205.47 MHz`, `1.80 ns` uncertainty)
- **HLS Total Latency:** **`168,748` cycles** (`320x180` direct, `1.181 ms` @ `142.857 MHz`) and **`230,477` cycles** (`1280x720` 4x4 downscale, `1.613 ms` @ `142.857 MHz`)
- **Pre-Route HLS Estimate:** `41` BRAM_18K (`14%`), `34` DSP (`2%`), `9,455` FF (`4%`), `14,577` LUT (`12%`) *(final routed figures are `8,119` LUT / `6.5` BRAM36 / `48` DSP in [`vivado_utilization.rpt`](../../docs/assets/reports/vivado_utilization.rpt))*

---

## Throughput Analysis

Although every inner pixel loop achieves `II=1`, the HLS synthesis report for `stage_tile_writer` ([`stage_tile_writer_csynth.rpt`](../../docs/assets/reports/stage_tile_writer_csynth.rpt#L48-L54)) shows that the outer row loop (`VITIS_LOOP_448_1`, `180` iterations) is **not pipelined**, taking `937` cycles per row (`180 x 937 = 168,660` cycles total — ~`99.95%` of direct-mode latency):

- **Per-Row Breakdown:** `322` cycles gathering 2 rows into local buffers (`VITIS_LOOP_450_2`), followed by `4 x 83 = 332` cycles of sequential AXI write bursts (`VITIS_LOOP_486_3`, `490_4`, `494_5`, `498_6`), plus `~283` cycles of loop/burst handshaking overhead.
- **Theoretical Lower Bound:** At one 128-bit beat (4 RGBA pixels) per clock, writing the `640x360` atlas (`230,400` pixels) requires at least **`57,600` beats**, making the HLS estimate `2.93x` slower than bus-beat saturation.
- **HLS Estimate vs. Silicon (`fpga_selftest`):** On KV260 hardware at `142.857 MHz` (`n=25` idle), median measured `CYCLE_COUNT` exceeds the HLS schedule by **`+21.6%` in direct mode** (`205,219` vs. `168,748` cycles) and **`+51.8%` in 4x4 downscale mode** (`349,887` vs. `230,477` cycles). Running `fpga_selftest` concurrently with the Mali-400 3D engine (`S1`, `n=10`) adds `< 0.02%` (`205,255` and `349,935.5` cycles), confirming the gap stems from fixed AXI4 DDR/DisplayPort arbitration and non-overlapped FIFO refills rather than GPU saturation.
- **Candidate v1.1 Optimizations:** Adding ping-pong row buffers in `stage_tile_writer` (overlapping row `n+1` collection with row `n` AXI bursts), merging the two horizontal tiles into one `160`-beat burst per atlas row, and tuning `m_axi` `num_write_outstanding` / `max_write_burst_length` could cut latency toward the `~60k`-cycle range, subject to bit-exact `fpga_selftest` re-verification.

## Future Work

Because [`vivado_timing_summary.rpt`](../../docs/assets/reports/vivado_timing_summary.rpt) closes `clk_pl_0` at `7.000 ns` (`142.857 MHz`) with `WNS = +1.294 ns` (~`5.71 ns` critical path), increasing the ZynqMP PS PLL divider from `1000/7` to `1000/6` (`166.7 MHz`, an unverified **hypothesis**) could yield ~`17%` higher PL throughput without RTL changes if re-timed and re-verified with `fpga_selftest`.
