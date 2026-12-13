# Standalone FPGA Hardware Selftest (`hardware/selftest`)

> **FPGA Tooling:** Vitis HLS / Vivado `2026.2` · **Target Kernel:** Ubuntu 24.04 Kria (`6.8.0-1036-xilinx`)

Validates the PS–PL path independently of the 3D engine: binds `/dev/uio*` (`0xA0000000`), allocates physical DDR via `/dev/od_cma`, runs both `1280x720` `OD_MODE_DOWNSCALE_4X` and `320x180` direct modes, and reads hardware `CYCLE_COUNT` (`0x80`).

## Build & Run (KV260)

```bash
cd hardware/selftest && make
sudo ./fpga_selftest                        # built-in synthetic 1280x720 pattern
sudo ./fpga_selftest /path/to/frame.ppm     # custom P6 PPM input
```

## Verified Hardware Measurements (`6.8.0-1036-xilinx`, `142.857 MHz`, `n=25` Idle / `n=10` Concurrent `S1`)

- `mode=0x1` (`1280x720` 4x4 downscale -> `640x360` atlas): idle median `349,887` cycles (`2.449 ms` HW, `wall=2.521 ms`, `1,881.4 MB/s`); concurrent `S1` median `349,935.5` cycles (`2.450 ms` HW, `wall=2.471 ms`).
- `mode=0x0` (`320x180` direct -> `640x360` atlas): idle median `205,219` cycles (`1.437 ms` HW, `wall=1.441 ms`, `801.9 MB/s`); concurrent `S1` median `205,255` cycles (`1.437 ms` HW, `wall=1.551 ms`).
- **Bit-Exact Parity:** `0` pixel differences across `640x360` (`691,215` B PPM / RGBA SHA-256 `e43b14d1...`) vs. HLS C-simulation and `-O3` Cortex-A53 `bench_cpu_filters` (`1T` and `4T`, [`fpga_hw_atlas_640x360.png`](fpga_hw_atlas_640x360.png)).
- See also [`perf_kv260_fixed_timestep.csv`](../../data/measured/legacy_fixed_timestep_capture/perf_kv260_fixed_timestep.csv) (`~205,266` cycles = `1.437 ms` @ `142.857 MHz` during an offline capture) and [`ocean_drive_filters_csynth.rpt`](../../docs/assets/reports/ocean_drive_filters_csynth.rpt).
