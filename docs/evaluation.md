# Ocean Drive KV260 — Performance Evaluation Methodology & Verified Audit

Evaluation protocol, metric sources, experimental controls, and verified hardware report audit for **Ocean Drive KV260** on the **AMD Kria KV260 Vision AI Starter Kit** (`xck26-sfvc784-2LV-c`, Ubuntu 24.04 `6.8.0-1036-xilinx`).

---

## 1. Real-Time Measurement Protocol (`S0`–`S4`)

All benchmark runs compare scenarios at `1280x720 @ 50 Hz` (`--vsync 2`, `40.0 ms` frame budget) with `gdm3` and `kria-dashboard` stopped, board UTC clock synchronized before capture, and `warmup = 5.0 s` discarded per run via `analysis/evaluate.py`:

| Scenario | Configuration | CLI Flags | Repeats x Duration | Purpose |
|---|---|---|---|---|
| **`S0`** | **Idle OS Baseline** | Engine stopped, `gdm3` & `kria-dashboard` stopped | `3 x 60 s` | Floor SOM power and Cortex-A53 idle load |
| **`S1`** | **3D Engine Only** | `--mode 1280x720 --presentation-once --no-hud` *(PL flags omitted)* | `3 x 96 s` | Mali-400 MP2 + Pure-Pursuit CPU/GPU baseline |
| **`S3`** | **PS GPU + PL Direct (`320x180`)** | `--mode 1280x720 --presentation-once --hud --fpga-tiles` | `3 x 96 s` | Standard heterogeneous showcase configuration |
| **`S4`** | **PS GPU + PL Downscale (`1280x720`)** | `--mode 1280x720 --presentation-once --hud --fpga-fullres` | `3 x 96 s` | Full-res PL 4x4 hardware downscale DDR stress |

### Per-Frame Raw Telemetry (`--log-raw-csv`) & Synchronized System Sensors

- **Unclamped Raw Frame Times:** `engine/main.c --log-raw-csv` buffers unclamped monotonic `raw_frame_ms` (measured before the simulation `dt` clamp), `build_ms`, `flip_wait_ms`, `swap_ms`, `present_ms`, `late_delta`, `dyn_tier`, and `fpga_cycles` in RAM and flushes once on exit to eliminate mid-loop disk I/O jitter.
- **2 Hz Sysfs Collector (`analysis/logger.py`):** Samples `/proc/stat`, `/sys/devices/system/cpu/*/cpufreq`, `/proc/meminfo`, `INA260` SOM power/voltage/current, and Xilinx `AMS` PS/PL temperatures, merged with per-frame logs by `analysis/merge_campaign.py`.
- **Fair PL vs. CPU Reference Baseline (`hardware/cpu_reference/`):** Compares `fpga_selftest` (`CYCLE_COUNT` hardware execution) on the same day against a pure-C99 integer-exact software implementation compiled with `-O3 -mcpu=cortex-a53` on 1 thread (`taskset -c 0`) and 4 threads (`taskset -c 0-3`), median of 25 runs — explicitly noting that the C99 reference is scalar GCC auto-vectorized code rather than hand-written NEON intrinsics.

### Experimental Controls & Plausibility Assertions

- **`INA260` vs. Wall Power:** Onboard `INA260` measures total K26 SOM DC power (`~3–5 W`), excluding KV260 carrier peripherals and AC/DC PSU efficiency losses.
- **`llvmpipe` Preview Isolation:** Host Docker (`kv260-preview`) runs Mesa `llvmpipe` for deterministic visual pixel regression (`tools/check_regression.sh`) and is never used for timing claims.
- **`analysis/evaluate.py --strict` Invariants:** Enforces `P ≈ U * I / 1000` (`<= 5%` multi-sample mean/median envelope; sequential sysfs reads on `INA260` I2C registers introduce transient conversion skew on GPU current spikes), `fpga_ms ≈ fpga_cycles / pl_clk_hz * 1000` (`<= 2%`), monotonic `t_rel_s`, and physical sensor bounds.

---

## 2. Verified PL Implementation & Clock Audit (`docs/assets/reports/*`)

| Metric | Verified Result | Source Report |
|---|---|---|
| **Routed PL Clock (`clk_pl_0`)** | `142.857 MHz` (`7.000 ns` period) | [`vivado_timing_summary.rpt`](assets/reports/vivado_timing_summary.rpt) |
| **Routed Timing Closure** | `WNS = +1.294 ns`, `TNS = 0.000 ns` (`0 / 41,693` failing; `WPWS = 2.000 ns`) | [`vivado_timing_summary.rpt`](assets/reports/vivado_timing_summary.rpt) |
| **CLB LUTs / Registers** | `8,119 / 117,120` (`6.93%` LUT), `8,385 / 234,240` (`3.58%` FF) | [`vivado_utilization.rpt`](assets/reports/vivado_utilization.rpt) |
| **BRAM / DSP / Bonded IOBs** | `6.5 / 144` BRAM36 (`4.51%`), `48 / 1,248` DSP48E2 (`3.85%`), `0 / 189` IOB | [`vivado_utilization.rpt`](assets/reports/vivado_utilization.rpt) |
| **HLS Estimate (`150 MHz` target)** | Est. `4.867 ns` (`205.47 MHz`); `168,748` cyc (`320x180`), `230,477` cyc (`1280x720`) | [`ocean_drive_filters_csynth.rpt`](assets/reports/ocean_drive_filters_csynth.rpt) |

- **Clock Reference Alignment (`142.857 MHz` vs. `150 MHz`):** While Vitis HLS (`run_hls.tcl`) and Vivado (`build_overlay.tcl`) target `150 MHz`, ZynqMP PS PLL divider rounding yields `142.857 MHz` (`7.000 ns`). Firmware (`hardware/common/fpga_filter_regs.h`, `OD_FPGA_PL_CLK_HZ = 142857143ULL`) converts hardware `CYCLE_COUNT` cleanly at `142.857 MHz` (`168,748` cycles = `1.181 ms`, `230,477` cycles = `1.613 ms`, and `205,227` silicon selftest cycles = `1.437 ms`).
- **Historical Offline Capture Classification:** [`perf_kv260_fixed_timestep.csv`](../data/measured/legacy_fixed_timestep_capture/perf_kv260_fixed_timestep.csv) (`2,400` frames, `11.09 ms` EMA mean render time, `3.72 W` mean INA260 SOM power with `kria-dashboard` active, `fpga_ms` computed using nominal `150 MHz`) was captured using a fixed `0.040 s` offline simulation timestep (`dyn_tier=0` `960x540`) rather than real-time HDMI vsync pacing; see its [`meta.json`](../data/measured/legacy_fixed_timestep_capture/meta.json).

---

## 3. Measured Real-Time KV260 Campaign Results (`20261213_kv260`)

Measured under real-time `1280x720 @ 50 Hz` (`--vsync 2`, asynchronous Mali-400 pipelining without `OCEAN_STATS=2` `glFinish()`) on commit `90f3b4b` (`1,980 / 2,100` post-warmup 2 Hz system rows; `18,589 / 19,561` post-warmup raw frames; `synthetic=false`; `clock_offset_sec=-7`). Full data lives in [`data/measured/20261213_kv260/`](../data/measured/20261213_kv260/) and [`data/processed/summary.md`](../data/processed/summary.md).

![KV260 Scenario Small Multiples](assets/eval_scenario_overview.png)

### Scenario Summary (Post-Warmup, `warmup = 5.0 s`)

| Scenario | Frames (`n`) | Frame ms (`mean / median / p95 / p99`) | Late VBlanks (`>40.0 ms` raw) | SOM Power (`mean / p95`) | PS FPD / PL Temp (`mean`) | CPU % (`mean`) | PL ms (`mean`) |
|---|---:|---|---:|---|---|---|---|
| **`S0` Idle** | — | — | — | `3175 / 3230 mW` | `26.35 / 24.87 C` | `0.4%` | — |
| **`S1` Engine Only** | `6,744` | `40.50 / 40.00 / 40.19 / 60.05` | `50.4%` *(50 Hz boundary)* | `3797 / 4250 mW` | `26.93 / 25.21 C` | `5.4%` | — |
| **`S3` PS + PL (`320x180`)** | `6,750` | `40.49 / 40.02 / 47.48 / 60.00` | `150` (`2.22%` late VBlanks; `52.9%` `>40.0 ms`) | `3814 / 4210 mW` | `27.17 / 25.42 C` | `8.0%` | `1.437` |
| **`S4` Full-Res (`1280x720`)** | `5,095` | `50.88 / 39.96 / 109.53 / 128.31` | `1,194` (`23.4%` late VBlanks; `43.7%` `>40.0 ms`) | `3720 / 4170 mW` | `27.06 / 25.36 C` | `11.7%` | `2.451` |

- **25 FPS Real-Time Behavior:** `S3` adds `+0.00 ms` to mean frame time (`40.49` vs. `40.50 ms` in `S1`, `24.69 FPS` mean steady cadence) and `+17 mW` average SOM power (`+639 mW` above `S0` idle). Because two 50 Hz display refreshes equal exactly `40.000 ms`, crystal/scheduling jitter causes `52.9%` of raw frame deltas to read `40.01-40.05 ms` while only `150` of `6,750` frames (`2.22%`) actually miss a VBlank slot (`p95 = 47.48 ms`, `p99 = 60.00 ms`).
- **`S4` Full-Res Readback Note:** `S4` reads `1280x720` RGBA via synchronous `glReadPixels`, creating bimodal DDR stalls (`p95 = 109.53 ms`, `1,194` late VBlanks, effective throughput `1,000 / 50.88 = 19.65 FPS`). Arithmetic averaging of instantaneous `1000 / raw_frame_ms` reads `26.17` in the overview bar due to alternating short (`16.5 ms`) catch-up intervals after stalled (`109+ ms`) frames.

![Synchronized Time Series](assets/eval_timeseries_small_multiples.png)
![Frame Time Distribution](assets/eval_frametime_distribution.png)

### PL Co-Processor vs. Cortex-A53 `-O3` & Concurrent AXI Isolation

Measured in [`cpu_vs_pl_benchmark.json`](../data/measured/20261213_kv260/cpu_vs_pl_benchmark.json) with bit-exact parity (`0` pixel diffs, RGBA SHA-256 `e43b14d1...`) between `fpga_selftest`, HLS C-sim, and `-O3 -mcpu=cortex-a53` (`bench_cpu_filters`, scalar C99 without hand-tuned NEON intrinsics):

| Workload | PL Idle (`n=25` med) | PL Concurrent `S1` (`n=10` med) | CPU `1T` (`-O3` med) | CPU `4T` (`-O3` med) | PL HW Speedup (`1T` / `4T`) | PL Wall Speedup (`1T` / `4T`) |
|---|---|---|---|---|---|---|
| **Direct (`320x180`)** | `1.437 ms` HW / `1.441 ms` wall (`205,219` cyc) | `1.437 ms` HW (`205,255` cyc, `+0.02%`) | `9.325 ms` | `2.875 ms` | **`6.49x`** / **`2.00x`** | **`6.47x`** / **`2.00x`** |
| **Downscale (`1280x720`)** | `2.449 ms` HW / `2.521 ms` wall (`349,887` cyc) | `2.450 ms` HW (`349,935.5` cyc, `+0.01%`) | `14.089 ms` | `4.306 ms` | **`5.75x`** / **`1.76x`** | **`5.59x`** / **`1.71x`** |

- **`--log-raw-csv` Logging Overhead ([`logging_overhead.json`](../data/measured/20261213_kv260/logging_overhead.json)):** `40.512 ms` mean windowed frame time across `S3 run01-03` with RAM-buffered `--log-raw-csv` (`304 KB` max CSV) vs. `40.513 ms` without logging (`delta = -0.001 ms`).
- **`evaluate.py --strict` Hardware Validation:** `4/4` plausibility checks **PASS** (`power_ui_consistency`: `mean 1.52%`, `median 0.14%`, `max 29.31%` due to non-atomic sequential I2C `sysfs` reads across `power1_input`/`in1_input`/`curr1_input`; `pl_cycle_latency_consistency`: `max 0.0347%`; `timestamp_monotonicity`: `0` violations; `physical_range_bounds`: `0` violations).
