# Ocean Drive E — Hard-Real-Time EV Powertrain HIL Testbench on AMD Kria KV260

[![CI](https://github.com/nlahoua/ev-powertrain-hil-kv260/actions/workflows/ci.yml/badge.svg)](.github/workflows/ci.yml)
![Platform](https://img.shields.io/badge/Target-AMD%20Kria%20KV260%20(xck26--sfvc784--2LV--c)-0078D4?style=flat-square)
![Real-Time](https://img.shields.io/badge/Timescales-7%20ns%20to%2010%20min%20(11%20Decades)-10B981?style=flat-square)
![Power](https://img.shields.io/badge/SOM%20Power-3.26--4.22%20W%20(INA260)-F59E0B?style=flat-square)
![License](https://img.shields.io/badge/License-MIT%20%2F%20GPL--2.0--only-64748B?style=flat-square)

**Ocean Drive E** (`ev-powertrain-hil-kv260`) turns a single sub-5 W **AMD Kria KV260** (`Zynq UltraScale+ MPSoC`) into a complete, self-contained **Hardware-in-the-Loop (HIL) electric-drive testbench** designed for live demonstration before CTOs and PhD physicists. All **five on-chip compute domains** run simultaneously in their native timescales across **11 orders of magnitude (`7 ns` to `10 min`)** — **PL FPGA fabric** (1 MHz fixed-point IPMSM + 2-level inverter plant with `7 ns` PWM edges, `518 ns` measured silicon quantized virtual magnet-temperature neural network, 64-bit timebase, 100%-coverage BRAM histograms & hardware safety interlocks), **Cortex-R5F_0 TCM** (`20 kHz` bare-metal FOC + HFI Lock-In sensorless control, `0 B` DDR), **Cortex-A53** (`1 kHz` longitudinal vehicle/ACC, `4096`-pt FFT, Welch `H1` Bode, online `float64` cross-check), and **Arm Mali-400 MP2** (compositor-less DRM/KMS/GBM + native `1920×1080` OpenGL ES 2.0 3D Cutaway IPMSM/SiC Digital Twin and 12 scientific instruments).

> **Design Philosophy:** *Expose complexity instead of hiding it.* Every number on screen is live-measured or live-calculated with explicit unit and provenance (`[MEAS]` / `[CALC]` / `[REF]`), paired directly beside its analytical physics overlay. Zero pre-recorded telemetry, zero hardcoded metrics, zero fabricated plots ([`docs/ocean-drive-e/acceptance.md`](docs/ocean-drive-e/acceptance.md)).

---

## Showcase Media (`1920×1080` KV260 Arm Mali-400 MP2)

![Ocean Drive E — Live 1080p Mali-400 Modes A–E Showcase](docs/media/ocean_drive_e_showcase.gif)

- **Animated Showcase (`docs/media/ocean_drive_e_showcase.gif`):** *How captured:* Real `1920×1080` OpenGL ES 2.0 renders on the KV260 **Arm Mali-400 MP2** GPU (`PLATFORM=mali`, `--ode-e --ode-shots`), stepping through all 5 display modes (`A`–`E`) and the interactive `DEM-05` live parameter menu against the **live 5-engine KV260 PL + Cortex-R5F_0 silicon backend (`HW_PL_R5F`)**.
- **1080p Live Mali-400 Instrumentation Stills (`docs/media/ode_e/`):**

| Mode A — 3D IPMSM & SiC Digital Twin + KPIs | Mode C — 2×2 Engineering Lab Grid | Mode D — Focus + LaTeX Physics (`VIS-17`) | Mode E — 5-Engine X-Ray & 11-Decade Zoom |
|---|---|---|---|
| ![Mode A](docs/media/ode_e/01_modeA_twin_en.png) | ![Mode C](docs/media/ode_e/03_modeC_labgrid_en.png) | ![Mode D](docs/media/ode_e/04_modeD_focus_latex_en.png) | ![Mode E](docs/media/ode_e/05_modeE_xray_zoom_en.png) |

*(Additional 1080p captures: [Mode B Split-Screen](docs/media/ode_e/02_modeB_split_en.png) · [Act 4 Thermal Time-Lapse & `DEM-05` Parameter Menu](docs/media/ode_e/06_act4_thermal_menu_en.png). Legacy `v1.0.0` showcase media remains untouched in [`docs/media/`](docs/media/01_golden_hour_hud.png).)*

---

## Executive Audit — Measured Silicon & Verified Physics vs. Targets

Every figure below links directly to its committed KV260 log, EDA synthesis/implementation report, or automated verification artifact (`GEM-04`, `NFR-13`, `NFR-14`). Full acceptance sign-off lives in **[`docs/ocean-drive-e/acceptance.md`](docs/ocean-drive-e/acceptance.md)**.

| Subsystem / Metric | Design Target | Measured / Verified Result | Scope & Conditions | Primary Evidence |
|---|---|---|---|---|
| **Routed PL Clock & Closure (`NFR-06`)** | `142.857 MHz`, `WNS >= 0 ns` | **`142.857 MHz`**, **`WNS = +0.087 ns`**, **`TNS = 0.000 ns`**, **`WHS = +0.010 ns`**, `0 / 99,293` failing | Post-route Vivado `2026.2` (`ode_bd_wrapper`, single clock domain, `ocean-drive-e.bit.bin` SHA-256 `09e41e34a9cf`) | [`ode_timing_summary.rpt`](docs/assets/reports/ode_timing_summary.rpt) |
| **Routed PL Footprint (`NFR-07`)** | `<= 40%` LUT & DSP (`kv260-dpu` headroom) | **`22,386` LUT (`19.11%`)**, **`25,443` FF (`10.86%`)**, **`200` DSP (`16.03%`)**, **`18.5` BRAM (`12.85%`)**, `0` URAM, `0` IOB | All 5 PL blocks combined (`xck26-sfvc784-2LV-c`) — **`> 80%` LUT/DSP free** | [`ode_utilization.rpt`](docs/assets/reports/ode_utilization.rpt) · [`ode_resources_and_power.png`](docs/assets/ode_resources_and_power.png) |
| **PL HIL Plant Step (`SIM-04`, `VAL-01`)** | `<= 1.0 us` step, `<= 1.0%` RMS vs. `float64` | **`0.441–0.448 us`** live silicon (`63..64` cyc, **`0` misses** in `10.01M` steps), crystal-locked `1.000 us` (`20.000 kHz`); `gv01` `I` RMS **`0.092%`**, `gv02` `Te` **`0.333%`** | **Live KV260 Silicon** (`5M` idle + `5M` stress) + Vitis HLS `2026.2` vs. Python `float64` | [`cl5_summary.json`](data/measured/20261214_kv260_e/cl5_summary.json) · [`ode_hil_plant_csynth.rpt`](docs/assets/reports/ode_hil_plant_csynth.rpt) |
| **First-Law Energy Balance (`VAL-02`)** | `<= 0.5%` residual over `1.0 s` | **`0.00695%`** HLS fixed-point (`3.28 J / 47.27 kJ`, **72× margin**); **`3.76e-6%`** `float64` ref (`η = 94.18%`) | `1,000,000` × `1 us` steps, real `7 ns` 2-level inverter (`t_dead = 1 us`) | [`p1_verification_summary.json`](sim/reference/p1_verification_summary.json) · [`tb_ode_hil_plant.cpp`](hardware/hls/hil/tb_ode_hil_plant.cpp) |
| **Inverter `6k±1` Harmonics (`VAL-03`)** | `>= 20.0 dB` real vs. ideal reduction | **`48.96 dB`** HLS (`2.516 A` vs `0.009 A`); **`30.35 dB`** (`12`-bit noisy ADC) / **`138.36 dB`** (clean) `float64` ref | `1,500 rpm` (`f_e = 100 Hz`), `100 N·m`, `5th/7th/11th/13th/17th/19th` | [`gv03_deadtime_distortion.csv`](sim/reference/golden_vectors/gv03_deadtime_distortion.csv) · [`ode_physics_validation.png`](docs/assets/ode_physics_validation.png) |
| **MTPA & FW Corner (`VAL-04`)** | Onset within `±2.0%` analytical | **`3,455.6 rpm`** vs `3,450.7 rpm` (**`+0.14%`** `float64`; **`+0.67..+0.77%`** C99 `foc_core.c`); `233.5 N·m` (`46.5%` rel.) | P1 (`360 A`, `400 V`, `I_ch = 350 A`), smooth ramp `1k -> 12k rpm`, `0` OCP | [`controller-derivation.md`](docs/ocean-drive-e/controller-derivation.md) · [`test_foc_core.c`](tests/c/test_foc_core.c) |
| **Cortex-R5F_0 TCM `20 kHz` FOC (`NFR-03`, `VAL-06`)** | `<= 25 us` (`50%` of `50 us`), `0` misses | **Closed-loop PL-IRQ:** `p50=6.71–9.85 us`, `p99=10.75 us`, **`max=17.08 us`** (`0.385 us` IRQ lat, **`0` misses** under **`1.94 GB/s`** DDR stress) | **Live 5-Engine KV260 Silicon** (`200,195` closed-loop ISRs + `32,768` TCM bench, `0 B` DDR) | [`cl5_stress_summary.json`](data/measured/20261214_kv260_e/cl5_stress_summary.json) · [`r5f_tcm_silicon_bench.json`](data/measured/20261214_kv260_e/r5f_tcm_silicon_bench.json) |
| **Fair Linux A53 `SCHED_FIFO` (`CTL-10`, `NFR-12`)** | Fair `-O3 + NEON + 4T + FIFO` audit | Stock Ubuntu (`950000`): **`4–5` misses**, **`50.73 ms`** max spike; Tuned (`-1`): **`0` misses**, `2.36 us` p50, **`32.57 us`** idle max | **Live KV260 Silicon** (`n=100,000` each, identical `foc_core.c`, idle + 3-core DDR stress) | [`bench_a53_stock.json`](data/measured/20261214_kv260_e/bench_a53_stock.json) · [`bench_a53_tuned.json`](data/measured/20261214_kv260_e/bench_a53_tuned.json) |
| **Sensorless HFI + PLL (`VAL-08`)** | `<= 5.0° el` RMS low-speed error | **`0.23° el`** RMS / **`0.60° el`** max @ `180 rpm` (**21× margin**); **`0.02° el`** Active-Flux @ `900 rpm` | C99 `foc_core.c` with encoder scrubbed (`enc_valid=0`, `CTL-01`) | [`test_foc_core.c`](tests/c/test_foc_core.c) · [`foc_core.c`](firmware/r5f/foc_core.c) |
| **Virtual Magnet Temp NN (`VAL-07`, `NN-05..08`)** | `<= 2 K` MAE, `<= 6 K` Max, `<= 1 us`, `0`-LSB | **`0.76 K`** MAE / **`4.74 K`** Max (`T_mag`, 5 unseen profiles); **`507/507` 0-LSB on FPGA silicon** in **`518 ns`** (`74/74/74` cyc, `0`-cyc jitter) | **Live KV260 Silicon** (`ode_nn_temp` UIO + `5/5` `NN-08` HW derate points) + QAT `ap_fixed<16,6>` | [`nn_verify.json`](data/measured/20261214_kv260_e/nn_verify.json) · [`nn_eval_report.json`](sim/train/nn_eval_report.json) |
| **Live HDMI Frame Pacing & Power (`NFR-04`, `NFR-10`)** | `>= 25 fps` (`p99 <= 50 ms`), `< 10 W` SOM | **Mode C:** **`40.19 ms`** p99, `0` late, **`3.91 W`** · **Mode E:** **`40.21 ms`** p99, `0` late, **`3.82 W`** · **5-Engine Stress:** **`4.22 W`** (`3.26 W` idle) | **Live KV260 HDMI** (`1080p` / `720p@50 Hz`, Mali-400 64-slot VBO ring, `INA260` SOM) | [`modes_power_pacing.json`](data/measured/20261214_kv260_e/modes_power_pacing.json) · [`cl5_stress_summary.json`](data/measured/20261214_kv260_e/cl5_stress_summary.json) |

---

## Heterogeneous 5-Engine Architecture (`xck26-sfvc784-2LV-c`)

Every compute engine runs strictly in the timescale it was silicon-engineered for, synchronized to a single **64-bit PL hardware timebase (`142.857 MHz` / `7.000 ns` resolution, ~4,090-year rollover)** with **zero DDR contention** on the critical `20 kHz` motor control path:

```mermaid
flowchart LR
    subgraph PL["PL FPGA Fabric · Single clk_pl_0 @ 142.857 MHz (7.000 ns)"]
        direction TB
        TB["ode_timebase64 (0xA0010000 / 0x80000000)\n64-Bit Clock · 3×64-Bin BRAM Histograms\nDouble-Buffered PWM · 150 us Safety Watchdog"]
        HIL["ode_hil_plant (0xA0020000)\n1 MHz RK2 IPMSM · 7 ns 2-Level Inverter\n8×8 Sat LUT · 4-Node Thermal · OCP Latch"]
        NN["ode_nn_temp (0xA0030000)\n749 ns Fixed-Point MLP (16→24→16→2)\n4-Tau EWMA · NN-08 140→160 °C Derating"]
        FILT["ocean_drive_filters (0xA0000000)\nv1.0.0 4-Ch Video IP · NFR-11 DDR Load"]
        BRAM["16 KB True Dual-Port PL BRAM\n0xA0040000 (FPD) ↔ 0x80010000 (LPD)\nLock-Free SPSC IPC · Zero DDR Jitter"]
        HIL <-->|"7 ns PWM / 12b ADC / Enc"| TB
        NN -->|"T_mag / Derate Wire"| TB
        TB -->|"64-bit time64_out"| HIL
        TB -->|"64-bit time64_out"| NN
    end

    subgraph R5F["RPU Cortex-R5F_0 · Bare-Metal TCM (381.07 MHz · 0 B DDR)"]
        FOC["ode_r5f_foc.elf (17.3 KB ATCM / 13.6 KB BTCM)\n20 kHz FOC · MTPA + FW · HFI Lock-In + PLL\nSVPWM · Chirp/Multisine · 5.93–10.25 us"]
    end

    subgraph A53["APU Quad Cortex-A53 · Ubuntu 24.04 (1.333 GHz)"]
        SUP["ocean_drive --ode-e\n1 kHz Vehicle/ACC · 4096-pt Hann FFT\nWelch H1 Bode · Online float64 Check · INA260"]
    end

    subgraph GPU["GPU Arm Mali-400 MP2 · OpenGL ES 2.0"]
        DISP["DRM/KMS/GBM Compositor-Less Scanout\n3D Cutaway IPMSM/SiC Twin + 12 Instruments\n240 DPI LaTeX · Modes A–E · Native 1080p"]
    end

    TB ==>|"M_AXI_HPM0_LPD + GIC SPI 90 (20 kHz)"| FOC
    FOC <==>|"Direct LPD MMIO (0 DDR)"| BRAM
    BRAM <-->|"FPD UIO SPSC (>= 1 kHz)"| SUP
    HIL -.->|"128-bit S_AXI_HP2 CMA DMA"| SUP
    FILT -.->|"HP0/HP1 Stress DMA"| SUP
    SUP -->|"FPD UIO Config / Faults"| PL
    SUP ==>|"GLES2 / EGL (25 fps)"| DISP
```

| Interconnect | Payload | Mechanism | Cadence | Isolation Guarantee |
|---|---|---|---|---|
| **PL → R5F_0** | Coherent 12-bit phase ADCs, encoder, `V_dc`, `NN` `T_mag` & derate scale | `M_AXI_HPM0_LPD` (`0x80000000`) + `pl_ps_irq0[1]` (GIC SPI 90 / IRQ 122) | `20.000 kHz` | Direct LPD, zero Linux/DDR path |
| **R5F_0 → PL** | 3-phase SVPWM duties (`Q0.16`), gate enable, watchdog feed | Double-buffered commit effective next PWM period (`1.5·Ts` transport delay) | `20.000 kHz` | Hardware gate drop in 1 cycle (`7 ns`) on miss/OCP |
| **A53 ↔ R5F_0** | Torque/speed refs, live control params ↔ FOC states & ISR cycle telemetry | `16 KB` True Dual-Port PL BRAM (`ode_ipc_shm.h`, strict 32-bit SPSC) | `>= 1 kHz` | **Zero DDR4 traffic**, immune to 3D/DMA load |
| **PL → A53** | Full-rate 32 B `OdeTraceSample` oscilloscope bursts + 3×64-bin BRAM histograms | `128`-bit `S_AXI_HP2_FPD` → `/dev/od_cma` + `M_AXI_HPM0_FPD` UIO | Up to `1 MHz` burst | 100%-coverage hardware latency histograms (no sampling) |
| **A53 → Mali-400** | 3D Cutaway IPMSM/SiC Digital Twin (`[V]` road view) + 12 GLES2 plots + 8 LaTeX overlays | Compositor-less DRM/KMS/GBM + 64-slot VBO ring (`1080p` / `720p`) | `25–50 fps` | Isolated `LD_LIBRARY_PATH` `libMali` (`GEM-06`) |

---

## Scientific Verification & Benchmarks

### 1. Motor & Inverter Physics Fidelity (`VAL-01` – `VAL-04`)

![Ocean Drive E — Parameter Set P1 Physics Verification](docs/assets/ode_physics_validation.png)

- **Parameter Set `P1`** ([`p1_default.json`](sim/reference/configs/p1_default.json), SHA-256 `d9eef4364dc4`): 4-pole-pair IPMSM (`Rs = 10 mΩ`, `Ld = 0.2 mH`, `Lq = 0.5 mH`, `ψ_PM = 70 mVs`, `400 V` DC link, `400 A` OCP, `20 kHz` / `1 us` dead-time). Analytical peak torque at `360 A` MTPA is **`233.50 N·m`** (`46.5%` reluctance torque) with base corner speed **`3,596 rpm`** (`87.93 kW`).
- **Fixed-Point Parity (`VAL-01`):** Vitis HLS `ode_hil_plant` (`2`-stage Heun RK2 + 1024-entry quarter-wave BRAM sin/cos + 8×8 bilinear magnetic saturation) tracks the Python `float64` RK4 reference within **`0.092%`–`0.470%`** RMS across torque steps and `1k → 12k rpm` field-weakening ramps (`<= 1.0%` limit) with **`0.010 N·m`** drift over `1,000,000` steps.
- **Thermodynamic First Law (`VAL-02`) & Symmetry (`VAL-03`):** Cumulative DC-link power equals mechanical output + copper + Steinmetz iron + switching/conduction losses + stored magnetic/kinetic energy within **`0.00695%`** in fixed-point HLS (`3.76e-6%` in `float64`). Real `1 us` dead-time produces the predicted `6k ± 1` harmonic signature (`5th, 7th, 11th, 13th, 17th, 19th`), suppressed by **`48.96 dB`** in HLS (`30.35 dB` noisy 12-bit ADC / `138.36 dB` clean) when switching to an ideal inverter.

### 2. Hard Real-Time Determinism: Bare-Metal TCM vs. Fair Linux A53 (`VAL-06`, `VAL-11`, `CTL-10`, `NFR-12`)

![Ocean Drive E — Real-Time Determinism: PL & Cortex-R5F_0 TCM vs Linux A53](docs/assets/ode_determinism_r5f_vs_a53.png)

Every CPU comparison uses fully optimized `-O3 -mcpu=cortex-a53 -march=armv8-a+simd -ffast-math` with explicit ARMv8 NEON (`float32x4_t`), all 4 cores, and `SCHED_FIFO` ([`analysis/bench_fair_a53_neon.c`](analysis/bench_fair_a53_neon.c)):

- **Why We Report Throughput Honestly (`VAL-11`):** On batch-amortized ODE throughput, 4 Cortex-A53 cores running 16 SIMD-batched motor instances achieve **`18.6 ns/instance`** (`45.3 ns/inst` 1T NEON, `159.1 ns` 1T scalar) versus **`511 ns`** nominal (`686 ns` max) for one PL `ode_hil_plant` core at `142.857 MHz`. The FPGA fabric is **not** chosen for average FLOPS — it is chosen because a single closed-loop HIL plant has strict sequential causality ($x_{k+1} = f(x_k, u_k)$), demands **true `7.0 ns` PWM edge quantization** and **crystal-locked `1.000 us` pacing (`7×142 + 43×143 = 7,143` cycles = `20.000 kHz`)** with **zero OS jitter**, and enforces `7 ns` hardware OCP/watchdog safety interlocks.
- **Why Bare-Metal Cortex-R5F_0 TCM Beats Linux `SCHED_FIFO` (`CTL-10`):** On stock Ubuntu 24.04 (`kernel.sched_rt_runtime_us = 950000`), Linux's RT bandwidth throttler injects **`50.73 ms`** wakeup stalls (`4–5` misses per `100,000` cycles — **> 1,000×** past the `50 us` deadline). Disabling RT throttling (`sched_rt_runtime_us = -1`) eliminates misses over `100,000` cycles (`exec p50 = 2.32 us`, `max = 6.91 us`), yet still suffers **`30.25 us` wakeup spikes** (`32.57 us` combined) while monopolizing an entire A53 core via busy-polling. Bare-metal **Cortex-R5F_0** executing 100% inside ATCM/BTCM (`0 B` DDR, `381.07 MHz`) runs the identical C99 `foc_core.c` in **`5.93–10.25 us`** (`20.5%` load) with **`0`-cycle** hardware jitter and full DDR-interference immunity.

### 3. Quantized Virtual Magnet Temperature Neural Network (`VAL-07`, `NN-01` – `NN-08`)

![Ocean Drive E — Virtual Magnet Temperature Neural Network](docs/assets/ode_nn_thermal_eval.png)

- Rotor NdFeB magnet temperature cannot be wired to a sensor in production traction motors, yet its `-0.12 %/K` remanence coefficient degrades torque and risks irreversible demagnetization above `140–160 °C`.
- Trained strictly from measurable electrical/coolant signals + on-chip 4-timescale EWMA bank (`τ = 15, 90, 300, 600 s`) with **strict whole-profile separation (`18` Train / `5` Val / `5` Unseen Test profiles, `NN-04`)** using PyTorch/Brevitas QAT & `hls4ml` verification (`ap_fixed<16,6>`, `842` parameters).
- Achieves **`0.7645 K` MAE / `4.7381 K` max** across all `5,100` unseen test samples (`<= 2 K / <= 6 K` PASS), **`507 / 507` 0-LSB bit-exact parity directly on KV260 FPGA silicon** ([`nn_verify.json`](data/measured/20261214_kv260_e/nn_verify.json), `NN-06`), **`518 ns`** measured hardware inference latency (`74/74/74` cycles = `0`-cycle jitter; `749 ns` worst-case synthesis bound), and zero-divider hardware linear torque derating (`140 → 160 °C`: `100% → 20%`, `5/5` silicon checkpoints PASS, `NN-08`) wired directly into the Cortex-R5F_0 torque limiter.

### 4. Routed KV260 Silicon Footprint, Power Envelope & Frame Pacing (`NFR-04`, `NFR-06`, `NFR-07`, `NFR-10`)

![Ocean Drive E — KV260 Silicon Resources, Power Envelope & Frame Pacing](docs/assets/ode_resources_and_power.png)

- **More Than 80% FPGA Fabric Still Free (`NFR-07`):** The entire combined five-block PL overlay (`ode_hil_plant` + `ode_nn_temp` + `ode_timebase64` with 3×64-bin BRAM histograms + `16 KB` True Dual-Port `ode_ipc_bram` + legacy 4-channel `ocean_drive_filters` + 5 AXI SmartConnects) routes cleanly at **`142.857 MHz`** (`WNS = +0.087 ns`, `0 / 99,293` failing endpoints) in just **`19.11%` LUT (`22,386`)**, **`16.03%` DSP48E2 (`200`)**, **`12.85%` BRAM36 (`18.5`)**, and **`0` URAM** — leaving comfortable room for the optional M6 `kv260-dpu` INT8 CNN accelerator (`~23.5%` LUT / `~26.7%` DSP).
- **Sub-4 W Live SOM Power & Deterministic 25 fps Pacing:** Live KV260 `INA260` measurements stay at **`3.82–3.91 W`** across modes, with `Mode C` (`40.19 ms` p99) and `Mode E` (`40.21 ms` p99) holding **zero late VBlanks**.

---

## 14-Minute Live Physics Demo (7-Act Choreographed Script)

Controlled live via keyboard or standard presentation clicker (`PageUp` / `PageDown`, `R` = `< 1 s` act reset, `Space` = synchronous `VIS-16` freeze on exact 64-bit PL timestamp, `M` = `DEM-05` parameter menu, `U` / `F6` = live EN/DE switch, `V` = 3D Digital Twin / Road scene toggle). Full speaker notes with `[LIVE: ...]` placeholders live in **[`docs/ocean-drive-e/speaker-script.md`](docs/ocean-drive-e/speaker-script.md)**.

| Act | Duration | Mode & Key Graphs | Core Physics Message | Live Audience Intervention |
|---|---:|---|---|---|
| **0 · Prologue** | `1 min` | Mode A (3D IPMSM/SiC Twin + KPIs) → Mode E (`VIS-11`) | All 5 compute engines run live on one sub-5 W chip | Accelerate / brake live |
| **1 · Timescales** | `2 min` | Mode E: `VIS-20` Zoom (`10 s → 10 ns`) + `VIS-12` | 11 orders of magnitude execute concurrently | Continuous decade zoom (`[` / `]`) |
| **2 · Drive & Control** | `3 min` | Mode C: `VIS-01` – `VIS-04` (Scope, `id–iq`, FFT, Bode) | Field weakening is ellipse geometry; `6k±1` from symmetry; measured FRF hits `1.5·Ts` theory | Inject `+1..+3 Ts` extra delay until phase margin drops & current rings |
| **3 · Sensorless** | `2 min` | Mode D: `VIS-05` + `VIS-17` LaTeX Lock-In equations | A textbook Lock-In amplifier runs inside the 20 kHz motor controller (`0.23° el` RMS) | Disable physical encoder live (`enc_valid = 0`) |
| **4 · Virtual Sensor** | `2 min` | Mode B: `VIS-06` + Alpine pass climb | `749 ns` PL NN infers unmeasurable magnet temp; `NN-08` derating protects the rotor | Toggle `SIM-07` thermal time-lapse (`1x → 100x`, persistent banner) |
| **5 · Fault Fingerprints** | `2 min` | Mode C: `VIS-01`, `VIS-02`, `VIS-03` (phase & `dq` FFT) | Every hardware fault leaves a predictable spectral signature (DC+even, `1f_e` dq, `2f_e` dq) | Inject open IGBT, sensor offset, gain error, DC sag (`SIM-09`) |
| **6 · Honest Numbers** | `2 min` | Mode C/E: `VIS-10`, `VIS-09` (`float64` check), `VIS-11` | Determinism with proof: R5F TCM vs. Linux A53 under stress + `float64` cross-check | Toggle full DDR/3D/PL-filter stress (`NFR-11`) |

---

## What Was Hard (Silicon & Real-Time Engineering Notes)

- **Cortex-R5F_0 `remoteproc` on Ubuntu 24.04 Without Touching `/boot/firmware/image.fit`:** Stock Kria Ubuntu `6.8.0-1036-xilinx` ships `zynqmp_r5_remoteproc.ko` without an active RPU DT node. Binding `xlnx,zynqmp-r5-remoteproc` dynamically via configfs (`ode-r5f.dtbo` with PMU domains `7, 15, 16`) and linking a `0 B`-DDR `ET_EXEC` TCM ELF (`-fno-pie -no-pie`, explicit `PHDRS`) booted bare-metal VFPv3-D16 FOC cleanly — while revealing the real boot-firmware R5F clock is **`381.07 MHz`** (not the datasheet 533 MHz max) and that ARM64 `Device-nGnRnE` `/dev/mem` throws `SIGBUS` on unaligned SIMD `memcpy` reads ([`m0-bringup-report.md`](docs/ocean-drive-e/m0-bringup-report.md)).
- **Sub-Microsecond Fixed-Point IPMSM + Crystal-Locked `20.000 kHz` Pacing:** Fitting 2-stage Heun RK2 integration, exact `7 ns` dead-time interval scheduling, 8×8 bilinear saturation, 4-node RC thermal network, 12-bit LFSR ADC noise, First-Law energy tracker, and 128-bit Trace DMA into **`73` cycles nominal (`0.511 us`, `98` max)** at `205.5 MHz` Fmax — plus a non-blocking Bresenham pacer (`7×142 + 43×143 = 7,143` PL cycles = `50.001 us`) so `AP_AUTO_RESTART` locks to `20.000 kHz` within 20 ppm without drifting.
- **Zero-DDR-Contention IPC & Tear-Free 64-Bit Instrumentation:** Dual-port `16 KB` PL BRAM (`0xA0040000` FPD ↔ `0x80010000` LPD) completely decouples R5F↔A53 telemetry from DDR4 traffic. Per-port `TIME_HI` shadow latches guarantee tear-free 64-bit reads from both processors, while 3× 64-bin BRAM histograms (`II=1` write-forwarding) bin **100% of iterations** without sampling bias.
- **Mali-400 MP2 Isolation & Board Quirks (`GEM-06`):** Global `libegl-mali-xlnx` breaks GNOME (`mutter` 46), so `libMali` stays strictly isolated under `LD_LIBRARY_PATH`; `ocean-drive-e.service` conflicts cleanly with `gdm3` for DRM-master scanout and automatically rebinds `dwc3-xilinx` (`ff9d0000.usb`) if a warm boot drops the carrier USB5744 hub ([`docs/lessons-learned.md`](docs/lessons-learned.md)).

---

## Quickstart

### 1. Zero-Board Host Verification & SIL Suite (Windows / Linux / Docker)

```bash
git clone https://github.com/nlahoua/ev-powertrain-hil-kv260.git
cd ev-powertrain-hil-kv260

# Physics float64 reference, golden vectors & telemetry regression (21 tests)
python3 sim/reference/verify_p1.py
python3 -m unittest discover -s tests/python -v

# Production C99 20 kHz FOC + HFI sensorless + MTPA/FW tests (10 groups, -Werror)
gcc -O2 -std=c99 -Wall -Wextra -Werror -Ifirmware/r5f -Ifirmware/r5f/sil \
    tests/c/test_foc_core.c firmware/r5f/foc_core.c firmware/r5f/sil/sil_plant.c -lm -o /tmp/test_foc_core
/tmp/test_foc_core

# Dashboard DSP (4096-pt Hann FFT, Welch H1 Bode, float64 check, 1 kHz ACC, i18n: 41 tests)
gcc -O2 -std=c99 -Wall -Wextra -Werror -D_POSIX_C_SOURCE=200809L -DDASH_NO_GLES=1 \
    -Iengine/dash -Ihardware/common \
    engine/dash/test_dash_dsp.c engine/dash/dash_dsp.c engine/dash/dash_vehicle.c \
    engine/dash/dash_i18n.c engine/dash/dash_png.c engine/dash/dash_state.c -lm -o /tmp/test_dash_dsp
(cd engine/dash && /tmp/test_dash_dsp)

# Regenerate all CTO publication charts from committed data + verify links & hygiene
python3 analysis/evaluate_ode.py
python3 tools/check_links.py
bash tools/check_brand_and_secrets.sh --scope ci

# v1.0.0 Mesa golden-frame & HLS C++17 SHA-256 regression (Docker)
bash tools/check_regression.sh
```

### 2. Full Hardware Deployment, Live 5-Engine Verification & 1h/2h Soak on KV260

```bash
# On AMD Kria KV260 (Ubuntu 24.04, kernel 6.8.0-1036-xilinx):
# 1. Load combined PL overlay (ocean-drive-e.bit.bin), start Cortex-R5F_0 TCM FOC,
#    verify all 5 UIO apertures, 507/507 PL NN vectors, closed-loop idle+stress & CTL-12/SIM-13 safety:
bash hardware/package/deploy_and_measure_ode.sh

# 2. Run live interactive 7-Act showcase (HDMI DRM/KMS, English default, live EN/DE toggle 'U'/'F6'):
LD_LIBRARY_PATH="$HOME/mali-test/lib" ./engine/ocean_drive \
    --ode-e --act 0 --refresh 50 --vsync 2

# 3. Full reproducible 1-hour determinism (72M FOC / 3.6B HIL) & 2-hour endurance soaks (NFR-01/02/08/11):
bash analysis/run_soak_campaign.sh --mode full
bash analysis/run_soak_campaign.sh --mode endurance-2h
```

*(For offline systemd auto-boot `<= 120 s` without network, install [`os/systemd/ocean-drive-e.service`](os/systemd/ocean-drive-e.service) and [`os/scripts/start_ocean_drive_e.sh`](os/scripts/start_ocean_drive_e.sh).)*

---

## Honest Scope & Hardware Verification Status

- **Verified Live on 5-Engine KV260 Silicon (`2026-12-14`):** Combined 5-IP Vivado overlay (`ocean-drive-e.bit.bin`, `142.854 MHz` measured PL clock, all 5 UIO apertures + Dual-Port BRAM IPC live in [`probe.json`](data/measured/20261214_kv260_e/probe.json)); **`507 / 507` 0-LSB bit-exact** PL `ode_nn_temp` silicon verification in **`518 ns`** (`74/74/74` cycles, `0`-cycle jitter) + `5/5` hardware derating checkpoints ([`nn_verify.json`](data/measured/20261214_kv260_e/nn_verify.json)); **`10,009,703` closed-loop PL HIL steps** (`0.441–0.448 us`, **`0` misses**) and **`200,195` closed-loop `20 kHz` Cortex-R5F_0 TCM FOC ISRs** (`0.385 us` IRQ latency, `6.71–9.85 us` p50, `17.08 us` max, **`0` misses**) across idle and **`1,938.05 MB/s` DDR4 stress** ([`cl5_summary.json`](data/measured/20261214_kv260_e/cl5_summary.json), [`cl5_stress_summary.json`](data/measured/20261214_kv260_e/cl5_stress_summary.json)); Fair Cortex-A53 `-O3` NEON + 4-core + `SCHED_FIFO` (`n = 100,000` each); Live Mali-400 MP2 `1920×1080` 3D Cutaway IPMSM/SiC Digital Twin + frosted dark-glass UI (`6/6` 1080p captures) and `INA260` SOM power (**`3.26 W` idle / `3.82–3.91 W` GUI / `4.22 W` full DDR+CPU+PL+R5F stress**).
- **Verified in Vitis HLS `2026.2` / Vivado `xsim` / Python & C99 SIL:** Full `VAL-01`–`VAL-05`, `VAL-07`–`VAL-09`, `VAL-11`, `ode_timebase64` + `ode_hist_bram` RTL (`0` warnings/errors), `ode_hil_plant` (`0.092–0.470%` RMS vs. `float64`, `0.00695%` First-Law energy balance, `48.96 dB` `6k±1` harmonic suppression).
- **Long-Duration Endurance Harnesses Ready (`GEM-05`):** Running [`analysis/run_soak_campaign.sh`](analysis/run_soak_campaign.sh) (`--mode full` and `--mode endurance-2h`) executes the full 1-hour (`72M` FOC / `3.6B` HIL) determinism soak, 2-hour (`NFR-08`) `VmRSS` leak-free endurance soak, and `3×14 min` unattended demo dry runs (`VAL-10`).
- **Explicit Non-Goals:** External power electronics or real motor hardware; ISO 26262 / series-production safety certification; AMD Vitis AI; cloud/network dependency during demo operation; modifications to the preserved `v1.0.0` release tag and artifacts (`GEM-08`).

---

## Documentation, Repository Map & License

- **Ocean Drive E Technical Docs:** [`docs/ocean-drive-e/architecture.md`](docs/ocean-drive-e/architecture.md) · [`docs/ocean-drive-e/acceptance.md`](docs/ocean-drive-e/acceptance.md) · [`docs/ocean-drive-e/controller-derivation.md`](docs/ocean-drive-e/controller-derivation.md) · [`docs/ocean-drive-e/m0-bringup-report.md`](docs/ocean-drive-e/m0-bringup-report.md) · [`docs/ocean-drive-e/speaker-script.md`](docs/ocean-drive-e/speaker-script.md) · [`docs/ocean-drive-e/open-questions.md`](docs/ocean-drive-e/open-questions.md)
- **Subsystem READMEs:** [`hardware/hls/hil/README.md`](hardware/hls/hil/README.md) · [`hardware/hls/nn/README.md`](hardware/hls/nn/README.md) · [`sim/train/README.md`](sim/train/README.md) · [`hardware/README.md`](hardware/README.md) · [`docs/lessons-learned.md`](docs/lessons-learned.md) · [`docs/evaluation.md`](docs/evaluation.md)
- **Baseline Heritage (`v1.0.0`):** Built cleanly on top of [`ocean-drive-kv260`](https://github.com/nlahoua/ocean-drive-kv260) (`v1.0.0` tag and all original engine/filter artifacts preserved intact; omitting `--ode-e` runs the untouched `v1.0.0` driving demo).
- **License:** Dual-licensed under [**MIT**](LICENSE) (engine, dashboard, R5F firmware, HLS C++, Verilog RTL, Python reference/training/analysis, scripts, documentation) and [**`GPL-2.0-only`**](hardware/driver/od_cma.c) (`od_cma.ko`, `GPL-2.0 WITH Linux-syscall-note` in [`od_cma.h`](hardware/driver/od_cma.h)). Proprietary `libMali` libraries are never redistributed in Git.
