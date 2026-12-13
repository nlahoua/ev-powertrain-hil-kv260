# Hardware & Embedded Architecture — Ocean Drive KV260

> **Platform:** AMD Kria KV260 Vision AI Starter Kit (`K26` SOM, `xck26-sfvc784-2LV-c`)
> **Target OS:** Ubuntu 24.04 LTS for Kria (`noble`, kernel `6.8.0-1036-xilinx`)
> **Tooling:** Vitis HLS & Vivado `2026.2` · GCC `13.3` · Arm Mali-400 MP2 (`libMali r9p0-01rel0`)

---

## 1. Bench Hardware Setup

- **Compute Board:** AMD Kria KV260 Vision AI Starter Kit (`revB` carrier card + K26 SOM + factory active heatsink/fan, per [AMD UG1089](https://docs.amd.com/r/en-US/ug1089-kv260-starter-kit)).
- **Display Output:** HDMI 1.4 cable from the carrier HDMI connector (`zynqmp-dpsub` PS DisplayPort routed through the onboard DP-to-HDMI bridge) to a 720p/1080p monitor (`1280x720 @ 50 Hz` or `60 Hz` via DRM/KMS).
- **Network & Peripherals:** Direct RJ45 Ethernet (`eth0`) for SSH/deployment, USB keyboard on the onboard Microchip USB5744 hub, and a 12 V / 3 A barrel PSU (`J12`). See [`hardware/bom.csv`](../hardware/bom.csv) for the full parts list; Vivado ML Standard Edition `2026.2` supports `xck26` at `0.00 EUR` ([AMD UG973](https://docs.amd.com/r/en-US/ug973-vivado-release-notes-install-license)).

---

## 2. K26 SOM Specifications vs. Implemented PL Design

Hardware capabilities follow [AMD DS987 (*Kria K26 SOM Data Sheet*)](https://docs.amd.com/r/en-US/ds987-k26-som) and [AMD UG1089](https://docs.amd.com/r/en-US/ug1089-kv260-starter-kit); routed utilization and timing come from [`vivado_utilization.rpt`](assets/reports/vivado_utilization.rpt) and [`vivado_timing_summary.rpt`](assets/reports/vivado_timing_summary.rpt).

| Subsystem / Resource | K26 SOM / KV260 Specification (DS987 / UG1089) | Implemented Usage & Evidence |
|---|---|---|
| **MPSoC Device** | Custom Zynq UltraScale+ `xck26-sfvc784-2LV-c` (DS987) | `xck26-sfvc784-2LV-c`, Speed `-2LV`, Commercial grade ([`vivado_utilization.rpt`](assets/reports/vivado_utilization.rpt)) |
| **PS APU / RPU** | Quad-core Arm Cortex-A53 (`<= 1,333 MHz`); dual Cortex-R5F (DS987) | C99 DRM/KMS/GLES2 engine, Pure-Pursuit, HUD on Cortex-A53 (`engine/`); R5F unused |
| **PS GPU** | Arm Mali-400 MP2 (DS987) | GLES 2.0 3D renderer (`4x MSAA`, HDR bloom, light shafts, PiP composite) |
| **System Memory** | `4 GB` 64-bit DDR4 @ `2400 Mb/s`, non-ECC (DS987) | Coherent PS/PL DMA via [`od_cma.c`](../hardware/driver/od_cma.c) over `S_AXI_HP0_FPD` / `HP1` |
| **Storage** | `512 Mb` QSPI + `16 GB` eMMC (SOM); microSD carrier slot (UG1089) | QSPI boot firmware + Ubuntu 24.04 rootfs on microSD ([`os/flash.md`](../os/flash.md)) |
| **CLB LUTs** | `117,120` available ([`vivado_utilization.rpt`](assets/reports/vivado_utilization.rpt)) | **`8,119` (`6.93%`)** — `5,943` Logic + `2,176` LUTRAM |
| **CLB Flip-Flops** | `234,240` available ([`vivado_utilization.rpt`](assets/reports/vivado_utilization.rpt)) | **`8,385` (`3.58%`)**, `0` latches |
| **BRAM / URAM / DSP** | `144` BRAM36, `64` URAM, `1,248` DSP48E2 ([`vivado_utilization.rpt`](assets/reports/vivado_utilization.rpt)) | **`6.5` BRAM (`4.51%`)**, **`0` URAM (`0.00%`)**, **`48` DSP (`3.85%`)** |
| **PL Bonded IOBs** | `189` user I/O pins ([`vivado_utilization.rpt`](assets/reports/vivado_utilization.rpt)) | **`0` (`0.00%`)** — pure memory-to-memory AXI4 co-processor |
| **Routed PL Clock** | PS `pl_clk0` (`BUFG_PS`, [`vivado_timing_summary.rpt`](assets/reports/vivado_timing_summary.rpt)) | **`142.857 MHz`** (`7.000 ns`), **`WNS = +1.294 ns`**, `TNS = 0.000 ns` (`0 / 41,693` failing) |

> **Clocking Note:** [`build_overlay.tcl`](../hardware/vivado/build_overlay.tcl) requests `150 MHz` (`6.667 ns` in [`ocean_drive_filters_csynth.rpt`](assets/reports/ocean_drive_filters_csynth.rpt)), and the ZynqMP PS PLL divider settles on **`142.857 MHz`** (`7.000 ns`) in routed timing analysis. Host path/machine strings inside `docs/assets/reports/` headers were anonymized cleanly without modifying report metrics.

---

## 3. PS Display Output & Heterogeneous Dataflow

Display scanout is handled entirely by the Processing System (`zynqmp-dpsub` over PS-GTR lanes through the KV260 carrier's DP-to-HDMI bridge, per AMD UG1089), exposed via Linux DRM/KMS (`/dev/dri/card0`) using zero PL I/O pins.

```mermaid
flowchart LR
    subgraph PS["Processing System (Cortex-A53 Linux 6.8.0-1036-xilinx + Mali-400 MP2)"]
        App["Ocean Drive C99 Engine (DRM/KMS + GBM + GLES 2.0)"]
        UIO["generic-uio (/dev/uio*)"]
        CMA["od_cma.ko (/dev/od_cma)"]
        DP["PS DisplayPort (/dev/dri/card0 -> DP-to-HDMI Bridge)"]
    end

    subgraph PL["Programmable Logic (xck26 @ 142.857 MHz clk_pl_0)"]
        Ctrl["s_axi_control @ 0xA0000000"]
        RD["stage_read_downscale (128-bit HP0)"]
        BC["stage_broadcast (II=1)"]
        F["4 Filters: Sobel / Thermal / Conv3x3 / NightVision"]
        WR["stage_tile_writer (128-bit HP1)"]
        TMR["free_cycle_counter.v -> CYCLE_COUNT"]
    end

    App --> UIO --> Ctrl
    App --> CMA --> RD --> BC --> F --> WR --> CMA
    TMR --> Ctrl
    Ctrl -->|"GIC SPI 89"| UIO
    App -->|"gbm_surface + drmModePageFlip"| DP
```

**Why KV260 over CPU-only SBCs or Small FPGA Boards:** Pairing an OpenGL ES 2.0 GPU (Arm Mali-400 MP2), 64-bit DDR4, and Zynq UltraScale+ PL enables concurrent 3D rendering and 128-bit AXI4 pixel filtering on a single SoC; boards without PL lack custom DMA datapaths, while Mali-less FPGAs (e.g., Zynq-7000) cannot hardware-rasterize the scene.

**Why Explicit Non-Choices (`DPU`, `PYNQ`, `MIPI`):** Avoiding a Vitis AI DPU keeps `> 93%` LUTs and `> 95%` BRAM/DSP free for deterministic pixel DSP; bypassing Python/PYNQ eliminates GC jitter inside the DRM page-flip loop; rendering scenes natively on Mali-400 guarantees reproducible inputs across all three moods. *(Historical 2,400-frame offline capture power reference: [`perf_kv260_fixed_timestep.csv`](../data/measured/legacy_fixed_timestep_capture/perf_kv260_fixed_timestep.csv); see [`docs/evaluation.md`](evaluation.md) for the live measurement protocol.)*
