<!-- SPDX-License-Identifier: MIT -->
# Ocean Drive E — Heterogeneous Five-Engine System Architecture (`ARC-01`..`ARC-07`)

**Ocean Drive E** runs a complete real-time Hardware-in-the-Loop (HIL) electric-drive testbench on a single **AMD Kria KV260** (`xck26-sfvc784-2LV-c`) using all five heterogeneous compute engines simultaneously, each operating at its native timescale across eleven orders of magnitude (`7 ns` to `10 s+`).

---

## 1. Compute Partitioning (`ARC-01`)

```mermaid
flowchart LR
    subgraph PL["Programmable Logic @ 142.857 MHz (7.000 ns)"]
        TB["ode_timebase64 (64-bit Atomic Clock + 3x BRAM Histograms + Watchdog)"]
        HIL["ode_hil_plant (<=1 us IPMSM + 2-Level Inverter + 7ns PWM + Sensors + Thermal + OCP)"]
        NN["ode_nn_temp (Fixed-Point Magnet Temp NN, <=1 us)"]
        FILT["ocean_drive_filters (4-Ch Video Filter / NFR-11 DDR Stress)"]
        IPC["16 KB Dual-Port BRAM IPC (Zero-DDR-Jitter SPSC Rings)"]
    end

    subgraph R5F["Arm Cortex-R5F_0 @ ~381 MHz (100% ATCM/BTCM)"]
        FOC["20 kHz FOC ISR (MTPA + Field Weakening + HFI Lock-in PLL + Chirp)"]
    end

    subgraph A53["Quad Arm Cortex-A53 @ 1.333 GHz (Ubuntu 24.04)"]
        VEH["1 kHz Vehicle Dynamics + ACC PID + Radar"]
        DSP["FFT (4096-pt Hann) + H1 Bode Estimator + float64 Validator"]
        LOG["INA260 / AMS / BRAM Histogram Telemetry Logger"]
    end

    subgraph GPU["Arm Mali-400 MP2 (GLES 2.0, DRM/KMS/GBM)"]
        R3D["3D Driving Scene (25 fps)"]
        DASH["engine/dash/ Scientific Instrumentation UI (Modes A-E)"]
    end

    HIL -->|"M_AXI_HPM0_LPD + pl_ps_irq0[1] (20 kHz PWM Midpoint)"| FOC
    FOC -->|"Double-Buffered PWM Duties + ISR Cycle Hist"| HIL
    A53 <-->|"16 KB Dual-Port BRAM SPSC (>=1 kHz, 0 DDR Contention)"| FOC
    HIL -->|"S_AXI_HP0/HP1 AXI-DMA Bursts -> /dev/od_cma"| A53
    A53 -->|"M_AXI_HPM0_FPD UIO (1 kHz Load, Faults, Params)"| HIL
    A53 -->|"GLES2 25 fps"| GPU
    TB -.->|"64-bit 7 ns Global Timestamp"| HIL
    TB -.->|"64-bit Atomic Shadow Read"| FOC
    TB -.->|"64-bit Atomic Shadow Read"| A53
```

---

## 2. Single PL Clock Domain & Global 64-Bit Timebase (`ARC-02`, `ARC-05`)

- **Clock:** Single `clk_pl_0` domain routed at **`142.857 MHz`** (`7.000 ns` period; `ODE_PL_CLK_HZ = 142857143ULL`).
- **64-Bit Atomic Timebase (`hardware/rtl/ode_timebase64.v`):** Rolls over after `~4,090 years` (solving the ~30 s wraparound of the 32-bit `free_cycle_counter.v`). Dual independent AXI-Lite slave ports (`M_AXI_HPM0_FPD` for A53, `M_AXI_HPM0_LPD` for R5F) latch `TIME_HI` into per-master shadow registers on every `TIME_LO` read for lock-free, tear-free 64-bit reads.
- **Hardware 100%-Coverage Latency Histograms (`hardware/rtl/ode_hist_bram.v`):** Every single HIL step (`<=1 us`), FOC ISR start latency, and FOC ISR execution time is binned directly in PL BRAM with zero sampling loss (`NFR-01`, `NFR-02`, `CTL-11`, `VAL-06`).

---

## 3. Memory & Address Map

| Master | Base Address | Size | Target IP / Memory | Role |
|---|---:|---:|---|---|
| A53 (`M_AXI_HPM0_FPD`) | `0xA000_0000` | 64 KB | `ocean_drive_filters` (UIO) | Existing 4-ch video filter & `NFR-11` DDR load |
| A53 (`M_AXI_HPM0_FPD`) | `0xA001_0000` | 64 KB | `ode_timebase64` (UIO) | Atomic 64-bit timebase, BRAM histograms, watchdog |
| A53 (`M_AXI_HPM0_FPD`) | `0xA002_0000` | 64 KB | `ode_hil_plant` (UIO) | HIL plant params, faults, OCP clear, true telemetry, DMA ctrl |
| A53 (`M_AXI_HPM0_FPD`) | `0xA003_0000` | 64 KB | `ode_nn_temp` (UIO) | Virtual magnet/winding temp NN, cycle latency, derating |
| A53 (`M_AXI_HPM0_FPD`) | `0xA004_0000` | 16 KB | `ode_ipc_bram` (UIO) | Dual-port BRAM lock-free SPSC ring buffers (`A53 <-> R5F`) |
| R5F (`M_AXI_HPM0_LPD`) | `0x8000_0000` | 64 KB | `ode_r5f_ctrl` | Direct low-latency timebase, ADC/encoder regs, double-buffered PWM, hist write |
| R5F (`M_AXI_HPM0_LPD`) | `0x8001_0000` | 16 KB | `ode_ipc_bram` | Direct R5F port to dual-port BRAM IPC ring buffers |
| R5F TCM | `0x0000_0000` / `0x0002_0000` | 64 KB + 64 KB | ATCM / BTCM (`0xFFE0_0000` / `0xFFE2_0000` on A53) | 100% TCM-resident FOC code, ISR vectors, data & stack (`ARC-03`) |
| PL DMA (`S_AXI_HP0/HP1`) | `/dev/od_cma` | Coherent DDR | `od_cma.ko` (32-bit coherent CMA) | High-rate oscilloscope trace bursts (`VIS-01`, `VIS-03`, `VIS-09`) |

---

## 4. Interrupt Routing

| PL IRQ Pin | GIC SPI | Target | Trigger |
|---|---:|---|---|
| `pl_ps_irq0[0]` | SPI 89 | A53 (`uio`) | `ocean_drive_filters` frame completion (unchanged) |
| `pl_ps_irq0[1]` | SPI 90 | **R5F_0 GIC** | `ode_hil_plant` 20 kHz PWM midpoint ADC-ready (`CTL-02`) |
| `pl_ps_irq0[2]` | SPI 91 | A53 (`uio`) | `ode_hil_plant` DMA trace burst ready / hardware fault alert |

---

## 5. Configuration & SIL Parity (`ARC-06`, `ARC-07`)

- All motor, inverter, sensor, thermal, battery, vehicle, controller, and act scenario parameters live in versioned JSON under [`sim/reference/configs/p1_default.json`](../../sim/reference/configs/p1_default.json). Every run computes and logs the canonical SHA-256 digest (`ARC-06`, `NFR-14`).
- The exact same C99 FOC implementation ([`firmware/r5f/foc_core.c`](../../firmware/r5f/foc_core.c)) compiles for:
  1. **Cortex-R5F_0 bare-metal TCM** (`arm-xilinx-eabi-gcc -mcpu=cortex-r5 -mfpu=vfpv3-d16 -mfloat-abi=hard -O3`),
  2. **Host/KV260 SIL harness** (`firmware/r5f/sil/`, `ARC-07`), and
  3. **Isolated Cortex-A53 Linux comparison mode** (`CTL-10`, `-O3 -mcpu=cortex-a53`, `SCHED_FIFO`, `isolcpus`).
