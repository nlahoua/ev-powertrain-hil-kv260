<!-- SPDX-License-Identifier: MIT -->
# Cortex-A53 Control Supervisor, UIO/IPC Bridge & Real-Time Dashboard (`engine/dash`)

> **Target Runtime:** AMD Kria KV260 — Ubuntu 24.04 (`6.8.0-1036-xilinx`), Cortex-A53 Linux  
> **Hardware ABI:** [`../../hardware/common/ode_regs.h`](../../hardware/common/ode_regs.h), [`../../hardware/common/ode_ipc_shm.h`](../../hardware/common/ode_ipc_shm.h)

---

## Module Boundary & Responsibilities

This module implements the non-real-time Cortex-A53 Linux supervisory stack and interactive engineering dashboard for Ocean Drive E, strictly separated from the hard-real-time 20 kHz Cortex-R5F FOC loop (`M_AXI_HPM0_LPD`):

1. **UIO & CMA Hardware Bridge (`ARC-02`, `ARC-05`):** Maps the four Ocean Drive E FPD apertures via `generic-uio` (`"ode_timebase"` @ `0xA0010000`, `"ode_hil_plant"` @ `0xA0020000`, `"ode_nn_temp"` @ `0xA0030000`, `"ode_ipc_bram"` @ `0xA0040000`) plus CMA DDR trace buffers (`/dev/od_cma`), while leaving the existing `"ocean_drive_filters"` (`0xA0000000`) overlay fully intact.
2. **Lock-Free SPSC IPC with Cortex-R5F (`ARC-06`):** Publishes `config_sha256` and `OdeA53ToR5fCmd` commands (torque/speed setpoints, mode transitions, live PI/bandwidth tuning, decoupling, dead-time compensation, sensorless switching, and chirp sweeps) into the 32-slot command ring and drains `OdeR5fToA53Sample` telemetry (`>= 1 kHz`) from the 128-slot ring using trap-free 32-bit aligned MMIO transfers.
3. **Real-Time Telemetry, Trace & Latency Audit (`NFR-01`, `NFR-02`, `CTL-11`, `VAL-06`):** Reads all three hardware 64-bin BRAM latency histograms (`hist_hil_step`, `hist_isr_lat`, `hist_isr_exec`), watchdog/OCP/deadline status, and 32-byte `OdeTraceSample` DMA bursts, reconstructing empirical percentiles (p50/p99/p99.9/max) and exporting reproducible experiment logs.
4. **HIL Fault Injection & Thermal NN Visualization (`CTL-12`):** Drives live load-torque profiles, `ODE_FAULT_*` injection scenarios, hardware OCP reset, and side-by-side comparison of true HIL magnet/winding temperatures versus `ode_nn_temp` estimates and thermal derating curves.

---

## Requirement Traceability & Status

- **Requirements:** `ARC-02`, `ARC-05`, `ARC-06`, `CTL-11`, `CTL-12`, `NFR-01`, `NFR-02`, `VAL-06`, `GEM-02`, `GEM-04`, `GEM-07`, `GEM-10`.
- **Verification Status:** Directory scaffolded and hardware/IPC ABIs frozen; A53 supervisor daemon, UIO/IPC library, and dashboard frontend are **pending implementation**.
