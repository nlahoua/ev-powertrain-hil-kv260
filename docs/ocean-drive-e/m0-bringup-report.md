<!-- SPDX-License-Identifier: MIT -->
# Ocean Drive E — M0 Hardware Bring-Up Report (`ARC-03`, Risk #1)

Date: `2026-12-14` · Board: **AMD Kria KV260** (`xck26-sfvc784-2LV-c`) · OS: Ubuntu 24.04 (`6.8.0-1036-xilinx`)

## Objective

De-risk the highest-priority architectural risk in Milestone M0: booting bare-metal **Arm Cortex-R5F_0** firmware directly from Linux `remoteproc` into **Tightly Coupled Memory (ATCM + BTCM)** on stock Canonical Ubuntu 24.04 for Kria without modifying `/boot/firmware/image.fit`.

## Method

1. Compiled [`r5f_heartbeat.c`](../../firmware/r5f/bringup/r5f_heartbeat.c) + [`startup.S`](../../firmware/r5f/bringup/startup.S) with Vitis `2026.2` `arm-xilinx-eabi-gcc` (`-mcpu=cortex-r5 -mfpu=vfpv3-d16 -mfloat-abi=hard -fno-pie -no-pie -O2`) using [`r5f_tcm.ld`](../../firmware/r5f/bringup/r5f_tcm.ld).
   - Output ELF (`ET_EXEC`, entry `0x0`): `656 B` `.vectors+.text` in ATCM (`0x00000000`), `6,208 B` `.bss+.stack` in BTCM (`0x00020000`), `0` DDR segments required.
2. Applied [`ode-r5f.dtsi`](../../firmware/r5f/bringup/ode-r5f.dtsi) dynamically via Linux `configfs` (`/sys/kernel/config/device-tree/overlays/ode_r5f_m0`) using verified ZynqMP power-domain IDs (`PD_RPU_0=7`, `PD_R5_0_ATCM=15`, `PD_R5_0_BTCM=16`) and loaded `zynqmp_r5_remoteproc.ko`.
3. Started `ode_r5f_heartbeat.elf` on `/sys/class/remoteproc/remoteproc0`, sampled the BTCM status mailbox at physical `0xFFE2F000` twice `500 ms` apart using strict 32-bit aligned reads, and verified clean `stop`.

## Verified Silicon Results

| Check | Measured Result | Status |
|---|---|---|
| Kernel driver `zynqmp_r5_remoteproc` | Present in `6.8.0-1036-xilinx`, binds to `xlnx,zynqmp-r5-remoteproc` via dynamic DT overlay | **PASS** |
| ELF load & start (`remoteproc0`) | `Booting fw image ode_r5f_heartbeat.elf, size 9608` → `remote processor rf5ss@ff9a0000:r5f@0 is now up` | **PASS** |
| Live BTCM mailbox (`0xFFE2F000`) | `magic = 0x0DE05235`, `flags = 0x1` (VFPv3-D16 active), `d_heartbeat = 381` in `0.5 s` | **PASS** |
| FP32 Clarke/Park/PI micro-kernel cycles | `cyc_min = 60`, `cyc_last = 60`, `cyc_max = 60` across `39,591` iterations (**0-cycle jitter**) | **PASS** |
| Measured R5F core clock (PMU `CCNT`) | `~381.07 MHz` (`190,537,338` cycles / `0.5 s`; `60` cycles ≈ `157 ns`) | **MEASURED** |
| Clean stop (`offline`) | `echo stop > state` transitions cleanly to `offline` | **PASS** |

## Engineering Notes

- **ARM64 Alignment on Device Memory:** Reading `/dev/mem` mapped `O_SYNC` (`Device-nGnRnE`) with unaligned `memcpy`/SIMD triggers `SIGBUS` on AArch64; strict 32-bit aligned `volatile uint32_t` loads (and our PL dual-port BRAM UIO window in M1/M2) avoid this cleanly.
- **No Boot-Image Edits Required:** Keeping the R5F FOC ELF 100% TCM-resident eliminates any need for boot-time `reserved-memory` carving in `/boot/firmware/image.fit`.
- **Plan B Not Needed:** Real Cortex-R5F_0 TCM execution (`ARC-01`, `ARC-03`) is confirmed viable on stock Ubuntu 24.04.
