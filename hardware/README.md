# Ocean Drive KV260 Programmable Logic Overlay (`ocean_drive_filters`)

Hardware Memory-to-Memory (M2M) 4-channel video-accelerator overlay for the **AMD Kria KV260** (`xck26-sfvc784-2LV-c`) running **Ubuntu 24.04 (`6.8.0-1036-xilinx`)**, paired with the compositor-less Linux DRM/KMS + OpenGL ES 2.0 driving engine (`engine/`).

While the **Arm Mali-400 MP2** renders the 3D scene and drives HDMI via PS DisplayPort (`zynqmp-display`), Programmable Logic (PL) computes **four parallel video filters** (`320x180` each -> `640x360` 2x2 atlas or `1280x180` 1x4 strip) over coherent DDR.

---

## 1. Architecture & Verified Synthesis / Timing (`2026.2`)

- **PS-Managed Peripherals:** DisplayPort (`zynqmp-dpsub`), Mali-400, Ethernet, and USB stay under Linux control (`0 / 189` Bonded PL IOBs).
- **Interfaces:** `axi_smc_ctrl` -> `0xA0000000` (`generic-uio`), 128-bit `S_AXI_HP0_FPD` read / `S_AXI_HP1_FPD` write, `free_cycle_counter.v` -> `CYCLE_COUNT` (`0x80`), and GIC SPI 89 (`pl_ps_irq0[0]`).
- **Routed Closure ([`vivado_timing_summary.rpt`](../docs/assets/reports/vivado_timing_summary.rpt)):** **`142.857 MHz`** (`7.000 ns`), **`WNS = +1.294 ns`**, `TNS = 0.000 ns` (`0 / 41,693` failing endpoints), `WPWS = 2.000 ns`.
- **Routed Utilization ([`vivado_utilization.rpt`](../docs/assets/reports/vivado_utilization.rpt)):** **`8,119` LUTs (`6.93%`)**, **`8,385` FFs (`3.58%`)**, **`6.5` BRAM36 (`4.51%`)**, **`48` DSP48E2 (`3.85%`)**, `0` URAM, `0` IOBs.

---

## 2. Subdirectories & Register Map (`common/fpga_filter_regs.h`)

| Directory | Purpose | Documentation |
|---|---|---|
| `hls/` | Vitis HLS `2026.2` 4-channel DATAFLOW IP & C-sim testbench | [`hls/README.md`](hls/README.md) |
| `cpu_reference/` | Pure-C99 bit-exact reference model (`1T` / `4T` POSIX threads) | — |
| `rtl/` | Verilog free-running 32-bit PL hardware cycle counter | [`rtl/README.md`](rtl/README.md) |
| `vivado/` | Vivado `2026.2` batch Tcl block design, XDC & bitstream flow | [`vivado/README.md`](vivado/README.md) |
| `common/` | Single-source AXI-Lite register ABI (`fpga_filter_regs.h`) | — |
| `driver/` | Out-of-tree Linux CMA DMA module (`od_cma.ko`, `GPL-2.0-only`) | [`driver/README.md`](driver/README.md) |
| `package/` | Bootgen `.bit.bin`, `.dtsi` -> `.dtbo`, `shell.json`, `xmutil` installer | [`package/README.md`](package/README.md) |
| `selftest/` | Standalone C99 UIO + `/dev/od_cma` verification utility | [`selftest/README.md`](selftest/README.md) |

AXI-Lite aperture `0xA0000000`: `0x00` `AP_CTRL`, `0x04..0x0C` IRQ, `0x10..0x20` 64-bit `SRC/DST_ADDR`, `0x28..0x40` dimensions/strides, `0x48` `MODE` (`DOWNSCALE_4X`, `BGRA_SWAP`, `STRIP_1X4`, `FLIP_Y`), `0x50` `SOBEL_CFG`, `0x58..0x70` `CONV_CFG/K0..K2`, `0x78` `NV_CFG`, `0x80..0x84` `CYCLE_COUNT`.

---

## 3. Host FPGA Build & KV260 Target Bring-Up

`xck26` requires only the free **Vivado / Vitis ML Standard Edition `2026.2`** license (`0.00 EUR`, [AMD UG973](https://docs.amd.com/r/en-US/ug973-vivado-release-notes-install-license)).

- **Windows Host:** Run `cd hardware; .\build_all.ps1`.
- **Linux Host (manual 3-step equivalent):** `hardware/build_all.ps1` has only been tested on Windows; on Linux, run `vitis-run --mode hls --tcl run_hls.tcl` in `hardware/hls/`, `vivado -mode batch -nojournal -source build_overlay.tcl` in `hardware/vivado/`, and `hardware/package/build_ubuntu_pkg.sh` (requires `vitis-run`, `vivado`, `bootgen`, `dtc` in `PATH`).

Deploy to KV260 (`ubuntu`), compile `od_cma.ko` for `6.8.0-1036-xilinx`, load the overlay, and run selftest:

```bash
make deploy BOARD=kv260 BOARD_DIR=~/ocean_drive_src
ssh kv260 'cd ~/ocean_drive_src/hardware/driver && make'
ssh -t kv260 'cd ~/ocean_drive_pkg && sudo ./install_on_kv260.sh'
ssh -t kv260 'cd ~/ocean_drive_src/hardware/selftest && make && sudo ./fpga_selftest'
```
