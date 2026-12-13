# Design Decisions — Ocean Drive KV260

Concise rationale for the seven key architectural choices in **Ocean Drive KV260**, grounded in the codebase and hardware verification reports.

---

## 1. Direct DRM / KMS / GBM Instead of X11 or Wayland

- **Context:** On Canonical Ubuntu 24.04 for Kria (`6.8.0-1036-xilinx`), GNOME/mutter falls back to Mesa `llvmpipe` software rendering (`glmark2-es2` score `22` at `800x600`), while `libegl-mali-xlnx` (`r9p0-01rel0`) lacks `EGL_KHR_surfaceless_context` required by `weston` 13 (`drm-backend.so`) and triggers `EGL_BAD_ALLOC` under `glmark2-es2-wayland`.
- **Decision:** Render directly on `/dev/dri/card0` via Linux DRM/KMS + GBM + EGL 1.4 (`GBM_FORMAT_ARGB8888`, Depth 24, Stencil 8) with `gdm3` stopped during exclusive scanout (`engine/drm_kms.c`, `engine/egl_ctx.c`).
- **Trade-off:** Requires temporarily releasing `gdm3` DRM master before launching (`os/scripts/start_ocean_drive.sh`), but gives zero-copy `drmModePageFlip` pacing, hardware `glmark2-es2-drm` throughput (`148`), and exact VBlank miss telemetry (`kms.stat_late`).

## 2. Isolated `libMali` Deployment (`LD_LIBRARY_PATH`) Instead of System-Wide `apt install`

- **Context:** Installing `libegl-mali-xlnx` globally places `dpkg-divert` overrides over system Mesa libraries, causing GNOME Shell (`mutter` 46) and Xorg to crash on boot.
- **Decision:** Extract `libMali.so.9.0` into `~/mali-test/lib` with soname symlinks (`os/provisioning.sh`) and inject it per-process via `LD_LIBRARY_PATH`, plus runtime `GL_RENDERER` validation in `engine/main.c`.
- **Trade-off:** Requires passing `LD_LIBRARY_PATH` in launch wrappers, while keeping the stock Ubuntu desktop intact whenever the showcase exits.

## 3. Memory-to-Memory PL Co-Processor Over PS DisplayPort (Zero PL Display Pins)

- **Context:** On the KV260 carrier board, the HDMI 1.4 port is driven by the Processing System DisplayPort controller (`zynqmp-dpsub`) via an onboard DP-to-HDMI bridge (**AMD UG1089**).
- **Decision:** Leave display ownership under PS Linux (`0 / 189` Bonded PL IOBs in [`vivado_utilization.rpt`](assets/reports/vivado_utilization.rpt)) and attach the FPGA overlay purely as a memory-to-memory AXI4 accelerator over coherent DDR (`S_AXI_HP0_FPD` read, `S_AXI_HP1_FPD` write).
- **Trade-off:** Adds a CPU-controlled capture boundary (`fpga_filters.c`) rather than inline scanout interception, in exchange for dynamic runtime toggleability (`F`/`G` hotkeys), partial `320x180` vs. `1280x720` mode switching, and standard `xmutil` hot-loading.

## 4. Vitis HLS `#pragma HLS DATAFLOW` C++ Kernel Over Hand-Written RTL

- **Context:** Implementing four concurrent 2-line BRAM windowing/LUT filters alongside 128-bit widening AXI4 burst masters in hand-written Verilog would complicate verification against software models.
- **Decision:** Author the filter pipeline in Vitis HLS C++ (`hardware/hls/ocean_drive_filters.cpp`) with `#pragma HLS DATAFLOW`, lockstep `stage_tile_writer`, and a minimal Verilog cycle timer (`hardware/rtl/free_cycle_counter.v`) attached to AXI-Lite `CYCLE_COUNT` (`0x80`).
- **Trade-off:** As analyzed in [`hardware/hls/README.md`](../hardware/hls/README.md#throughput-analysis), HLS scheduled the outer row loop (`VITIS_LOOP_448_1`) sequentially (`168,660` cycles vs. a `57,600`-beat lower bound), leaving headroom for double-buffering in a future revision while delivering `6.93%` LUT / `4.51%` BRAM utilization and `+1.294 ns` setup slack.

## 5. `142.857 MHz` Actual Routed `clk_pl_0` Alignment (vs. `150 MHz` Nominal)

- **Context:** `build_overlay.tcl` requests `150 MHz`, but the ZynqMP PS PLL integer divider locks at **`142.857 MHz`** (`7.000 ns` period in [`vivado_timing_summary.rpt`](assets/reports/vivado_timing_summary.rpt)). Earlier telemetry logged cycle timestamps against `150000000ULL` (under-reporting PL milliseconds by `~4.8%`).
- **Decision:** Lock `#define OD_FPGA_PL_CLK_HZ 142857143ULL` in `hardware/common/fpga_filter_regs.h` (read sysfs clock rate when available in `analysis/logger.py`) and enforce `cycles / pl_clk_hz` consistency checks in `analysis/evaluate.py --strict`.
- **Trade-off:** None; keeps measured millisecond latencies mathematically consistent with `CYCLE_COUNT`.

## 6. Minimal `od_cma.ko` + `generic-uio` Over XRT / PYNQ

- **Context:** Full XRT or PYNQ Python stacks add daemon overhead, multi-MB runtime dependencies, and GC latency inside a `40 ms` DRM/KMS frame loop.
- **Decision:** Use a single-purpose out-of-tree CMA allocator (`hardware/driver/od_cma.c`, `153` lines) exposing `OD_CMA_IOC_ALLOC` (64-bit physical DMA address + coherent `mmap`) paired with `generic-uio` MMIO (`0xA0000000`) and a single shared ABI header (`hardware/common/fpga_filter_regs.h`).
- **Trade-off:** Out-of-tree `od_cma.ko` is tied to kernel `vermagic` (`6.8.0-1036-xilinx`) and must be rebuilt across kernel upgrades ([`docs/lessons-learned.md`](lessons-learned.md#4-kernel-vermagic-on-out-of-tree-cma-driver)).

## 7. VBlank-Driven Dynamic Resolution Scaling + RAM-Buffered Raw Telemetry

- **Context:** Scene complexity fluctuates across moods (`Golden Hour` vs. `Rainy Neon Midnight` with 86 street lamps) and desktop capture overhead must not contaminate frametime logs.
- **Decision:** Drive four internal FBO resolution tiers (`T0` `960x540` to `T3` `768x432`) from actual KMS VBlank misses (`late_delta`), and buffer unclamped `raw_frame_ms` rows in pre-allocated RAM (`--log-raw-csv`) flushed only on exit.
- **Trade-off:** `raw_frame_ms` is stored at exit rather than streamed mid-loop, preventing synchronous disk stalls during active rendering.
