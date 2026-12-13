# Changelog

All notable changes to **Ocean Drive KV260** are documented here using [Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

Early pre-release bring-up integrated the compositor-less Linux DRM/KMS/GBM OpenGL ES 2.0 renderer, Vitis HLS 4-channel DATAFLOW accelerator, and `od_cma.ko` coherent DMA allocator prior to public tagging.

---

## [1.0.0] - 2026-12-13 — Initial Public Portfolio Release

### Added
- Native C99 compositor-less Linux DRM/KMS/GBM + OpenGL ES 2.0 3D driving engine (`engine/`) with async `1024x2048` sun/sky occlusion baking, HDR post-processing, KMS VBlank dynamic resolution scaling, single-draw-call HUD (`REC` offline capture labeling, `IP (synth)` overlay indicator), and `--log-raw-csv` RAM-buffered per-frame telemetry.
- Custom 4-channel `II=1` Vitis HLS streaming video-filter IP (`ocean_drive_filters`, `hardware/hls/`) with 128-bit `S_AXI_HP0/HP1` masters, RTL `free_cycle_counter.v` (`142.857 MHz` routed `clk_pl_0`, `WNS = +1.294 ns`, `8,119` LUTs), shared ABI header (`hardware/common/fpga_filter_regs.h`), and out-of-tree CMA driver (`od_cma.ko`).
- Pure-C99 bit-exact CPU reference filter suite (`hardware/cpu_reference/`), versioned golden SHA-256 (`tests/hls/golden_sha256.txt`), deterministic host visual regression baselines (`tests/golden/`), C99/Python unit suites, SPDX license headers across all sources, and GitHub Actions CI (`ubuntu-24.04` + `kv260-preview`).
- Evaluation tooling (`analysis/logger.py`, `analysis/merge_campaign.py`, `analysis/evaluate.py`, `Makefile`) enforcing synthetic-vs-measured separation, plus concise architecture/evaluation documentation (`README.md`, `docs/`).
