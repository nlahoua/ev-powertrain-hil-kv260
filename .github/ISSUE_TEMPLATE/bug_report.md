---
name: Bug Report
about: Report a hardware, driver, rendering, or build issue on KV260 or host Mesa preview
title: "[BUG] <short descriptive title>"
labels: bug
assignees: ""
---

## Bug Summary
<!-- Clear description of the defect and where it occurs. -->

## Environment Details
- **Platform:** [ ] AMD Kria KV260 Hardware  [ ] Host Mesa Docker (`llvmpipe`)  [ ] Windows Vivado/HLS Host
- **OS & Kernel (`uname -r`):** <!-- e.g. Ubuntu 24.04, 6.8.0-1036-xilinx -->
- **PL Overlay Status (`sudo xmutil listapps` / `/dev/uio*`):** <!-- e.g. ocean-drive-filters active / none -->
- **CMA Driver (`lsmod | grep cma`):** <!-- e.g. od_cma loaded or not loaded -->
- **GPU Renderer (`GL_RENDERER`):** <!-- e.g. Mali-400 MP / llvmpipe -->
- **Commit / Tag:** <!-- output of `git rev-parse --short HEAD` -->

## Steps to Reproduce
1.
2.
3.

## Expected Behavior
<!-- What should happen (e.g., steady 25 FPS scanout, valid 640x360 atlas, clean exit). -->

## Observed Behavior & Evidence
<!-- Paste exact stderr logs, `OCEAN_STATS=2` output, `dmesg` lines, or attach screenshots/PPMs. -->

## Severity & Workaround
- **Severity:** [ ] Critical (crash / missing geometry / HW corruption)  [ ] High  [ ] Medium  [ ] Low
- **Workaround (if any):** <!-- e.g. `--msaa 0`, `--fpga-tiles` disabled -->
