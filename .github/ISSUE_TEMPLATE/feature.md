---
name: Feature Request
about: Propose a new capability, PL filter enhancement, or tooling improvement for Ocean Drive KV260
title: "[FEAT] <short descriptive title>"
labels: enhancement
assignees: ""
---

## Summary
<!-- Concise description of the proposed feature or enhancement. -->

## Target Subsystem
- [ ] `engine/` (C99 GLES 2.0 renderer, shaders, DRM/KMS/GBM, HUD, presentation mode)
- [ ] `hardware/` (Vitis HLS IP, Verilog RTL, Vivado Tcl, CPU reference, CMA driver, selftest)
- [ ] `os/` (KV260 Ubuntu 24.04 scripts, `udev`, `systemd`)
- [ ] `analysis/` (telemetry logger, campaign merge, evaluator, charts)
- [ ] `tests/` / `.github/` (unit tests, Docker Mesa regression, GitHub Actions)
- [ ] `docs/` (architecture, evaluation, design decisions, lessons learned)

## Motivation & Architecture Impact
<!-- Explain why this change is needed and how it affects PS/PL interfaces, frame budget (40 ms slot), or resource utilization. -->

## Register & ABI Compatibility
- [ ] Does this modify the AXI-Lite register map (`hardware/common/fpga_filter_regs.h`) or CMA `ioctl` ABI?
- [ ] If yes, specify SemVer impact (`MAJOR` bump required) and Vivado/HLS rebuild requirements.

## Acceptance Criteria
- [ ] Builds cleanly with `-Wall -Wextra -Werror` (`PLATFORM=mesa` / `PLATFORM=mali` as applicable).
- [ ] Passes host checks (`tools/check_regression.sh`, `tests/`, `shellcheck`).
- [ ] Verified on KV260 hardware (if hardware-facing) with `fpga_selftest` bit-exact parity.
- [ ] Clean English terminology, zero third-party trademarks, and zero host-specific secrets.
