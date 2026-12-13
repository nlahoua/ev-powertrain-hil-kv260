---
name: Hardware Measurement & Benchmark Run
about: Track a reproducible KV260 telemetry capture, soak test, or A/B performance experiment
title: "[EVAL] <experiment or benchmark title>"
labels: enhancement
assignees: ""
---

## Measurement Objective
<!-- What hypothesis, threshold, or success criterion is being evaluated? -->

## System Configuration
- **Board & Kernel (`uname -r`):** <!-- e.g. Kria KV260 revB, Ubuntu 24.04, 6.8.0-1036-xilinx -->
- **PL Overlay & Clock (`clk_pl_0`):** <!-- e.g. ocean-drive-filters @ 142.857 MHz -->
- **GPU Mode & Resolution:** <!-- e.g. Mali-400 MP2, 1280x720 HDMI (--vsync 2), Quality 1 -->
- **Concurrent Background Services:**
  - `kria-dashboard`: [ ] Stopped  [ ] Running (note CPU/power delta)
  - `gdm3`: [ ] Stopped (required for DRM/KMS)  [ ] Active (`--offscreen` only)

## Exact Command & Flags
```bash
# Paste exact reproducible command executed on the KV260
```

## Metrics & Acceptance Thresholds
- [ ] Raw per-frame timing (`raw_frame_ms` mean, p50, p95, p99 vs. `40 ms` slot; `> 40 ms` miss %)
- [ ] PL cycle latency (`CYCLE_COUNT` -> `ms` at `142.857 MHz`) and throughput (`MP/s`)
- [ ] SOM Power (`INA260` W) & PS/PL silicon die temperature (`AMS` C)
- [ ] `analysis/evaluate.py --strict` plausibility checks pass

## Output Artifacts
- **Dataset (`data/measured/`):** <!-- e.g. data/measured/<date>_kv260/telemetry.csv -->
- **Generated Summary / Charts (`data/processed/`, `docs/assets/`):** <!-- e.g. data/processed/summary.md -->
