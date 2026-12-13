# Ocean Drive KV260 — Evaluation Summary

- **Generated (UTC):** `2026-12-13T19:53:56Z`
- **Input CSV:** `data/measured/20261213_kv260/telemetry.csv`
- **Synthetic Replay:** `False`
- **Rows Total / Evaluated / Warmup Discarded:** `2100` / `1980` / `120` (warmup `5.0s`, mode `per-run`)
- **PL Clock Reference:** `142.857 MHz`

## Plausibility Assertions

| Check | Status | Samples | Details |
|---|---|---|---|
| `power_ui_consistency` | **PASS** | 1980 | P_meas vs U*I/1000 across 1980 samples (mean 1.52%, median 0.14%, p95 9.50%, max 29.31%) |
| `pl_cycle_latency_consistency` | **PASS** | 990 | fpga_ms vs (fpga_cycles / 142.857 MHz)*1000 (max rel err 0.0347%) |
| `timestamp_monotonicity` | **PASS** | 1980 | t_rel_s non-decreasing check (0 violations) |
| `physical_range_bounds` | **PASS** | 1980 | Power 0.1..30W, Temps 0..125C, CPU 0..100% (0 violations) |

## Scenario Metrics (Post-Warmup)

| Scenario | N | Frame ms (mean / median / p95 / p99) | >40ms Miss % | SOM Power mW (mean / p95) | PS FPD C (mean / max) | PL Temp C (mean / max) | CPU % (mean) | PL ms (mean) |
|---|---:|---|---:|---|---|---|---|---|
| `S0` | 333 | — | — | 3175 / 3230 | 26.35 / 28.24 | 24.87 / 26.89 | 0.4% | — |
| `S1` | 549 | 40.50 / 40.00 / 40.19 / 60.05 | 50.4% | 3797 / 4250 | 26.93 / 29.03 | 25.21 / 27.20 | 5.4% | — |
| `S3` | 549 | 40.49 / 40.02 / 47.48 / 60.00 | 52.9% | 3814 / 4210 | 27.17 / 29.34 | 25.42 / 27.50 | 8.0% | 1.437 |
| `S4` | 549 | 50.88 / 39.96 / 109.53 / 128.31 | 43.7% | 3720 / 4170 | 27.06 / 28.82 | 25.36 / 27.09 | 11.7% | 2.451 |

## Generated Charts (`docs/assets/`)

- `eval_scenario_overview.png` — 3×2 Small Multiples across scenarios (single y-axis per panel)
- `eval_timeseries_small_multiples.png` — Synchronized 5-strip time series with warmup shading
- `eval_frametime_distribution.png` — Per-scenario frame time percentiles vs `40.0 ms` budget
