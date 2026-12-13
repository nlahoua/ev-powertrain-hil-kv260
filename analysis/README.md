# Ocean Drive KV260 — Telemetry & Evaluation Pipeline

Synchronized hardware telemetry collection, campaign merging, statistical evaluation, and Small Multiples charting (`PIL`).

## Components

- `logger.py`: Zero-dependency Python 3 board collector sampling `/proc/stat`, `cpufreq`, `/proc/meminfo`, `INA260` SOM power/voltage/current, and Xilinx `AMS` die temperatures (`2 Hz` default) into `data/raw/<date>_<scenario>_<run>/`.
- `merge_campaign.py`: Combines multi-run `logger.py` directories (`S0`–`S4`) and engine `--log-raw-csv` per-frame logs into `data/measured/<date>_kv260/` with monotonic `t_rel_s` and per-frame lookup.
- `evaluate.py`: Discards warmup (`--warmup-sec 5.0`), evaluates `mean`/`median`/`p95`/`p99`/`stdev`/`min`/`max` and `> 40 ms` miss rate (using full `raw_frames/` data when present), checks `P ≈ U*I` and `cycles/clk_hz ≈ ms`, writes `data/processed/summary.{json,md}`, and renders single-axis Small Multiples PNGs to `docs/assets/`.
- `requirements.txt`: `Pillow>=10.0.0`.

## Commands

```bash
make demo-replay    # validates offline synthetic sample replay -> /tmp/od_demo_replay/
make report         # evaluates measured campaign under data/measured/20*_kv260/ -> docs/assets/
python3 analysis/logger.py --scenario S3 --run-id run01 --duration-sec 96 --sample-hz 2
```

See [`docs/evaluation.md`](../docs/evaluation.md) for the scenario matrix (`S0`–`S4`) and measurement controls.
